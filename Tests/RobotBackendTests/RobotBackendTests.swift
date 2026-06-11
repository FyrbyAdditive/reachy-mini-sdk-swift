import DynamixelProtocol
import DynamixelTestSupport
import Foundation
import MotorController
import ReachyMiniDaemon
import Testing
import ReachyMiniProtocol
@testable import RobotBackend

// Safety-behavior tests for the hardware backend against a scripted mock bus.
// These pin the two invariants that protect the robot:
//   1. enable_motors writes present positions as goals BEFORE enabling torque
//   2. losing motor communication for > 1 s stops the backend (watchdog)

private func statusFrames(ids: [UInt8], paramsFor: (UInt8) -> [UInt8]) -> [UInt8] {
    ids.flatMap { makeStatusFrame(id: $0, params: paramsFor($0)) }
}

/// Script the control-loop startup plus a live position-read fallback.
private func mockBus(positionsRaw: Int32 = 2048, torqueOn: Bool = false) -> MockSerialTransport {
    let mock = MockSerialTransport()
    for id in allMotorIDs {
        mock.appendExchange(.init(
            expectWrite: DynamixelV2.readPacket(id: id, address: 7, length: 1),
            respond: makeStatusFrame(id: id, params: [id])
        ))
    }
    mock.appendExchange(.init(
        expectWrite: DynamixelV2.syncReadPacket(ids: allMotorIDs, address: 144, length: 2),
        respond: statusFrames(ids: allMotorIDs) { _ in [60, 0] }
    ))
    mock.appendExchange(.init(
        expectWrite: DynamixelV2.syncReadPacket(ids: allMotorIDs, address: 70, length: 1),
        respond: statusFrames(ids: allMotorIDs) { _ in [0] }
    ))
    mock.appendExchange(.init(
        expectWrite: DynamixelV2.syncReadPacket(ids: allMotorIDs, address: 132, length: 4),
        respond: statusFrames(ids: allMotorIDs) { _ in positionsRaw.dynamixelLEBytes }
    ))
    mock.appendExchange(.init(
        expectWrite: DynamixelV2.syncReadPacket(ids: allMotorIDs, address: 64, length: 1),
        respond: statusFrames(ids: allMotorIDs) { _ in [torqueOn ? 1 : 0] }
    ))
    mock.appendExchange(.init(
        expectWrite: DynamixelV2.syncReadPacket(ids: stewartPlatformIDs, address: 11, length: 1),
        respond: statusFrames(ids: stewartPlatformIDs) { _ in [3] }
    ))
    mock.fallback = { written in
        if written == DynamixelV2.syncReadPacket(ids: allMotorIDs, address: 132, length: 4) {
            return statusFrames(ids: allMotorIDs) { _ in positionsRaw.dynamixelLEBytes }
        }
        if written == DynamixelV2.syncReadPacket(ids: allMotorIDs, address: 64, length: 1) {
            return statusFrames(ids: allMotorIDs) { _ in [torqueOn ? 1 : 0] }
        }
        // Reads of error/voltage registers during hardware checks.
        if written.count >= 10, written[7] == 0x02 {
            let id = written[4]
            let addr = written[8]
            if addr == 70 { return makeStatusFrame(id: id, params: [0]) }
            if addr == 144 { return makeStatusFrame(id: id, params: [60, 0]) }
            if addr == 7 { return makeStatusFrame(id: id, params: [id]) }
        }
        return []  // sync writes have no response
    }
    return mock
}

@Suite(.serialized) struct RobotBackendSafetyTests {
    @Test func infersDisabledModeWhenTorqueOff() throws {
        let mock = mockBus(torqueOn: false)
        let loop = try ReachyMiniControlLoop(transport: mock, readPositionLoopPeriod: 0.02)
        let backend = try RobotBackend(controlLoop: loop)
        defer { backend.close() }
        #expect(backend.getMotorControlMode() == .disabled)
        guard case .robot(let status) = backend.getStatus() else {
            Issue.record("expected robot status")
            return
        }
        #expect(status.motorControlMode == .disabled)
    }

    @Test func enableMotorsPinsTargetsBeforeTorque() throws {
        let mock = mockBus(positionsRaw: 2200)
        let loop = try ReachyMiniControlLoop(transport: mock, readPositionLoopPeriod: 0.02)
        let backend = try RobotBackend(controlLoop: loop)
        defer { backend.close() }

        // Poison the target pipeline with a stale far-away target, like a
        // client that called set_target before enabling motors.
        backend.setTargetHeadJointPositions([0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5])

        backend.enableMotors()
        Thread.sleep(forTimeInterval: 0.3)

        // Find the indices of the goal-position writes and the torque write.
        let presentRad = XL330.AnglePosition.fromRaw(2200)
        let stewartPin = DynamixelV2.syncWritePacket(
            ids: stewartPlatformIDs, address: 116,
            data: (0..<6).map { _ in XL330.AnglePosition.toRaw(presentRad).dynamixelLEBytes })
        let torqueOn = DynamixelV2.syncWritePacket(
            ids: allMotorIDs, address: 64, data: allMotorIDs.map { _ in [1] })

        let writes = mock.writes
        let pinIndex = writes.firstIndex(of: stewartPin)
        let torqueIndex = writes.firstIndex(of: torqueOn)
        #expect(pinIndex != nil, "present-position pin write missing")
        #expect(torqueIndex != nil, "torque enable write missing")
        if let pinIndex, let torqueIndex {
            #expect(pinIndex < torqueIndex, "TORQUE ENABLED BEFORE PINNING TARGETS — anti-snap violated")
        }
        // The stale target was replaced by the present pose.
        let (head, _) = backend.targetJointSnapshot()
        for joint in head ?? [] {
            #expect(abs(joint - presentRad) < 1e-9, "stale target survived enable_motors")
        }
        #expect(backend.isIKRequired == false, "IK re-arm would overwrite the pin")
    }

    @Test func watchdogStopsBackendAfterOneSecondOfSilence() throws {
        let mock = mockBus()
        let loop = try ReachyMiniControlLoop(transport: mock, readPositionLoopPeriod: 0.02)
        let backend = try RobotBackend(controlLoop: loop)
        backend.setJointPositionsPublisher(Publisher { _ in })
        backend.setPosePublisher(Publisher { _ in })

        let thread = Thread {
            backend.wrappedRun()
        }
        thread.start()

        // Let it run normally for a moment.
        Thread.sleep(forTimeInterval: 0.4)
        #expect(backend.ready.isSet)
        #expect(backend.error == nil)

        // Cut the line: all reads time out from now on.
        mock.fallback = { _ in [] }

        // The watchdog must stop the backend within ~1 s + margin.
        let deadline = Date().addingTimeInterval(3.0)
        while backend.error == nil, Date() < deadline {
            Thread.sleep(forTimeInterval: 0.05)
        }
        let errorText = backend.error
        #expect(errorText != nil, "watchdog did not trip")
        #expect(errorText?.contains("No response") == true, "unexpected error: \(errorText ?? "nil")")
        backend.requestStop()
        backend.close()
    }

    @Test func gravityCompensationRejectedLikeUpstream() throws {
        let mock = mockBus()
        let loop = try ReachyMiniControlLoop(transport: mock, readPositionLoopPeriod: 0.02)
        let backend = try RobotBackend(controlLoop: loop)
        defer { backend.close() }
        #expect(throws: RobotBackend.RobotBackendError.gravityCompensationUnsupported) {
            try backend.setMotorControlMode(.gravityCompensation)
        }
    }
}
