import DynamixelProtocol
import DynamixelTestSupport
import Foundation
import Testing
@testable import MotorController

// Behavioral tests of the control-loop startup safety sequence and command
// handling, against a scripted mock serial transport (byte-exact frames).

private func statusFrames(ids: [UInt8], paramsFor: (UInt8) -> [UInt8]) -> [UInt8] {
    ids.flatMap { makeStatusFrame(id: $0, params: paramsFor($0)) }
}

/// Script the full successful startup sequence (control_loop.rs new()).
private func scriptStartup(
    _ mock: MockSerialTransport,
    voltageReadings: [[UInt16]] = [[UInt16](repeating: 60, count: 9)],
    positionsRaw: Int32 = 2048
) {
    // 1) checkMissingIDs: read ID register of each motor individually.
    for id in allMotorIDs {
        mock.appendExchange(.init(
            expectWrite: DynamixelV2.readPacket(id: id, address: 7, length: 1),
            respond: makeStatusFrame(id: id, params: [id])
        ))
    }
    // 2) Voltage rampup: sync_read present_input_voltage until all >= 45.
    for reading in voltageReadings {
        mock.appendExchange(.init(
            expectWrite: DynamixelV2.syncReadPacket(ids: allMotorIDs, address: 144, length: 2),
            respond: statusFrames(ids: allMotorIDs) { id in
                let v = reading[Int(id) - 10]
                return [UInt8(v & 0xFF), UInt8(v >> 8)]
            }
        ))
    }
    // 3) reboot(onErrorStatusOnly): sync_read hardware_error_status (all clean).
    mock.appendExchange(.init(
        expectWrite: DynamixelV2.syncReadPacket(ids: allMotorIDs, address: 70, length: 1),
        respond: statusFrames(ids: allMotorIDs) { _ in [0] }
    ))
    // 4) initial reads: positions, torque, stewart operating mode.
    mock.appendExchange(.init(
        expectWrite: DynamixelV2.syncReadPacket(ids: allMotorIDs, address: 132, length: 4),
        respond: statusFrames(ids: allMotorIDs) { _ in positionsRaw.dynamixelLEBytes }
    ))
    mock.appendExchange(.init(
        expectWrite: DynamixelV2.syncReadPacket(ids: allMotorIDs, address: 64, length: 1),
        respond: statusFrames(ids: allMotorIDs) { _ in [0] }
    ))
    mock.appendExchange(.init(
        expectWrite: DynamixelV2.syncReadPacket(ids: stewartPlatformIDs, address: 11, length: 1),
        respond: statusFrames(ids: stewartPlatformIDs) { _ in [3] }
    ))
    // 5) The loop thread then sync_reads positions every period: serve via
    // fallback (also answers any other frame with silence).
    mock.fallback = { written in
        let positionRequest = DynamixelV2.syncReadPacket(ids: allMotorIDs, address: 132, length: 4)
        if written == positionRequest {
            return statusFrames(ids: allMotorIDs) { _ in positionsRaw.dynamixelLEBytes }
        }
        return []
    }
}

@Suite(.serialized) struct ControlLoopStartupTests {
    @Test func happyPathStartsAndReadsPositions() throws {
        let mock = MockSerialTransport()
        scriptStartup(mock)
        let loop = try ReachyMiniControlLoop(transport: mock, readPositionLoopPeriod: 0.01)
        defer { loop.close() }

        #expect(mock.mismatches.isEmpty, "unexpected frames: \(mock.mismatches)")
        let position = try loop.getLastPosition()
        #expect(position.bodyYaw == 0.0)  // raw 2048 == 0 rad
        #expect(position.stewart.count == 6 && position.antennas.count == 2)
        #expect(try loop.isTorqueEnabled() == false)
        #expect(try loop.getControlMode() == 3)

        // The loop keeps reading; wait a few periods and confirm freshness.
        let t0 = try loop.getLastPosition().timestamp
        Thread.sleep(forTimeInterval: 0.1)
        let t1 = try loop.getLastPosition().timestamp
        #expect(t1 > t0, "loop is not refreshing positions")
    }

    @Test func voltageRampupGateBlocksUntil45() throws {
        // First two readings below threshold (38, 42), third at 46:
        // init must keep polling (100 ms apart) and only then proceed.
        let mock = MockSerialTransport()
        scriptStartup(mock, voltageReadings: [
            [UInt16](repeating: 38, count: 9),
            [UInt16](repeating: 42, count: 9),
            [UInt16](repeating: 46, count: 9),
        ])
        let start = Date()
        let loop = try ReachyMiniControlLoop(transport: mock, readPositionLoopPeriod: 0.01)
        defer { loop.close() }
        let elapsed = Date().timeIntervalSince(start)
        #expect(elapsed >= 0.2, "rampup returned after \(elapsed)s — did not wait for the 3rd reading")
        #expect(mock.mismatches.isEmpty)
    }

    @Test func voltageRampupTimesOut() throws {
        // Permanently low voltage: must throw voltageRampUpTimeout, never start.
        let mock = MockSerialTransport()
        for id in allMotorIDs {
            mock.appendExchange(.init(
                expectWrite: DynamixelV2.readPacket(id: id, address: 7, length: 1),
                respond: makeStatusFrame(id: id, params: [id])
            ))
        }
        mock.fallback = { written in
            if written == DynamixelV2.syncReadPacket(ids: allMotorIDs, address: 144, length: 2) {
                return statusFrames(ids: allMotorIDs) { _ in [38, 0] }
            }
            return []
        }
        #expect(throws: MotorError.voltageRampUpTimeout(38, 0.3)) {
            _ = try ReachyMiniControlLoop(
                transport: mock, readPositionLoopPeriod: 0.01, voltageRampupTimeout: 0.3)
        }
    }

    @Test func noPowerWhenAllMotorsSilent() {
        let mock = MockSerialTransport()  // empty script: every write times out
        #expect(throws: MotorError.noPowerError) {
            _ = try ReachyMiniControlLoop(transport: mock, readPositionLoopPeriod: 0.01)
        }
    }

    @Test func missingMotorsReportedByName() {
        let mock = MockSerialTransport()
        // IDs respond except stewart_3 (13) and left_antenna (18).
        for id in allMotorIDs {
            if id == 13 || id == 18 {
                // Five timeout writes: flush-then-fail consumes one script
                // entry per attempt? No — read fails on empty response.
                mock.appendExchange(.init(
                    expectWrite: DynamixelV2.readPacket(id: id, address: 7, length: 1),
                    respond: []  // no answer -> timeout
                ))
            } else {
                mock.appendExchange(.init(
                    expectWrite: DynamixelV2.readPacket(id: id, address: 7, length: 1),
                    respond: makeStatusFrame(id: id, params: [id])
                ))
            }
        }
        do {
            _ = try ReachyMiniControlLoop(transport: mock, readPositionLoopPeriod: 0.01)
            Issue.record("expected missingMotors")
        } catch let MotorError.missingMotors(names) {
            #expect(Set(names) == Set(["stewart_3", "left_antenna"]))
        } catch {
            Issue.record("unexpected error \(error)")
        }
    }
}

@Suite(.serialized) struct ControlLoopCommandTests {
    @Test func commandsEmitExactFrames() throws {
        let mock = MockSerialTransport()
        scriptStartup(mock)
        let loop = try ReachyMiniControlLoop(transport: mock, readPositionLoopPeriod: 0.05)
        defer { loop.close() }

        // Push commands; the loop thread emits sync writes (no responses).
        loop.pushCommand(.setStewartPlatformPosition([0, 0, 0, 0, 0, 0]))
        loop.pushCommand(.setBodyRotation(0.5))
        loop.pushCommand(.enableTorque)
        loop.pushCommand(.disableTorqueOnIDs([17, 18]))
        Thread.sleep(forTimeInterval: 0.2)

        let stewartFrame = DynamixelV2.syncWritePacket(
            ids: stewartPlatformIDs, address: 116,
            data: (0..<6).map { _ in XL330.AnglePosition.toRaw(0).dynamixelLEBytes })
        let bodyFrame = DynamixelV2.syncWritePacket(
            ids: [bodyRotationID], address: 116,
            data: [XL330.AnglePosition.toRaw(0.5).dynamixelLEBytes])
        let torqueOnFrame = DynamixelV2.syncWritePacket(
            ids: allMotorIDs, address: 64, data: allMotorIDs.map { _ in [1] })
        let torqueOffAntennas = DynamixelV2.syncWritePacket(
            ids: [17, 18], address: 64, data: [[0], [0]])

        #expect(mock.writes.contains(stewartFrame), "missing stewart goal frame")
        #expect(mock.writes.contains(bodyFrame), "missing body rotation frame")
        #expect(mock.writes.contains(torqueOnFrame), "missing torque enable frame")
        #expect(mock.writes.contains(torqueOffAntennas), "missing antenna torque-off frame")
        #expect(try loop.isTorqueEnabled() == false)  // last command disabled (on ids)
    }

    @Test func communicationLossSurfacesAsError() throws {
        let mock = MockSerialTransport()
        scriptStartup(mock)
        let loop = try ReachyMiniControlLoop(transport: mock, readPositionLoopPeriod: 0.01, readAllowedRetries: 2)
        defer { loop.close() }
        _ = try loop.getLastPosition()

        // Cut the line: fallback now answers nothing.
        mock.fallback = { _ in [] }
        Thread.sleep(forTimeInterval: 0.3)
        #expect(throws: MotorError.communicationError) {
            _ = try loop.getLastPosition()
        }
    }

    @Test func retryOnlyRetriesTransientErrors() {
        var calls = 0
        // Timeout twice then succeed: returns the value.
        let result = try? withRetry(attempts: 5) { () -> Int in
            calls += 1
            if calls < 3 {
                throw DynamixelCommunicationError.timeout
            }
            return 42
        }
        #expect(result == 42 && calls == 3)

        // Non-transient (checksum) fails immediately without retries.
        calls = 0
        do {
            _ = try withRetry(attempts: 5) { () -> Int in
                calls += 1
                throw DynamixelCommunicationError.checksum
            }
            Issue.record("expected throw")
        } catch {
            #expect(calls == 1)
        }
    }
}
