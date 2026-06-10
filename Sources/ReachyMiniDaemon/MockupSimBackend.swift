import Foundation
import ReachyMiniKinematics
import ReachyMiniProtocol

// Port of daemon/backend/mockup_sim/backend.py @ 03fc795: lightweight
// simulation where target positions become current positions immediately
// (no physics); kinematics still computes FK/IK each tick.

public final class MockupSimBackend: Backend, @unchecked Sendable {
    private let simState = Mutex(SimState())

    struct SimState {
        var headJointPositions: [Double] = Backend.sleepHeadJointPositions
        var antennaJointPositions: [Double] = Backend.sleepAntennasJointPositions
        var motorControlMode: MotorControlMode = .enabled
    }

    public let controlFrequency = 50.0

    public override func run() throws {
        let controlPeriod = 1.0 / controlFrequency

        // Initialize kinematics with current positions.
        let (initialHead, initialAntennas) = simState.withLock {
            ($0.headJointPositions, $0.antennaJointPositions)
        }
        updateHeadKinematicsModel(
            headJointPositions: initialHead,
            antennasJointPositions: initialAntennas
        )

        while !shouldStop.isSet {
            let startT = Date()

            // Apply target positions immediately (no physics).
            let (targetHead, targetAntennas) = state.withLock {
                ($0.targetHeadJointPositions, $0.targetAntennaJointPositions)
            }
            let (head, antennas) = simState.withLock { s in
                if let targetHead {
                    s.headJointPositions = targetHead
                }
                if let targetAntennas {
                    s.antennaJointPositions = targetAntennas
                }
                return (s.headJointPositions, s.antennaJointPositions)
            }

            // Update current state + FK.
            updateHeadKinematicsModel(
                headJointPositions: head,
                antennasJointPositions: antennas
            )

            // IK if a new pose target arrived.
            let ikRequired = state.withLock { $0.ikRequired }
            if ikRequired {
                do {
                    try updateTargetHeadJointsFromIK()
                } catch {
                    // IK failed; keep current positions (upstream behavior).
                }
            }

            if let jointsPub = jointPositionsPublisher,
               let posePub = posePublisher,
               !isShuttingDown
            {
                jointsPub.put(.jointPositions(JointPositionsMsg(
                    headJointPositions: head,
                    antennasJointPositions: antennas
                )))
                posePub.put(.headPose(HeadPoseMsg(headPose: getPresentHeadPose().rowMajor)))
            }

            ready.set()

            let elapsed = Date().timeIntervalSince(startT)
            if controlPeriod - elapsed > 0 {
                Thread.sleep(forTimeInterval: controlPeriod - elapsed)
            }
        }
    }

    public override func getStatus() -> BackendStatus {
        .sim(SimBackendStatus(motorControlMode: simState.withLock { $0.motorControlMode }))
    }

    public override func getPresentHeadJointPositions() -> [Double] {
        simState.withLock { $0.headJointPositions }
    }

    public override func getPresentAntennaJointPositions() -> [Double] {
        simState.withLock { $0.antennaJointPositions }
    }

    public override func getMotorControlMode() -> MotorControlMode {
        simState.withLock { $0.motorControlMode }
    }

    public override func setMotorControlMode(_ mode: MotorControlMode) throws {
        simState.withLock { $0.motorControlMode = mode }
    }

    public override func setMotorTorqueIDs(_ ids: [String], on: Bool) {
        // No-op in mockup-sim mode.
    }
}
