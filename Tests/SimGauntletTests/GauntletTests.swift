import Foundation
import Testing
import RMMath
import ReachyMiniAssets
import ReachyMiniDaemon
import ReachyMiniKinematics
import ReachyMiniMotion
import ReachyMiniProtocol
@testable import MuJoCoBackend

/// The simulator gauntlet: full-physics scenarios that must pass before any
/// hardware step. Gated behind REACHY_SIM_TESTS=1 (several minutes of
/// wall-clock physics; the smoke tests cover the basics on every run).
@Suite(.serialized, .enabled(if: simGateEnabled, "set REACHY_SIM_TESTS=1 to run the simulator gauntlet"))
struct SimGauntlet {
    /// Sample the monitor at ~100 Hz while `body` runs.
    static func monitored(
        _ backend: MuJoCoBackend,
        monitor initial: TrajectoryMonitor = TrajectoryMonitor(),
        during body: @escaping @Sendable () async -> Void
    ) async -> (TrajectoryMonitor, maxContacts: Int) {
        let done = AtomicFlag()
        let runner = Task {
            await body()
            done.set()
        }
        var monitor = initial
        var maxContacts = 0
        while !done.isSet {
            monitor.observe(backend)
            maxContacts = max(maxContacts, backend.activeContactCount())
            try? await Task.sleep(for: .milliseconds(10))
        }
        await runner.value
        return (monitor, maxContacts)
    }

    @Test func wakeSleepCycleStaysWithinLimits() async throws {
        let daemon = try await launchMuJoCoDaemon()
        let backend = daemon.backend as! MuJoCoBackend

        let baselineContacts = backend.activeContactCount()
        let (monitor, maxContacts) = await Self.monitored(backend) {
            await backend.wakeUp()
            await backend.gotoSleep()
        }
        #expect(monitor.violations.isEmpty, "\(monitor.violations.prefix(5))")
        #expect(monitor.ticks > 100)
        // No new collisions appear during the wake/sleep cycle.
        #expect(maxContacts <= baselineContacts, "contacts grew \(baselineContacts) -> \(maxContacts)")
        await daemon.stop(gotoSleepOnStop: false)
    }

    @Test func workspaceCornersAndBeyondClampWithoutFaulting() async throws {
        let daemon = try await launchMuJoCoDaemon()
        let backend = daemon.backend as! MuJoCoBackend
        await backend.wakeUp()

        // Corner poses of the golden-grid envelope, plus 10% beyond.
        // Upstream contract at the workspace edge: commands stay FINITE and
        // CONTINUOUS, but per-joint limits are enforced by the downstream
        // clamp (servo EEPROM / MuJoCo inheritrange), not by IK — so this
        // scenario checks no-NaN, continuity, and that MEASURED joints stay
        // within limits (proving the clamp layer works).
        let corners: [(Vector3, Double, Double, Double)] = {
            var out: [(Vector3, Double, Double, Double)] = []
            for sx in [-1.0, 1.0] {
                for sp in [-1.0, 1.0] {
                    out.append((
                        Vector3(0.015 * sx, 0.015 * sx, 0.01),
                        0.3 * sp, 0.3 * sp, 2.0 * sx  // beyond the 65 deg relative-yaw clamp
                    ))
                    out.append((
                        Vector3(0.0165 * sx, 0.0165 * sx, 0.011),  // +10%
                        0.33 * sp, 0.33 * sp, 2.2 * sx
                    ))
                }
            }
            return out
        }()
        let edgeMonitor = TrajectoryMonitor(
            maxCommandDeltaPerTick: 0.5,  // 1 s gotos across the whole workspace
            enforceCommandedLimits: false
        )
        let (monitor, _) = await Self.monitored(backend, monitor: edgeMonitor) {
            for (t, roll, pitch, yaw) in corners {
                var pose = Matrix4.identity
                pose.rotation = Rotation3.fromEulerXYZ(roll: roll, pitch: pitch, yaw: yaw)
                pose.translation = t
                await backend.gotoTarget(head: pose, duration: 1.0)
            }
        }
        #expect(monitor.violations.isEmpty, "\(monitor.violations.prefix(5))")
        await daemon.stop(gotoSleepOnStop: false)
    }

    @Test func streamingAcrossYawClampIsContinuous() async throws {
        let daemon = try await launchMuJoCoDaemon()
        let backend = daemon.backend as! MuJoCoBackend
        await backend.wakeUp()

        // Stream set_target at 50 Hz with a yaw sweep crossing the 65-degree
        // relative-yaw clamp boundary in both directions. Tight per-tick
        // command-delta bound: streamed targets have no goto-boundary jumps,
        // so any discontinuity here would be a clamp artifact.
        let streamMonitor = TrajectoryMonitor(maxCommandDeltaPerTick: 0.11)
        let (monitor, _) = await Self.monitored(backend, monitor: streamMonitor) {
            for i in 0...300 {
                let yaw = 2.0 * sin(Double(i) * 2.0 * Double.pi / 300.0)
                var pose = Matrix4.identity
                pose.rotation = Rotation3.fromEulerXYZ(roll: 0, pitch: 0, yaw: yaw)
                backend.setTarget(head: pose, bodyYaw: 0.0)
                try? await Task.sleep(for: .milliseconds(20))
            }
        }
        #expect(monitor.violations.isEmpty, "\(monitor.violations.prefix(5))")
        await daemon.stop(gotoSleepOnStop: false)
    }

    @Test(arguments: ["amazed1", "attentive1"])
    func recordedMovePlaysWithinLimits(moveName: String) async throws {
        let daemon = try await launchMuJoCoDaemon()
        let backend = daemon.backend as! MuJoCoBackend
        await backend.wakeUp()

        let url = try #require(Bundle.module.url(forResource: moveName, withExtension: "json"))
        let move = try RecordedMove(jsonData: Data(contentsOf: url))
        #expect(move.duration > 1.0)

        let baselineContacts = backend.activeContactCount()
        let (monitor, maxContacts) = await Self.monitored(backend) {
            // initial goto to the first frame like upstream's play flow.
            await backend.playMove(move, playFrequency: 100.0, initialGotoDuration: 0.5)
        }
        #expect(monitor.violations.isEmpty, "\(moveName): \(monitor.violations.prefix(5))")
        #expect(maxContacts <= baselineContacts, "\(moveName): contacts \(baselineContacts) -> \(maxContacts)")
        await daemon.stop(gotoSleepOnStop: false)
    }

    @Test func unreachableTargetsAreRejectedNotCommanded() async throws {
        let daemon = try await launchMuJoCoDaemon()
        let backend = daemon.backend as! MuJoCoBackend
        await backend.wakeUp()

        let before = backend.targetJointSnapshot().head
        // Far outside the rod workspace: IK must reject (NaN -> error path),
        // leaving the previous commanded targets untouched.
        backend.setTarget(head: Matrix4.translation(Vector3(0, 0, 0.3)))
        try await Task.sleep(for: .milliseconds(300))
        let after = backend.targetJointSnapshot().head
        let afterHasNaN = (after ?? []).contains { $0.isNaN }
        #expect(!afterHasNaN, "NaN reached the command pipeline")
        if let before, let after {
            for (a, b) in zip(before, after) {
                #expect(abs(a - b) < 1e-9, "rejected IK still moved the target")
            }
        }
        await daemon.stop(gotoSleepOnStop: false)
    }
}
