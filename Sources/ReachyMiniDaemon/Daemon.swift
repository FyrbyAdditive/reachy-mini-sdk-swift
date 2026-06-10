import Foundation
import ReachyMiniProtocol

// Port of daemon/daemon.py @ 03fc795 lifecycle (backend thread, 1 Hz status
// publishing, sleep-on-stop). Media server / app lock / mDNS arrive in later
// phases.

public final class ReachyMiniDaemon: @unchecked Sendable {
    public let backend: Backend
    public let wsServer: WSServer

    private let statusLock = NSLock()
    private var statusModel: DaemonStatus
    private let stopStatusThread = AtomicFlag()
    private var backendThread: Thread?
    private var statusThread: Thread?
    let logger = Log(category: "daemon")

    public init(
        backend: Backend,
        robotName: String = "reachy_mini",
        simulationEnabled: Bool,
        mockupSimEnabled: Bool
    ) {
        self.backend = backend
        self.wsServer = WSServer(backend: backend)
        self.statusModel = DaemonStatus(
            robotName: robotName,
            state: .notInitialized,
            wirelessVersion: false,
            desktopAppDaemon: false,
            simulationEnabled: simulationEnabled,
            mockupSimEnabled: mockupSimEnabled,
            noMedia: true,
            backendStatus: nil,
            version: Backend.daemonVersion,
            hardwareID: nil
        )
    }

    public var state: DaemonState {
        statusLock.withLock { statusModel.state }
    }

    /// Current status with live backend status folded in (port of `status()`).
    public func status() -> DaemonStatus {
        statusLock.withLock {
            var s = statusModel
            if s.state != .stopped && s.state != .notInitialized {
                s.backendStatus = backend.getStatus()
                s.error = s.error ?? backend.error
            }
            return s
        }
    }

    private func setState(_ state: DaemonState, error: String? = nil) {
        statusLock.withLock {
            statusModel.state = state
            if let error {
                statusModel.error = error
            }
        }
    }

    /// Start the backend loop thread + status publisher (port of `start()`,
    /// minus media/wake-on-start which arrive in later phases).
    public func start(wakeUpOnStart: Bool = false) async throws {
        guard state != .running else {
            logger.warning("Daemon is already running.")
            return
        }
        logger.info("Starting Reachy Mini daemon...")
        setState(.starting)

        wsServer.start()

        let backendThread = Thread { [backend, logger, weak self] in
            backend.wrappedRun()
            if let error = backend.error {
                logger.error("Backend encountered an error: \(error)")
                self?.setState(.error, error: error)
                self?.wsServer.stop()
            }
        }
        backendThread.name = "backend-run"
        backendThread.start()
        self.backendThread = backendThread

        // Wait for the backend to become ready (upstream: 2 s timeout).
        let deadline = Date().addingTimeInterval(2.0)
        while !backend.ready.isSet {
            if Date() > deadline {
                logger.error("Backend is not ready after 2 seconds. Some error occurred.")
                setState(.error, error: backend.error ?? "backend not ready")
                throw DaemonError.backendNotReady
            }
            try await Task.sleep(for: .milliseconds(10))
        }

        // 1 Hz status broadcast thread.
        stopStatusThread.clear()
        let statusThread = Thread { [weak self] in
            while let self, !self.stopStatusThread.isSet {
                if let json = try? ProtocolJSON.encodeString(ServerMessage.daemonStatus(self.status())) {
                    self.wsServer.publishStatus(json)
                }
                Thread.sleep(forTimeInterval: 1.0)
            }
        }
        statusThread.name = "status-publish"
        statusThread.start()
        self.statusThread = statusThread

        if wakeUpOnStart {
            logger.info("Waking up Reachy Mini...")
            try? backend.setMotorControlMode(.enabled)
            await backend.wakeUp()
        }

        setState(.running)
        logger.info("Daemon started successfully.")
    }

    /// Stop: optional goto-sleep, stop backend loop, stop status thread.
    public func stop(gotoSleepOnStop: Bool = true) async {
        guard state != .stopped else {
            logger.warning("Daemon is already stopped.")
            return
        }
        logger.info("Stopping Reachy Mini daemon...")
        var gotoSleepOnStop = gotoSleepOnStop
        if state == .stopping || state == .error {
            gotoSleepOnStop = false
        }
        setState(.stopping)
        backend.isShuttingDown = true
        stopStatusThread.set()

        if gotoSleepOnStop {
            logger.info("Putting Reachy Mini to sleep...")
            try? backend.setMotorControlMode(.enabled)
            await backend.gotoSleep()
            try? backend.setMotorControlMode(.disabled)
        }

        backend.requestStop()
        wsServer.stop()
        backend.close()
        setState(.stopped)
        logger.info("Daemon stopped.")
    }

    public enum DaemonError: Error {
        case backendNotReady
    }
}
