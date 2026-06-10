import Foundation
import RMMath
import ReachyMiniProtocol

// Port of io/ws_client.py @ 03fc795: WebSocket client for the daemon's
// /ws/sdk endpoint with cached state, fire-and-forget commands, and task
// request/progress tracking.

public enum ReachyMiniClientError: Error, Equatable {
    case connectionFailed(String)
    case connectionLost
    case timeout(String)
    case noDataYet(String)
    case taskNotFound
    case taskFailed(String)
}

public final class ReachyMiniClient: @unchecked Sendable {
    public let host: String
    public let port: Int

    public let jointPositionsReceived = AsyncEvent()
    public let headPoseReceived = AsyncEvent()
    public let statusReceived = AsyncEvent()
    public let imuDataReceived = AsyncEvent()
    let recordedDataReady = AsyncEvent()
    let heartbeat = AsyncEvent()

    private struct CachedState {
        var lastJointPositions: JointPositionsMsg?
        var lastHeadPose: HeadPoseMsg?
        var lastIMUData: ImuDataMsg?
        var lastRecordedData: RecordedDataMsg?
        var lastStatus: DaemonStatus?
        var isAlive = false
        var tasks: [String: (event: AsyncEvent, error: String?)] = [:]
        /// Unsolicited broadcast payloads (play_uploaded_move events etc.)
        /// that aren't typed server messages.
        var broadcastHandlers: [UUID: @Sendable (String) -> Void] = [:]
    }

    private let state = LockedBox(CachedState())
    private var webSocket: URLSessionWebSocketTask?
    private var receiveTask: Task<Void, Never>?
    private var aliveTask: Task<Void, Never>?

    public init(host: String = "localhost", port: Int = 8000) throws {
        self.host = host
        self.port = port
        guard let url = URL(string: "ws://\(host):\(port)/ws/sdk") else {
            throw ReachyMiniClientError.connectionFailed("bad URL")
        }
        let ws = URLSession.shared.webSocketTask(with: url)
        ws.resume()
        self.webSocket = ws
        self.receiveTask = Task { [weak self] in
            await self?.receiveLoop()
        }
    }

    deinit {
        disconnect()
    }

    /// Wait until the first joint positions + head pose arrive.
    public func waitForConnection(timeout: TimeInterval = 5.0) async throws {
        let start = Date()
        while true {
            let gotJoints = await jointPositionsReceived.wait(timeout: 1.0)
            let gotPose = await headPoseReceived.wait(timeout: 1.0)
            if gotJoints && gotPose {
                break
            }
            if Date().timeIntervalSince(start) > timeout {
                disconnect()
                throw ReachyMiniClientError.timeout("Timeout while waiting for connection with the server.")
            }
        }
        state.withLock { $0.isAlive = true }
        // Periodic aliveness check (1 Hz), like upstream's _check_alive.
        aliveTask = Task { [weak self] in
            while let self, !Task.isCancelled {
                let alive = await self.isConnected()
                self.state.withLock { $0.isAlive = alive }
                try? await Task.sleep(for: .seconds(1.0))
            }
        }
    }

    /// True if a state message arrived within the last second.
    public func isConnected() async -> Bool {
        heartbeat.clear()
        return await heartbeat.wait(timeout: 1.0)
    }

    public var isAlive: Bool {
        state.withLock { $0.isAlive }
    }

    public func disconnect() {
        receiveTask?.cancel()
        aliveTask?.cancel()
        webSocket?.cancel(with: .normalClosure, reason: nil)
        webSocket = nil
    }

    /// Send a typed command (fire-and-forget).
    public func sendCommand(_ command: ClientMessage) async throws {
        guard isAlive || !jointPositionsReceived.isSet else {
            throw ReachyMiniClientError.connectionLost
        }
        guard let ws = webSocket else {
            throw ReachyMiniClientError.connectionLost
        }
        try await ws.send(.string(ProtocolJSON.encodeString(command)))
    }

    // MARK: - Receive loop

    private func receiveLoop() async {
        while let ws = webSocket, !Task.isCancelled {
            let message: URLSessionWebSocketTask.Message
            do {
                message = try await ws.receive()
            } catch {
                return
            }
            let text: String
            switch message {
            case .string(let s): text = s
            case .data(let d): text = String(decoding: d, as: UTF8.self)
            @unknown default: continue
            }
            guard let decoded = try? ProtocolJSON.decodeServerMessage(Data(text.utf8)) else {
                // Not a typed server message (e.g. play_uploaded_move
                // broadcasts) — forward to raw handlers, skip dispatch.
                let handlers = state.withLock { Array($0.broadcastHandlers.values) }
                for handler in handlers {
                    handler(text)
                }
                continue
            }
            heartbeat.set()
            dispatch(decoded)
        }
    }

    private func dispatch(_ message: ServerMessage) {
        switch message {
        case .jointPositions(let msg):
            state.withLock { $0.lastJointPositions = msg }
            jointPositionsReceived.set()
        case .headPose(let msg):
            state.withLock { $0.lastHeadPose = msg }
            headPoseReceived.set()
        case .imuData(let msg):
            state.withLock { $0.lastIMUData = msg }
            imuDataReceived.set()
        case .daemonStatus(let msg):
            state.withLock { $0.lastStatus = msg }
            statusReceived.set()
        case .taskProgress(let msg):
            let entry: (event: AsyncEvent, error: String?)? = state.withLock { s in
                guard var task = s.tasks[msg.uuid] else { return nil }
                if let error = msg.error {
                    task.error = error
                    s.tasks[msg.uuid] = task
                }
                return s.tasks[msg.uuid]
            }
            if let entry, msg.finished {
                entry.event.set()
            }
        case .recordedData(let msg):
            state.withLock { $0.lastRecordedData = msg }
            recordedDataReady.set()
        case .logLine, .logStreamError:
            break
        }
    }

    /// Register a handler for unsolicited non-typed broadcasts
    /// (play_uploaded_move / play_uploaded_audio events).
    public func addBroadcastHandler(_ handler: @escaping @Sendable (String) -> Void) -> UUID {
        let id = UUID()
        state.withLock { $0.broadcastHandlers[id] = handler }
        return id
    }

    public func removeBroadcastHandler(_ id: UUID) {
        state.withLock { _ = $0.broadcastHandlers.removeValue(forKey: id) }
    }

    // MARK: - Queries

    public func currentJoints() throws -> (head: [Double], antennas: [Double]) {
        guard let msg = state.withLock({ $0.lastJointPositions }) else {
            throw ReachyMiniClientError.noDataYet("No joint positions received yet. Wait for the client to connect.")
        }
        return (msg.headJointPositions, msg.antennasJointPositions)
    }

    public func currentHeadPose() throws -> Matrix4 {
        guard let msg = state.withLock({ $0.lastHeadPose }) else {
            throw ReachyMiniClientError.noDataYet("No head pose received yet.")
        }
        return Matrix4(rowMajor: msg.headPose)
    }

    public func status(wait: Bool = true, timeout: TimeInterval = 5.0) async throws -> DaemonStatus {
        if wait, !(await statusReceived.wait(timeout: timeout)) {
            throw ReachyMiniClientError.timeout("Status not received in time.")
        }
        statusReceived.clear()
        guard let status = state.withLock({ $0.lastStatus }) else {
            throw ReachyMiniClientError.noDataYet("No status received yet.")
        }
        return status
    }

    public func currentIMUData() -> ImuDataMsg? {
        state.withLock { $0.lastIMUData }
    }

    public func recordedData(wait: Bool = true, timeout: TimeInterval = 5.0) async throws -> [[String: JSONValue]]? {
        if wait, !(await recordedDataReady.wait(timeout: timeout)) {
            throw ReachyMiniClientError.timeout("Recording not received in time.")
        }
        recordedDataReady.clear()
        return state.withLock { $0.lastRecordedData?.data }
    }

    // MARK: - Tasks

    public func sendTaskRequest(_ request: TaskRequestBody) async throws -> String {
        guard isAlive else {
            throw ReachyMiniClientError.connectionLost
        }
        let task = TaskRequest(req: request)
        state.withLock { $0.tasks[task.uuid] = (AsyncEvent(), nil) }
        guard let ws = webSocket else {
            throw ReachyMiniClientError.connectionLost
        }
        try await ws.send(.string(ProtocolJSON.encodeString(ClientMessage.task(task))))
        return task.uuid
    }

    public func waitForTaskCompletion(_ taskUUID: String, timeout: TimeInterval = 5.0) async throws {
        guard let task = state.withLock({ $0.tasks[taskUUID] }) else {
            throw ReachyMiniClientError.taskNotFound
        }
        let completed = await task.event.wait(timeout: timeout)
        guard completed else {
            throw ReachyMiniClientError.timeout("Task did not complete in time.")
        }
        let error = state.withLock { s -> String? in
            let err = s.tasks[taskUUID]?.error
            s.tasks[taskUUID] = nil
            return err
        }
        if let error {
            throw ReachyMiniClientError.taskFailed(error)
        }
    }
}

final class LockedBox<State>: @unchecked Sendable {
    private let lock = NSLock()
    private var state: State

    init(_ initial: State) {
        self.state = initial
    }

    func withLock<R>(_ body: (inout State) throws -> R) rethrows -> R {
        lock.lock()
        defer { lock.unlock() }
        return try body(&state)
    }
}
