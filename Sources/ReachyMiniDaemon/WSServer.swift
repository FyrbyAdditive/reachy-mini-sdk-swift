import Foundation
import RMMath
import ReachyMiniProtocol

// Port of io/ws_server.py @ 03fc795 (transport-agnostic core).
// Each connected client gets a dedicated outbound queue (capacity 100,
// drop-oldest on overflow); the backend's 50 Hz publishers broadcast into
// every client queue. The HTTP/WebSocket plumbing lives in DaemonServer.

public final class WSServer: @unchecked Sendable {
    let backend: Backend
    private let clientsLock = NSLock()
    private var clients: [UUID: ClientQueue] = [:]

    final class ClientQueue {
        let continuation: AsyncStream<String>.Continuation

        init(continuation: AsyncStream<String>.Continuation) {
            self.continuation = continuation
        }
    }

    public init(backend: Backend) {
        self.backend = backend
    }

    /// Wire publishers into the backend (all state models carry a "type"
    /// field, so a single broadcast publisher serves every topic).
    public func start() {
        let publisher = Publisher { [weak self] msg in
            self?.broadcast(msg)
        }
        backend.setJointPositionsPublisher(publisher)
        backend.setPosePublisher(publisher)
        backend.setIMUPublisher(publisher)
        backend.setRecordingPublisher(publisher)
        backend.setWSBroadcastCallback { [weak self] msg in
            self?.broadcast(msg)
        }
    }

    public func stop() {
        clientsLock.withLock {
            for client in clients.values {
                client.continuation.finish()
            }
            clients.removeAll()
        }
    }

    public func broadcast(_ message: String) {
        clientsLock.withLock {
            for client in clients.values {
                // Queue policy bufferingNewest(100) drops the oldest element
                // when full — the upstream get_nowait/put_nowait dance.
                client.continuation.yield(message)
            }
        }
    }

    /// Daemon status broadcast (1 Hz, from the daemon's status thread).
    public func publishStatus(_ json: String) {
        broadcast(json)
    }

    // MARK: - Client session

    /// Register a client; returns the outbound message stream and an
    /// unregister handle.
    public func register() -> (id: UUID, outbound: AsyncStream<String>) {
        let id = UUID()
        let (stream, continuation) = AsyncStream<String>.makeStream(
            bufferingPolicy: .bufferingNewest(100))
        clientsLock.withLock {
            clients[id] = ClientQueue(continuation: continuation)
        }
        return (id, stream)
    }

    public func unregister(_ id: UUID) {
        clientsLock.withLock {
            clients.removeValue(forKey: id)?.continuation.finish()
        }
    }

    /// Handle one inbound text message from a client (port of _recv_loop body).
    public func handleIncoming(_ raw: String) {
        let message: ClientMessage
        do {
            message = try ProtocolJSON.decodeClientMessage(Data(raw.utf8))
        } catch {
            Log(category: "ws").warning("WS invalid message: \(error)")
            return
        }

        if case .task(let taskRequest) = message {
            handleTaskRequest(taskRequest)
        } else {
            // SDK commands are fire-and-forget over WS.
            backend.processCommand(message, sendResponse: { _ in })
        }
    }

    func handleTaskRequest(_ taskRequest: TaskRequest) {
        switch taskRequest.req {
        case .goto(let req):
            Task { [weak self] in
                guard let self else { return }
                var error: String?
                // Python truthiness: empty arrays behave like nil.
                let head = (req.head?.isEmpty == false) ? Matrix4(rowMajorFlat: req.head!) : nil
                let antennas = (req.antennas?.isEmpty == false) ? req.antennas : nil
                await self.backend.gotoTarget(
                    head: head,
                    antennas: antennas,
                    duration: req.duration,
                    method: req.method,
                    bodyYaw: req.bodyYaw
                )
                _ = error
                error = nil
                let progress = TaskProgress(
                    uuid: taskRequest.uuid,
                    finished: true,
                    error: error
                )
                if let json = try? ProtocolJSON.encodeString(ServerMessage.taskProgress(progress)) {
                    self.broadcast(json)
                }
            }
        case .playMove:
            Log(category: "ws").warning("PlayMoveTaskRequest not yet implemented over WS")
        }
    }
}
