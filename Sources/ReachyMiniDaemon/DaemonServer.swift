import Foundation
import Hummingbird
import HummingbirdWebSocket
import ReachyMiniProtocol

// The HTTP + WebSocket front end: serves the SDK endpoint at /ws/sdk on
// port 8000 (upstream: FastAPI/uvicorn). REST routes are added in later
// phases on the same router.

public struct DaemonServer {
    public let daemon: ReachyMiniDaemon
    public let host: String
    public let port: Int

    public init(daemon: ReachyMiniDaemon, host: String = "0.0.0.0", port: Int = 8000) {
        self.daemon = daemon
        self.host = host
        self.port = port
    }

    /// Run the HTTP/WS server until cancelled.
    public func run() async throws {
        let wsServer = daemon.wsServer

        let router = Router(context: BasicWebSocketRequestContext.self)
        router.get("/health") { _, _ in
            "ok"
        }
        router.ws("/ws/sdk") { inbound, outbound, _ in
            let (clientID, outboundMessages) = wsServer.register()
            defer { wsServer.unregister(clientID) }

            try await withThrowingTaskGroup(of: Void.self) { group in
                group.addTask {
                    for await message in outboundMessages {
                        try await outbound.write(.text(message))
                    }
                }
                group.addTask {
                    for try await frame in inbound.messages(maxSize: 1 << 22) {
                        if case .text(let text) = frame {
                            wsServer.handleIncoming(text)
                        }
                    }
                }
                // First task to end (client gone or queue finished) tears
                // down the other.
                _ = try await group.next()
                group.cancelAll()
            }
        }

        let app = Application(
            router: router,
            server: .http1WebSocketUpgrade(webSocketRouter: router),
            configuration: .init(address: .hostname(host, port: port))
        )
        try await app.runService()
    }
}
