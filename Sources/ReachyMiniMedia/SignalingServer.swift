import Foundation
import Hummingbird
import HummingbirdWebSocket

/// WebSocket front end for the signaling hub on ws://127.0.0.1:8443 — the
/// address upstream's embedded gst-plugins-rs signalling server uses, kept so
/// LAN WebRTC clients (Python SDK, TS app) find the Swift daemon the same way.
public struct SignalingServer {
    public let hub: GstSignalingHub
    public let host: String
    public let port: Int

    public init(hub: GstSignalingHub = GstSignalingHub(), host: String = "127.0.0.1", port: Int = 8443) {
        self.hub = hub
        self.host = host
        self.port = port
    }

    public func run() async throws {
        let hub = self.hub
        let router = Router(context: BasicWebSocketRequestContext.self)
        router.ws("/") { inbound, outbound, _ in
            let queue = AsyncStream<String>.makeStream(bufferingPolicy: .bufferingNewest(64))
            let peerID = hub.connect { message in
                queue.continuation.yield(message)
            }
            defer { hub.disconnect(peerID: peerID) }

            try await withThrowingTaskGroup(of: Void.self) { group in
                group.addTask {
                    for await message in queue.stream {
                        try await outbound.write(.text(message))
                    }
                }
                group.addTask {
                    for try await frame in inbound.messages(maxSize: 1 << 20) {
                        if case .text(let text) = frame {
                            hub.handle(text, from: peerID)
                        }
                    }
                }
                _ = try await group.next()
                group.cancelAll()
                queue.continuation.finish()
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
