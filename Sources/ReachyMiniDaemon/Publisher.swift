import Foundation
import ReachyMiniProtocol

/// Transport-agnostic publisher: wraps a callback so backends can call
/// `put(...)` without knowing the transport (port of io/publisher.py).
public struct Publisher: Sendable {
    let callback: @Sendable (String) -> Void

    public init(_ callback: @escaping @Sendable (String) -> Void) {
        self.callback = callback
    }

    public func put(_ message: ServerMessage) {
        if let json = try? ProtocolJSON.encodeString(message) {
            callback(json)
        }
    }

    public func put(_ raw: String) {
        callback(raw)
    }
}
