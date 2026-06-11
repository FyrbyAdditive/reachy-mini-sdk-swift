import Foundation
import ReachyMiniProtocol

// The gst-plugins-rs webrtc signalling protocol (the daemon-local signaling
// server upstream's webrtcsink embeds on ws://127.0.0.1:8443). Speaking the
// same protocol keeps the Python SDK's LAN WebRTC backend and the central
// relay loopback compatible with the Swift daemon.
//
// Vocabulary (from media/central_signaling_relay.py + webrtc_utils.py):
//   server -> client: welcome{peerId}, sessionStarted{sessionId, peerId},
//                     peerStatusChanged{peerId, roles, meta},
//                     list -> {producers: [{id, meta}]},
//                     peer{sessionId, sdp|ice}, endSession{sessionId},
//                     error{details}
//   client -> server: setPeerStatus{roles, meta}, list, startSession{peerId},
//                     peer{sessionId, sdp|ice}, endSession{sessionId}

public enum SignalingMessage: Equatable, Sendable {
    case welcome(peerID: String)
    case setPeerStatus(roles: [String], meta: JSONValue?)
    case peerStatusChanged(peerID: String, roles: [String], meta: JSONValue?)
    case list
    case listReply(producers: [(id: String, meta: JSONValue?)])
    case startSession(peerID: String)
    case sessionStarted(sessionID: String, peerID: String)
    case peer(sessionID: String, sdp: JSONValue?, ice: JSONValue?)
    case endSession(sessionID: String)
    case error(details: String)

    public static func == (a: SignalingMessage, b: SignalingMessage) -> Bool {
        (try? a.encodedString()) == (try? b.encodedString())
    }

    public func encodedString() throws -> String {
        var dict: [String: JSONValue]
        switch self {
        case .welcome(let peerID):
            dict = ["type": .string("welcome"), "peerId": .string(peerID)]
        case .setPeerStatus(let roles, let meta):
            dict = ["type": .string("setPeerStatus"), "roles": .array(roles.map { .string($0) })]
            if let meta { dict["meta"] = meta }
        case .peerStatusChanged(let peerID, let roles, let meta):
            dict = [
                "type": .string("peerStatusChanged"),
                "peerId": .string(peerID),
                "roles": .array(roles.map { .string($0) }),
            ]
            if let meta { dict["meta"] = meta }
        case .list:
            dict = ["type": .string("list")]
        case .listReply(let producers):
            dict = [
                "type": .string("list"),
                "producers": .array(producers.map { producer in
                    var obj: [String: JSONValue] = ["id": .string(producer.id)]
                    if let meta = producer.meta { obj["meta"] = meta }
                    return .object(obj)
                }),
            ]
        case .startSession(let peerID):
            dict = ["type": .string("startSession"), "peerId": .string(peerID)]
        case .sessionStarted(let sessionID, let peerID):
            dict = [
                "type": .string("sessionStarted"),
                "sessionId": .string(sessionID),
                "peerId": .string(peerID),
            ]
        case .peer(let sessionID, let sdp, let ice):
            dict = ["type": .string("peer"), "sessionId": .string(sessionID)]
            if let sdp { dict["sdp"] = sdp }
            if let ice { dict["ice"] = ice }
        case .endSession(let sessionID):
            dict = ["type": .string("endSession"), "sessionId": .string(sessionID)]
        case .error(let details):
            dict = ["type": .string("error"), "details": .string(details)]
        }
        let encoder = JSONEncoder()
        encoder.outputFormatting = [.sortedKeys, .withoutEscapingSlashes]
        let data = try encoder.encode(JSONValue.object(dict))
        return String(decoding: data, as: UTF8.self)
    }

    public static func decode(_ text: String) -> SignalingMessage? {
        guard let value = try? JSONDecoder().decode(JSONValue.self, from: Data(text.utf8)),
              let type = value["type"]?.stringValue
        else {
            return nil
        }
        switch type {
        case "welcome":
            guard let peerID = value["peerId"]?.stringValue else { return nil }
            return .welcome(peerID: peerID)
        case "setPeerStatus":
            let roles = value["roles"]?.arrayValue?.compactMap(\.stringValue) ?? []
            return .setPeerStatus(roles: roles, meta: value["meta"])
        case "peerStatusChanged":
            guard let peerID = value["peerId"]?.stringValue else { return nil }
            let roles = value["roles"]?.arrayValue?.compactMap(\.stringValue) ?? []
            return .peerStatusChanged(peerID: peerID, roles: roles, meta: value["meta"])
        case "list":
            if let producers = value["producers"]?.arrayValue {
                return .listReply(producers: producers.compactMap { p in
                    guard let id = p["id"]?.stringValue else { return nil }
                    return (id, p["meta"])
                })
            }
            return .list
        case "startSession":
            guard let peerID = value["peerId"]?.stringValue else { return nil }
            return .startSession(peerID: peerID)
        case "sessionStarted":
            guard let sessionID = value["sessionId"]?.stringValue,
                  let peerID = value["peerId"]?.stringValue
            else { return nil }
            return .sessionStarted(sessionID: sessionID, peerID: peerID)
        case "peer":
            guard let sessionID = value["sessionId"]?.stringValue else { return nil }
            return .peer(sessionID: sessionID, sdp: value["sdp"], ice: value["ice"])
        case "endSession":
            guard let sessionID = value["sessionId"]?.stringValue else { return nil }
            return .endSession(sessionID: sessionID)
        case "error":
            return .error(details: value["details"]?.stringValue ?? "")
        default:
            return nil
        }
    }
}

/// Transport-agnostic signaling hub: peers register over any text channel
/// (the WS front end wires `send` per connection), producers announce roles,
/// consumers start sessions, and `peer` messages relay between the two ends
/// of each session. Mirrors the gst-plugins-rs signalling server semantics.
public final class GstSignalingHub: @unchecked Sendable {
    struct PeerState {
        let send: @Sendable (String) -> Void
        var roles: [String] = []
        var meta: JSONValue?
    }

    struct Session {
        let producerID: String
        let consumerID: String
    }

    private let lock = NSLock()
    private var peers: [String: PeerState] = [:]
    private var sessions: [String: Session] = [:]

    public init() {}

    /// Register a connection; sends `welcome` and returns the peer id.
    public func connect(send: @escaping @Sendable (String) -> Void) -> String {
        let peerID = UUID().uuidString.lowercased()
        lock.withLock {
            peers[peerID] = PeerState(send: send)
        }
        try? send(SignalingMessage.welcome(peerID: peerID).encodedString())
        return peerID
    }

    public func disconnect(peerID: String) {
        let toEnd: [(sessionID: String, otherEnd: PeerState?)] = lock.withLock {
            peers.removeValue(forKey: peerID)
            let affected = sessions.filter { $0.value.producerID == peerID || $0.value.consumerID == peerID }
            for key in affected.keys {
                sessions.removeValue(forKey: key)
            }
            return affected.map { sessionID, session in
                let otherID = session.producerID == peerID ? session.consumerID : session.producerID
                return (sessionID, peers[otherID])
            }
        }
        for (sessionID, other) in toEnd {
            if let other, let text = try? SignalingMessage.endSession(sessionID: sessionID).encodedString() {
                other.send(text)
            }
        }
    }

    public func handle(_ text: String, from peerID: String) {
        guard let message = SignalingMessage.decode(text) else {
            sendTo(peerID, .error(details: "unparseable message"))
            return
        }
        switch message {
        case .setPeerStatus(let roles, let meta):
            let observers: [PeerState] = lock.withLock {
                peers[peerID]?.roles = roles
                peers[peerID]?.meta = meta
                return peers.filter { $0.key != peerID }.map(\.value)
            }
            // Announce producers to everyone else (listener discovery).
            if roles.contains("producer"),
               let text = try? SignalingMessage.peerStatusChanged(peerID: peerID, roles: roles, meta: meta).encodedString()
            {
                for observer in observers {
                    observer.send(text)
                }
            }

        case .list:
            let producers: [(String, JSONValue?)] = lock.withLock {
                peers.filter { $0.value.roles.contains("producer") }
                    .map { ($0.key, $0.value.meta) }
                    .sorted { $0.0 < $1.0 }
            }
            sendTo(peerID, .listReply(producers: producers))

        case .startSession(let producerID):
            let producer: PeerState? = lock.withLock { peers[producerID] }
            guard let producer, producer.roles.contains("producer") else {
                sendTo(peerID, .error(details: "no such producer \(producerID)"))
                return
            }
            let sessionID = UUID().uuidString.lowercased()
            lock.withLock {
                sessions[sessionID] = Session(producerID: producerID, consumerID: peerID)
            }
            // Both ends learn the session; the producer starts negotiating
            // (robot is the offerer).
            sendTo(peerID, .sessionStarted(sessionID: sessionID, peerID: producerID))
            if let text = try? SignalingMessage.sessionStarted(sessionID: sessionID, peerID: peerID).encodedString() {
                producer.send(text)
            }

        case .peer(let sessionID, let sdp, let ice):
            guard let other = otherEnd(of: sessionID, relativeTo: peerID) else {
                sendTo(peerID, .error(details: "no such session \(sessionID)"))
                return
            }
            if let text = try? SignalingMessage.peer(sessionID: sessionID, sdp: sdp, ice: ice).encodedString() {
                other.send(text)
            }

        case .endSession(let sessionID):
            let other: PeerState? = lock.withLock {
                guard let session = sessions.removeValue(forKey: sessionID) else { return nil }
                let otherID = session.producerID == peerID ? session.consumerID : session.producerID
                return peers[otherID]
            }
            if let other, let text = try? SignalingMessage.endSession(sessionID: sessionID).encodedString() {
                other.send(text)
            }

        default:
            break  // server-only message types from a client: ignore
        }
    }

    private func otherEnd(of sessionID: String, relativeTo peerID: String) -> PeerState? {
        lock.withLock {
            guard let session = sessions[sessionID] else { return nil }
            let otherID = session.producerID == peerID ? session.consumerID : session.producerID
            return peers[otherID]
        }
    }

    private func sendTo(_ peerID: String, _ message: SignalingMessage) {
        let peer: PeerState? = lock.withLock { peers[peerID] }
        if let peer, let text = try? message.encodedString() {
            peer.send(text)
        }
    }
}
