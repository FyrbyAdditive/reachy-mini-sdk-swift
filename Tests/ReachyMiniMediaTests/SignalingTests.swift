import Foundation
import Testing
import ReachyMiniProtocol
@testable import ReachyMiniMedia

@Suite struct SignalingHubTests {
    final class FakePeer: @unchecked Sendable {
        let lock = NSLock()
        var received: [SignalingMessage] = []

        func sender() -> @Sendable (String) -> Void {
            { [weak self] text in
                guard let self, let msg = SignalingMessage.decode(text) else { return }
                self.lock.withLock { self.received.append(msg) }
            }
        }

        var messages: [SignalingMessage] {
            lock.withLock { received }
        }
    }

    @Test func producerConsumerSessionFlow() throws {
        let hub = GstSignalingHub()
        let robot = FakePeer()
        let browser = FakePeer()

        let robotID = hub.connect(send: robot.sender())
        let browserID = hub.connect(send: browser.sender())

        // welcome on connect.
        guard case .welcome(let welcomedRobotID) = robot.messages[0] else {
            Issue.record("no welcome")
            return
        }
        #expect(welcomedRobotID == robotID)

        // Robot registers as producer (like webrtcsink: meta name reachymini).
        hub.handle(
            try SignalingMessage.setPeerStatus(
                roles: ["producer"],
                meta: .object(["name": .string("reachymini")])
            ).encodedString(),
            from: robotID
        )
        // The browser saw the producer announcement.
        let announced = browser.messages.contains { msg in
            if case .peerStatusChanged(let id, let roles, _) = msg {
                return id == robotID && roles == ["producer"]
            }
            return false
        }
        #expect(announced)

        // list returns the producer with its meta.
        hub.handle(try SignalingMessage.list.encodedString(), from: browserID)
        guard case .listReply(let producers) = browser.messages.last else {
            Issue.record("no list reply: \(browser.messages)")
            return
        }
        #expect(producers.count == 1 && producers[0].id == robotID)
        #expect(producers[0].meta?["name"]?.stringValue == "reachymini")

        // startSession: both ends get sessionStarted with the same id.
        hub.handle(try SignalingMessage.startSession(peerID: robotID).encodedString(), from: browserID)
        guard case .sessionStarted(let sessionA, let producerRef) = browser.messages.last,
              case .sessionStarted(let sessionB, let consumerRef) = robot.messages.last
        else {
            Issue.record("missing sessionStarted")
            return
        }
        #expect(sessionA == sessionB)
        #expect(producerRef == robotID && consumerRef == browserID)

        // Robot (offerer) sends SDP through the session; browser receives it.
        let sdp = JSONValue.object(["type": .string("offer"), "sdp": .string("v=0...")])
        hub.handle(try SignalingMessage.peer(sessionID: sessionA, sdp: sdp, ice: nil).encodedString(), from: robotID)
        guard case .peer(let sid, let receivedSDP, _) = browser.messages.last else {
            Issue.record("sdp not relayed")
            return
        }
        #expect(sid == sessionA)
        #expect(receivedSDP?["type"]?.stringValue == "offer")

        // ICE the other way.
        let ice = JSONValue.object(["candidate": .string("candidate:1 ..."), "sdpMLineIndex": .number(0)])
        hub.handle(try SignalingMessage.peer(sessionID: sessionA, sdp: nil, ice: ice).encodedString(), from: browserID)
        guard case .peer(_, _, let receivedICE) = robot.messages.last else {
            Issue.record("ice not relayed")
            return
        }
        #expect(receivedICE?["candidate"]?.stringValue?.hasPrefix("candidate:1") == true)

        // endSession reaches the other end.
        hub.handle(try SignalingMessage.endSession(sessionID: sessionA).encodedString(), from: browserID)
        guard case .endSession(let endedID) = robot.messages.last else {
            Issue.record("endSession not relayed")
            return
        }
        #expect(endedID == sessionA)
    }

    @Test func disconnectEndsSessions() throws {
        let hub = GstSignalingHub()
        let robot = FakePeer()
        let browser = FakePeer()
        let robotID = hub.connect(send: robot.sender())
        let browserID = hub.connect(send: browser.sender())
        hub.handle(try SignalingMessage.setPeerStatus(roles: ["producer"], meta: nil).encodedString(), from: robotID)
        hub.handle(try SignalingMessage.startSession(peerID: robotID).encodedString(), from: browserID)

        hub.disconnect(peerID: browserID)
        guard case .endSession = robot.messages.last else {
            Issue.record("producer not notified of consumer disconnect: \(robot.messages)")
            return
        }
    }

    @Test func messagesRoundTrip() throws {
        let samples: [SignalingMessage] = [
            .welcome(peerID: "abc"),
            .setPeerStatus(roles: ["producer"], meta: .object(["name": .string("reachymini"), "transport": .string("usb")])),
            .list,
            .startSession(peerID: "abc"),
            .sessionStarted(sessionID: "s1", peerID: "abc"),
            .peer(sessionID: "s1", sdp: .object(["type": .string("offer"), "sdp": .string("v=0")]), ice: nil),
            .peer(sessionID: "s1", sdp: nil, ice: .object(["candidate": .string(""), "sdpMLineIndex": .number(0)])),
            .endSession(sessionID: "s1"),
        ]
        for message in samples {
            let encoded = try message.encodedString()
            let decoded = try #require(SignalingMessage.decode(encoded), "decode failed: \(encoded)")
            #expect(decoded == message, "round trip mismatch: \(encoded)")
        }
        // Upstream relay shapes parse correctly.
        let upstreamPeer = #"{"type":"peer","sessionId":"s9","sdp":{"type":"offer","sdp":"v=0"}}"#
        guard case .peer(let sid, let sdp, _) = try #require(SignalingMessage.decode(upstreamPeer)) else {
            Issue.record("bad decode")
            return
        }
        #expect(sid == "s9" && sdp?["type"]?.stringValue == "offer")
    }
}
