import Testing
@testable import DynamixelProtocol

/// Scripted mock transport: every `write` must match the next expected frame,
/// and queued response bytes are then made available to `readExact`.
final class MockSerialTransport: SerialTransport {
    struct Exchange {
        let expectWrite: [UInt8]
        let respond: [UInt8]
    }

    var script: [Exchange]
    var writes: [[UInt8]] = []
    private var pending: [UInt8] = []
    private(set) var closed = false
    /// Bytes preloaded as stale garbage in the input buffer (flush test).
    var staleBytes: [UInt8] = []

    init(script: [Exchange] = []) {
        self.script = script
    }

    func write(_ bytes: [UInt8]) throws {
        writes.append(bytes)
        guard !script.isEmpty else { return }
        let exchange = script.removeFirst()
        if !exchange.expectWrite.isEmpty {
            #expect(bytes == exchange.expectWrite, "unexpected frame written")
        }
        pending.append(contentsOf: exchange.respond)
    }

    func readExact(_ count: Int) throws -> [UInt8] {
        if !staleBytes.isEmpty {
            let n = min(count, staleBytes.count)
            let out = Array(staleBytes.prefix(n))
            staleBytes.removeFirst(n)
            if n < count {
                throw DynamixelCommunicationError.timeout
            }
            return out
        }
        guard pending.count >= count else {
            throw DynamixelCommunicationError.timeout
        }
        let out = Array(pending.prefix(count))
        pending.removeFirst(count)
        return out
    }

    func bytesToRead() throws -> Int {
        staleBytes.count + pending.count
    }

    func close() {
        closed = true
    }
}

private func statusFrame(id: UInt8, error: UInt8 = 0, params: [UInt8] = []) -> [UInt8] {
    PacketRoundTripTests.statusFrame(id: id, error: error, params: params)
}

@Suite struct DynamixelBusTests {
    @Test func pingExchange() throws {
        let mock = MockSerialTransport(script: [
            .init(expectWrite: DynamixelV2.pingPacket(id: 11), respond: statusFrame(id: 11, params: [0xB0, 0x04, 0x32])),
        ])
        let bus = DynamixelBus(transport: mock)
        #expect(try bus.ping(id: 11))
    }

    @Test func pingTimesOutWithoutResponse() throws {
        let mock = MockSerialTransport(script: [
            .init(expectWrite: DynamixelV2.pingPacket(id: 9), respond: []),
        ])
        let bus = DynamixelBus(transport: mock)
        #expect(try bus.ping(id: 9) == false)
    }

    @Test func typedReadAndWrite() throws {
        let positionRaw = Int32(2048)
        let mock = MockSerialTransport(script: [
            .init(
                expectWrite: DynamixelV2.readPacket(id: 11, address: 132, length: 4),
                respond: statusFrame(id: 11, params: positionRaw.dynamixelLEBytes)
            ),
            .init(
                expectWrite: DynamixelV2.writePacket(id: 11, address: 116, data: Int32(2100).dynamixelLEBytes),
                respond: statusFrame(id: 11)
            ),
        ])
        let bus = DynamixelBus(transport: mock)
        let pos = try XL330.readPresentPosition(bus, id: 11)
        #expect(pos == 0.0)  // 2048 counts == 0 rad
        try bus.write(XL330.goalPosition, id: 11, value: 2100)
    }

    @Test func syncReadReturnsPerIDInOrder() throws {
        let ids: [UInt8] = [10, 11, 12]
        let raws: [Int32] = [2048, 1502, 2958]
        let mock = MockSerialTransport(script: [
            .init(
                expectWrite: DynamixelV2.syncReadPacket(ids: ids, address: 132, length: 4),
                respond: zip(ids, raws).flatMap { statusFrame(id: $0, params: $1.dynamixelLEBytes) }
            ),
        ])
        let bus = DynamixelBus(transport: mock)
        let positions = try XL330.syncReadPresentPosition(bus, ids: ids)
        #expect(positions.count == 3)
        #expect(positions[0] == 0.0)
        #expect(abs(positions[1] - XL330.AnglePosition.fromRaw(1502)) < 1e-15)
        #expect(abs(positions[2] - XL330.AnglePosition.fromRaw(2958)) < 1e-15)
    }

    @Test func syncReadFailsIfOneMotorSilent() throws {
        let ids: [UInt8] = [10, 11]
        let mock = MockSerialTransport(script: [
            .init(
                expectWrite: DynamixelV2.syncReadPacket(ids: ids, address: 132, length: 4),
                respond: statusFrame(id: 10, params: Int32(2048).dynamixelLEBytes)  // id 11 never answers
            ),
        ])
        let bus = DynamixelBus(transport: mock)
        #expect(throws: DynamixelCommunicationError.timeout) {
            _ = try XL330.syncReadPresentPosition(bus, ids: ids)
        }
    }

    @Test func syncWriteHasNoResponse() throws {
        let ids: [UInt8] = [11, 12, 13, 14, 15, 16]
        let positions = [Double](repeating: 0.0, count: 6)
        let expected = DynamixelV2.syncWritePacket(
            ids: ids, address: 116,
            data: positions.map { XL330.AnglePosition.toRaw($0).dynamixelLEBytes })
        let mock = MockSerialTransport(script: [.init(expectWrite: expected, respond: [])])
        let bus = DynamixelBus(transport: mock)
        try XL330.syncWriteGoalPosition(bus, ids: ids, positions: positions)
        #expect(mock.writes.count == 1)
    }

    @Test func staleInputBufferIsFlushedBeforeSend() throws {
        let mock = MockSerialTransport(script: [
            .init(expectWrite: DynamixelV2.pingPacket(id: 11), respond: statusFrame(id: 11, params: [1, 2, 3])),
        ])
        mock.staleBytes = [0xDE, 0xAD, 0xBE, 0xEF]
        let bus = DynamixelBus(transport: mock)
        #expect(try bus.ping(id: 11))
        // The garbage was consumed before the instruction went out.
        #expect(mock.staleBytes.isEmpty)
    }

    @Test func torqueEnableSyncWriteFrames() throws {
        // The exact frame for "torque off everything" — this is the e-stop frame.
        let allIDs: [UInt8] = [10, 11, 12, 13, 14, 15, 16, 17, 18]
        let expected = DynamixelV2.syncWritePacket(
            ids: allIDs, address: 64, data: allIDs.map { _ in [UInt8(0)] })
        let mock = MockSerialTransport(script: [.init(expectWrite: expected, respond: [])])
        let bus = DynamixelBus(transport: mock)
        try XL330.syncWriteTorqueEnable(bus, ids: allIDs, enables: allIDs.map { _ in false })
        #expect(mock.writes.count == 1)
    }
}
