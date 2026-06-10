import Foundation

/// Abstraction over a serial port so the bus logic is testable against a mock.
/// The production implementation (POSIX + IOSSIOSPEED, in MotorController)
/// configures the rustypot/rmmc timeout of 10 ms at open time; `readExact`
/// throws `DynamixelCommunicationError.timeout` when it elapses.
public protocol SerialTransport: AnyObject {
    /// Write all bytes (throws `.timeout` on failure, like rustypot's
    /// `write_all` mapping every error to TimeoutError).
    func write(_ bytes: [UInt8]) throws
    /// Read exactly `count` bytes or throw `.timeout` / `.interrupted`.
    func readExact(_ count: Int) throws -> [UInt8]
    /// Number of bytes available to read without blocking.
    func bytesToRead() throws -> Int
    func close()
}

/// Port of rustypot's `Protocol` trait IO logic (mod.rs @ 953e9be):
/// flush-before-send, header+payload status reads, ping/read/write/sync ops.
public final class DynamixelBus {
    // rustypot Protocol::MAX_FLUSH_RETRIES / FLUSH_RETRY_DELAY_MS
    static let maxFlushRetries = 3
    static let flushRetryDelay: TimeInterval = 0.005

    let transport: SerialTransport
    /// Optional delay after each transaction (rustypot `with_post_delay`).
    let postDelay: TimeInterval?

    public init(transport: SerialTransport, postDelay: TimeInterval? = nil) {
        self.transport = transport
        self.postDelay = postDelay
    }

    public func close() {
        transport.close()
    }

    // MARK: - High-level operations (mirror rustypot Protocol trait)

    /// Ping: true if the motor answered with a valid status packet.
    public func ping(id: UInt8) throws -> Bool {
        try sendInstruction(DynamixelV2.pingPacket(id: id))
        let ok = (try? readStatusPacket(senderID: id)) != nil
        try afterTransaction()
        return ok
    }

    public func reboot(id: UInt8) throws -> Bool {
        try sendInstruction(DynamixelV2.rebootPacket(id: id))
        let ok = (try? readStatusPacket(senderID: id)) != nil
        try afterTransaction()
        return ok
    }

    public func factoryReset(id: UInt8, conserveIDOnly: Bool, conserveIDAndBaudrate: Bool) throws {
        try sendInstruction(DynamixelV2.factoryResetPacket(
            id: id, conserveIDOnly: conserveIDOnly, conserveIDAndBaudrate: conserveIDAndBaudrate))
        _ = try readStatusPacket(senderID: id)
        try afterTransaction()
    }

    /// Read raw register bytes.
    public func read(id: UInt8, address: UInt8, length: UInt8) throws -> [UInt8] {
        try sendInstruction(DynamixelV2.readPacket(id: id, address: address, length: length))
        let status = try readStatusPacket(senderID: id)
        try afterTransaction()
        return status.params
    }

    /// Write raw register bytes (waits for the status reply).
    public func write(id: UInt8, address: UInt8, data: [UInt8]) throws {
        try sendInstruction(DynamixelV2.writePacket(id: id, address: address, data: data))
        _ = try readStatusPacket(senderID: id)
        try afterTransaction()
    }

    /// Sync read: one status packet per id, in order.
    public func syncRead(ids: [UInt8], address: UInt8, length: UInt8) throws -> [[UInt8]] {
        try sendInstruction(DynamixelV2.syncReadPacket(ids: ids, address: address, length: length))
        var result: [[UInt8]] = []
        for id in ids {
            let status = try readStatusPacket(senderID: id)
            result.append(status.params)
        }
        try afterTransaction()
        return result
    }

    /// Sync write: broadcast, no status replies.
    public func syncWrite(ids: [UInt8], address: UInt8, data: [[UInt8]]) throws {
        try sendInstruction(DynamixelV2.syncWritePacket(ids: ids, address: address, data: data))
        try afterTransaction()
    }

    /// Send a pre-built raw packet and collect whatever reply bytes arrive
    /// (rmmc `write_raw_packet` equivalent for debug tooling).
    public func writeRawPacket(_ bytes: [UInt8]) throws -> [UInt8] {
        try sendInstruction(bytes)
        Thread.sleep(forTimeInterval: 0.01)
        let n = try transport.bytesToRead()
        guard n > 0 else { return [] }
        return try transport.readExact(n)
    }

    // MARK: - Internals

    private func afterTransaction() throws {
        if let postDelay {
            Thread.sleep(forTimeInterval: postDelay)
        }
    }

    func sendInstruction(_ bytes: [UInt8]) throws {
        // Before sending, the input buffer should be empty (a non-empty buffer
        // means an old corrupted message must be flushed). rustypot
        // send_instruction_packet -> flush_if_needed.
        try flushIfNeeded()
        do {
            try transport.write(bytes)
        } catch {
            throw DynamixelCommunicationError.timeout
        }
    }

    func readStatusPacket(senderID: UInt8) throws -> DynamixelV2.StatusPacket {
        let header = try transport.readExact(DynamixelV2.headerSize)
        let payloadSize = try DynamixelV2.payloadSize(header: header)
        let payload = try transport.readExact(payloadSize)
        return try DynamixelV2.parseStatusPacket(header + payload, senderID: senderID)
    }

    private func flushIfNeeded() throws {
        for _ in 1...Self.maxFlushRetries {
            if try transport.bytesToRead() == 0 {
                return
            }
            try flush()
            Thread.sleep(forTimeInterval: Self.flushRetryDelay)
        }
        if try transport.bytesToRead() == 0 {
            return
        }
        throw DynamixelCommunicationError.timeout
    }

    private func flush() throws {
        let n = try transport.bytesToRead()
        if n > 0 {
            _ = try transport.readExact(n)
        }
    }
}
