import DynamixelProtocol
import Foundation

// Test doubles shared by the Dynamixel and MotorController test suites.

/// Scripted mock transport: each write may be matched against an expected
/// frame and queues response bytes for subsequent reads.
public final class MockSerialTransport: SerialTransport, @unchecked Sendable {
    public struct Exchange {
        public let expectWrite: [UInt8]
        public let respond: [UInt8]

        public init(expectWrite: [UInt8] = [], respond: [UInt8]) {
            self.expectWrite = expectWrite
            self.respond = respond
        }
    }

    private let lock = NSLock()
    public private(set) var script: [Exchange]
    public private(set) var writes: [[UInt8]] = []
    /// Frames whose expectation failed (checked by tests).
    public private(set) var mismatches: [(expected: [UInt8], got: [UInt8])] = []
    private var pending: [UInt8] = []
    public private(set) var closed = false
    /// Bytes preloaded as stale garbage in the input buffer.
    public var staleBytes: [UInt8] = []
    /// When the script is exhausted, an optional generator provides
    /// responses (for long-running loop tests).
    public var fallback: (([UInt8]) -> [UInt8])?

    public init(script: [Exchange] = []) {
        self.script = script
    }

    public func appendExchange(_ exchange: Exchange) {
        lock.withLock { script.append(exchange) }
    }

    public func write(_ bytes: [UInt8]) throws {
        try lock.withLock {
            writes.append(bytes)
            if script.isEmpty {
                if let fallback {
                    pending.append(contentsOf: fallback(bytes))
                    return
                }
                throw DynamixelCommunicationError.timeout
            }
            let exchange = script.removeFirst()
            if !exchange.expectWrite.isEmpty, bytes != exchange.expectWrite {
                mismatches.append((exchange.expectWrite, bytes))
            }
            pending.append(contentsOf: exchange.respond)
        }
    }

    public func readExact(_ count: Int) throws -> [UInt8] {
        try lock.withLock {
            if !staleBytes.isEmpty {
                let n = Swift.min(count, staleBytes.count)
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
    }

    public func bytesToRead() throws -> Int {
        lock.withLock { staleBytes.count + pending.count }
    }

    public func close() {
        lock.withLock { closed = true }
    }
}

/// Build a valid status frame (robot -> host) for tests.
public func makeStatusFrame(id: UInt8, error: UInt8 = 0, params: [UInt8] = []) -> [UInt8] {
    var bytes: [UInt8] = [0xFF, 0xFF, 0xFD, 0x00, id]
    let length = UInt16(params.count + 4)
    bytes.append(UInt8(length & 0xFF))
    bytes.append(UInt8(length >> 8))
    bytes.append(0x55)
    bytes.append(error)
    bytes.append(contentsOf: params)
    let crc = DynamixelV2.crc(bytes)
    bytes.append(UInt8(crc & 0xFF))
    bytes.append(UInt8(crc >> 8))
    return bytes
}
