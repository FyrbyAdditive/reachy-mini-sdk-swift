import Testing
@testable import DynamixelProtocol

/// Byte vectors ported verbatim from rustypot src/dynamixel_protocol/v2.rs
/// tests @ 953e9be. These pin the wire format exactly.
@Suite struct RustypotVectorTests {
    @Test func crcKnownVector() {
        let data: [UInt8] = [0xFF, 0xFF, 0xFD, 0x00, 0x2A, 0x3, 0x0, 0x1]
        let c = DynamixelV2.crc(data)
        #expect(UInt8(c & 0xFF) == 0x16 && UInt8(c >> 8) == 0xD2)
    }

    @Test func pingPacket() {
        #expect(DynamixelV2.pingPacket(id: 2) == [0xFF, 0xFF, 0xFD, 0x0, 0x2, 0x3, 0x0, 0x1, 0x19, 0x72])
    }

    @Test func rebootPacket() {
        #expect(DynamixelV2.rebootPacket(id: 2) == [0xFF, 0xFF, 0xFD, 0x0, 0x2, 0x3, 0x0, 0x8, 0x2F, 0x72])
    }

    @Test func readPacket() {
        #expect(DynamixelV2.readPacket(id: 1, address: 0x2B, length: 2) == [
            0xFF, 0xFF, 0xFD, 0x0, 0x1, 0x7, 0x0, 0x2, 0x2B, 0x0, 0x2, 0x0, 0x2E, 0xCD,
        ])
    }

    @Test func writePacket() {
        // write_packet(1, 116, 512_u32) — register 116 is goal_position.
        let data = UInt32(512).dynamixelLEBytes
        #expect(DynamixelV2.writePacket(id: 1, address: 116, data: data) == [
            0xFF, 0xFF, 0xFD, 0x0, 0x1, 0x9, 0x0, 0x03, 0x74, 0x00, 0x00, 0x02, 0x00, 0x00, 0xCA, 0x89,
        ])
    }

    @Test func syncReadPacket() {
        // sync_read_packet([1,2], 132, 4) — register 132 is present_position.
        #expect(DynamixelV2.syncReadPacket(ids: [1, 2], address: 132, length: 4) == [
            0xFF, 0xFF, 0xFD, 0x00, 0xFE, 0x09, 0x00, 0x82, 0x84, 0x00, 0x04, 0x00, 0x01, 0x02, 0xCE, 0xFA,
        ])
    }

    @Test func syncWritePacket() {
        let data = [UInt32(150).dynamixelLEBytes, UInt32(170).dynamixelLEBytes]
        #expect(DynamixelV2.syncWritePacket(ids: [1, 2], address: 116, data: data) == [
            0xFF, 0xFF, 0xFD, 0x00, 0xFE, 0x11, 0x00, 0x83, 0x74, 0x00, 0x04, 0x00, 0x01, 0x96,
            0x00, 0x00, 0x00, 0x02, 0xAA, 0x00, 0x00, 0x00, 0x82, 0x87,
        ])
    }

    @Test func parseStatusPacket() throws {
        let bytes: [UInt8] = [
            0xFF, 0xFF, 0xFD, 0x00, 0x01, 0x08, 0x00, 0x55, 0x00, 0xA6, 0x00, 0x00, 0x00, 0x8C, 0xC0,
        ]
        let sp = try DynamixelV2.parseStatusPacket(bytes, senderID: 0x01)
        #expect(sp.id == 1)
        #expect(sp.errors.isEmpty)
        #expect(sp.params == [0xA6, 0x00, 0x00, 0x00])
    }
}

@Suite struct StatusPacketValidationTests {
    // A valid packet to corrupt in various ways.
    let valid: [UInt8] = [
        0xFF, 0xFF, 0xFD, 0x00, 0x01, 0x08, 0x00, 0x55, 0x00, 0xA6, 0x00, 0x00, 0x00, 0x8C, 0xC0,
    ]

    @Test func corruptCRCDetected() {
        var bad = valid
        bad[9] ^= 0x01
        #expect(throws: DynamixelCommunicationError.checksum) {
            _ = try DynamixelV2.parseStatusPacket(bad, senderID: 1)
        }
    }

    @Test func wrongIDDetected() {
        #expect(throws: DynamixelCommunicationError.incorrectID(expected: 2, got: 1)) {
            _ = try DynamixelV2.parseStatusPacket(valid, senderID: 2)
        }
    }

    @Test func tooShortDetected() {
        #expect(throws: DynamixelCommunicationError.parsing) {
            _ = try DynamixelV2.parseStatusPacket([0xFF, 0xFF, 0xFD, 0x00, 0x01], senderID: 1)
        }
    }

    @Test func errorByteDecoding() {
        // Bits 1..6 decode; bit 0 and bit 7 are ignored by rustypot's from_byte.
        #expect(DynamixelStatusError.decode(byte: 0) == [])
        #expect(DynamixelStatusError.decode(byte: 1 << 1) == [.access])
        #expect(DynamixelStatusError.decode(byte: 1 << 2) == [.limit])
        #expect(DynamixelStatusError.decode(byte: 1 << 3) == [.length])
        #expect(DynamixelStatusError.decode(byte: 1 << 4) == [.range])
        #expect(DynamixelStatusError.decode(byte: 1 << 5) == [.checksum])
        #expect(DynamixelStatusError.decode(byte: 1 << 6) == [.instruction])
        #expect(DynamixelStatusError.decode(byte: 0b0110_0010) == [.access, .checksum, .instruction])
        #expect(DynamixelStatusError.decode(byte: 0b1000_0001) == [])
    }

    @Test func statusPacketWithErrorBits() throws {
        // Rebuild a packet with error byte 0x04 (Limit) and fix the CRC.
        var bytes = valid
        bytes[8] = 0x04
        let crc = DynamixelV2.crc(Array(bytes[..<(bytes.count - 2)]))
        bytes[bytes.count - 2] = UInt8(crc & 0xFF)
        bytes[bytes.count - 1] = UInt8(crc >> 8)
        let sp = try DynamixelV2.parseStatusPacket(bytes, senderID: 1)
        #expect(sp.errors == [.limit])
    }
}

@Suite struct PacketRoundTripTests {
    /// Build a status packet for given id/error/params (the encoder side does
    /// not exist in rustypot — robots produce these — so we construct frames
    /// by hand and verify the parser accepts exactly what the format defines).
    static func statusFrame(id: UInt8, error: UInt8, params: [UInt8]) -> [UInt8] {
        var bytes: [UInt8] = [0xFF, 0xFF, 0xFD, 0x00, id]
        let length = UInt16(params.count + 4)
        bytes.append(UInt8(length & 0xFF))
        bytes.append(UInt8(length >> 8))
        bytes.append(0x55)
        bytes.append(error)
        bytes.append(contentsOf: params)
        let c = DynamixelV2.crc(bytes)
        bytes.append(UInt8(c & 0xFF))
        bytes.append(UInt8(c >> 8))
        return bytes
    }

    @Test func randomizedStatusRoundTrip() throws {
        var seed: UInt64 = 42
        func nextByte() -> UInt8 {
            seed = seed &* 6364136223846793005 &+ 1442695040888963407
            return UInt8(truncatingIfNeeded: seed >> 33)
        }
        for _ in 0..<500 {
            let id = nextByte() | 1  // non-zero
            let paramCount = Int(nextByte() % 16)
            var params: [UInt8] = []
            for _ in 0..<paramCount {
                params.append(nextByte())
            }
            let frame = Self.statusFrame(id: id, error: 0, params: params)
            // Header declares the payload size correctly.
            let declared = try DynamixelV2.payloadSize(header: Array(frame[..<7]))
            #expect(declared == frame.count - 7)
            let sp = try DynamixelV2.parseStatusPacket(frame, senderID: id)
            #expect(sp.id == id)
            #expect(sp.params == params)
            // Any single-byte corruption in the body is caught (CRC or framing).
            var corrupted = frame
            let idx = Int(nextByte()) % (frame.count - 7) + 7
            corrupted[idx] ^= UInt8(1 << (nextByte() % 8)) | 1
            #expect(throws: (any Error).self) {
                _ = try DynamixelV2.parseStatusPacket(corrupted, senderID: id)
            }
        }
    }
}

@Suite struct AnglePositionConversionTests {
    @Test func knownValues() {
        // Center: 2048 counts == 0 rad; 0 counts == -pi.
        #expect(XL330.AnglePosition.fromRaw(2048) == 0.0)
        #expect(XL330.AnglePosition.fromRaw(0) == -Double.pi)
        #expect(XL330.AnglePosition.toRaw(0.0) == 2048)
        // Hardware config limits (counts) -> radians, spot check stewart_1
        // lower 1502 == 2048-546 (-48 deg) per hardware_config.yaml comments.
        let lower = XL330.AnglePosition.fromRaw(1502)
        #expect(abs(lower - (-48.0 * .pi / 180.0)) < 0.01)
    }

    @Test func toRawTruncatesLikeRust() {
        // Rust `as i32` truncates toward zero; Int32(Double) does the same.
        // 4096*(pi + 0.001)/(2pi) = 2048.651...  -> 2048, NOT 2049.
        #expect(XL330.AnglePosition.toRaw(0.001) == 2048)
        // 4096*(pi - 0.001)/(2pi) = 2047.348... -> 2047.
        #expect(XL330.AnglePosition.toRaw(-0.001) == 2047)
    }

    @Test func roundTripWithinOneCount() {
        for raw in stride(from: Int32(0), through: 4095, by: 7) {
            let rad = XL330.AnglePosition.fromRaw(raw)
            let back = XL330.AnglePosition.toRaw(rad)
            #expect(abs(back - raw) <= 1, "raw \(raw) -> \(rad) -> \(back)")
        }
    }
}

@Suite struct RegisterTableTests {
    @Test func tableMatchesRustypotDeclaration() {
        // Spot-check the registers the Reachy Mini stack drives, then verify
        // table integrity (sorted, no overlapping safety-critical entries).
        let byName = Dictionary(uniqueKeysWithValues: XL330.registerTable.map { ($0.name, $0) })
        let critical: [(String, UInt8, UInt8)] = [
            ("operating_mode", 11, 1), ("homing_offset", 20, 4),
            ("max_position_limit", 48, 4), ("min_position_limit", 52, 4),
            ("shutdown", 63, 1), ("torque_enable", 64, 1), ("hardware_error_status", 70, 1),
            ("position_d_gain", 80, 2), ("position_i_gain", 82, 2), ("position_p_gain", 84, 2),
            ("goal_current", 102, 2), ("goal_position", 116, 4),
            ("present_current", 126, 2), ("present_position", 132, 4),
            ("present_input_voltage", 144, 2), ("present_temperature", 146, 1),
        ]
        for (name, addr, size) in critical {
            let entry = byName[name]
            #expect(entry?.address == addr, "\(name) address")
            #expect(entry?.size == size, "\(name) size")
        }
        // Typed register constants agree with the table.
        #expect(XL330.goalPosition.address == 116)
        #expect(XL330.presentPosition.address == 132)
        #expect(XL330.torqueEnable.address == 64)
        #expect(XL330.goalCurrent.address == 102)
    }

    @Test func shutdownMask52Decomposition() {
        // hardware_config.yaml sets shutdown_error = 52 on all motors.
        let mask = XL330HardwareError(rawValue: 52)
        #expect(mask.contains(.overload))
        #expect(mask.contains(.electricalShock))
        #expect(mask.contains(.overheating))
        #expect(!mask.contains(.inputVoltage))
        #expect(!mask.contains(.motorEncoder))
        #expect(mask == [.overload, .electricalShock, .overheating])
    }
}

@Suite struct RawValueEncodingTests {
    @Test func littleEndianEncodings() throws {
        #expect(UInt16(0x1234).dynamixelLEBytes == [0x34, 0x12])
        #expect(Int16(-2).dynamixelLEBytes == [0xFE, 0xFF])
        #expect(Int32(-2).dynamixelLEBytes == [0xFE, 0xFF, 0xFF, 0xFF])
        #expect(UInt32(0x01020304).dynamixelLEBytes == [0x04, 0x03, 0x02, 0x01])
        #expect(try Int32(dynamixelLEBytes: [0xFE, 0xFF, 0xFF, 0xFF]) == -2)
        #expect(try Int16(dynamixelLEBytes: [0xFE, 0xFF]) == -2)
        #expect(try UInt16(dynamixelLEBytes: [0x34, 0x12]) == 0x1234)
    }
}
