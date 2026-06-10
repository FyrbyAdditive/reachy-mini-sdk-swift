// Port of rustypot src/dynamixel_protocol/v2.rs @ 953e9be.
//
// Dynamixel Protocol 2.0 wire codec: instruction packet builders, status
// packet parsing, CRC-16. Byte-for-byte identical to rustypot (pinned by the
// test vectors ported from its test suite). Note: like rustypot, this codec
// does NOT implement the official spec's 0xFF 0xFF 0xFD byte stuffing —
// fidelity to the reference implementation takes precedence.

/// Communication-level failures, mirroring rustypot's `CommunicationErrorKind`.
public enum DynamixelCommunicationError: Error, Equatable, Sendable {
    /// Incorrect checksum on a received status packet.
    case checksum
    /// Could not parse an incoherent message.
    case parsing
    /// Serial timeout.
    case timeout
    /// Interrupted system call (transient, retryable like timeout).
    case interrupted
    /// Response id differs from the queried id (expected, got).
    case incorrectID(expected: UInt8, got: UInt8)
    /// Operation not supported.
    case unsupported
}

/// Status-packet error flags, mirroring rustypot's `DynamixelErrorV2`
/// (decoded from bits 1...6 of the error byte; bit 7 is ResultFail).
public enum DynamixelStatusError: UInt8, CaseIterable, Sendable {
    case access = 1
    case limit = 2
    case length = 3
    case range = 4
    case checksum = 5
    case instruction = 6
    case resultFail = 7

    public static func decode(byte: UInt8) -> [DynamixelStatusError] {
        // rustypot iterates bits 1..7 (exclusive), so ResultFail (bit 7) is
        // never produced by from_byte; replicate exactly.
        (1..<7).compactMap { bit in
            byte & (1 << bit) != 0 ? DynamixelStatusError(rawValue: bit) : nil
        }
    }
}

public enum DynamixelV2 {
    public static let broadcastID: UInt8 = 0xFE
    public static let headerSize = 7

    public enum Instruction: UInt8, Sendable {
        case ping = 0x01
        case read = 0x02
        case write = 0x03
        case factoryReset = 0x06
        case reboot = 0x08
        case syncRead = 0x82
        case syncWrite = 0x83
    }

    // MARK: - Instruction packets

    private static func packet(id: UInt8, instruction: Instruction, params: [UInt8]) -> [UInt8] {
        // 0xFF 0xFF 0xFD 0x00 ID Len_L Len_H Instruction Param 1 ... Param N CRC_L CRC_H
        var bytes: [UInt8] = [0xFF, 0xFF, 0xFD, 0x00, id]
        let nbParams = UInt16(params.count + 3)
        bytes.append(UInt8(nbParams & 0xFF))
        bytes.append(UInt8(nbParams >> 8))
        bytes.append(instruction.rawValue)
        bytes.append(contentsOf: params)
        let c = crc(bytes)
        bytes.append(UInt8(c & 0xFF))
        bytes.append(UInt8(c >> 8))
        return bytes
    }

    public static func pingPacket(id: UInt8) -> [UInt8] {
        packet(id: id, instruction: .ping, params: [])
    }

    public static func rebootPacket(id: UInt8) -> [UInt8] {
        packet(id: id, instruction: .reboot, params: [])
    }

    public static func factoryResetPacket(
        id: UInt8,
        conserveIDOnly: Bool,
        conserveIDAndBaudrate: Bool
    ) -> [UInt8] {
        let param: UInt8
        switch (conserveIDOnly, conserveIDAndBaudrate) {
        case (false, false): param = 0xFF
        case (true, false): param = 0x01
        case (true, true), (false, true): param = 0x02
        }
        return packet(id: id, instruction: .factoryReset, params: [param])
    }

    public static func readPacket(id: UInt8, address: UInt8, length: UInt8) -> [UInt8] {
        var params: [UInt8] = []
        params.append(contentsOf: littleEndianU16(UInt16(address)))
        params.append(contentsOf: littleEndianU16(UInt16(length)))
        return packet(id: id, instruction: .read, params: params)
    }

    public static func writePacket(id: UInt8, address: UInt8, data: [UInt8]) -> [UInt8] {
        var params: [UInt8] = []
        params.append(contentsOf: littleEndianU16(UInt16(address)))
        params.append(contentsOf: data)
        return packet(id: id, instruction: .write, params: params)
    }

    public static func syncReadPacket(ids: [UInt8], address: UInt8, length: UInt8) -> [UInt8] {
        var params: [UInt8] = []
        params.append(contentsOf: littleEndianU16(UInt16(address)))
        params.append(contentsOf: littleEndianU16(UInt16(length)))
        params.append(contentsOf: ids)
        return packet(id: broadcastID, instruction: .syncRead, params: params)
    }

    public static func syncWritePacket(ids: [UInt8], address: UInt8, data: [[UInt8]]) -> [UInt8] {
        precondition(!data.isEmpty && ids.count == data.count, "ids/data mismatch")
        var params: [UInt8] = []
        params.append(contentsOf: littleEndianU16(UInt16(address)))
        params.append(contentsOf: littleEndianU16(UInt16(data[0].count)))
        for (id, value) in zip(ids, data) {
            params.append(id)
            params.append(contentsOf: value)
        }
        return packet(id: broadcastID, instruction: .syncWrite, params: params)
    }

    // MARK: - Status packets

    public struct StatusPacket: Equatable, Sendable {
        public let id: UInt8
        public let errors: [DynamixelStatusError]
        public let params: [UInt8]
    }

    /// Payload size from a 7-byte header (throws `.parsing` on bad sync bytes).
    public static func payloadSize(header: [UInt8]) throws -> Int {
        precondition(header.count == headerSize)
        guard header[0] == 0xFF, header[1] == 0xFF, header[2] == 0xFD, header[3] == 0x00 else {
            throw DynamixelCommunicationError.parsing
        }
        return Int(UInt16(header[5]) | (UInt16(header[6]) << 8))
    }

    /// Parse a complete status packet, validating CRC, id and framing.
    /// Mirrors rustypot `StatusPacketV2::from_bytes` exactly (including check
    /// order: length, CRC, id, 0x55 marker, payload-length consistency).
    public static func parseStatusPacket(_ data: [UInt8], senderID: UInt8) throws -> StatusPacket {
        let msgLength = data.count
        guard msgLength >= headerSize + 3 else {
            throw DynamixelCommunicationError.parsing
        }
        let readCRC = UInt16(data[msgLength - 2]) | (UInt16(data[msgLength - 1]) << 8)
        let computedCRC = crc(Array(data[..<(msgLength - 2)]))
        guard readCRC == computedCRC else {
            throw DynamixelCommunicationError.checksum
        }
        guard data[0] == 0xFF, data[1] == 0xFF, data[2] == 0xFD, data[3] == 0x00 else {
            throw DynamixelCommunicationError.parsing
        }
        let id = data[4]
        guard id == senderID else {
            throw DynamixelCommunicationError.incorrectID(expected: senderID, got: id)
        }
        let payloadLength = Int(UInt16(data[5]) | (UInt16(data[6]) << 8))
        guard data[7] == 0x55 else {
            throw DynamixelCommunicationError.parsing
        }
        let errors = DynamixelStatusError.decode(byte: data[8])
        guard payloadLength == data.count - headerSize, payloadLength >= 4 else {
            throw DynamixelCommunicationError.parsing
        }
        let params = Array(data[9..<(msgLength - 2)])
        return StatusPacket(id: id, errors: errors, params: params)
    }

    // MARK: - CRC

    /// CRC-16 over `data` (table identical to rustypot's / the Robotis e-manual).
    public static func crc(_ data: [UInt8]) -> UInt16 {
        var accum: UInt16 = 0
        for byte in data {
            let i = UInt8(truncatingIfNeeded: accum >> 8) ^ byte
            accum = (accum << 8) ^ crcTable[Int(i)]
        }
        return accum
    }

    static let crcTable: [UInt16] = [
        0x0000, 0x8005, 0x800F, 0x000A, 0x801B, 0x001E, 0x0014, 0x8011, 0x8033, 0x0036, 0x003C, 0x8039,
        0x0028, 0x802D, 0x8027, 0x0022, 0x8063, 0x0066, 0x006C, 0x8069, 0x0078, 0x807D, 0x8077, 0x0072,
        0x0050, 0x8055, 0x805F, 0x005A, 0x804B, 0x004E, 0x0044, 0x8041, 0x80C3, 0x00C6, 0x00CC, 0x80C9,
        0x00D8, 0x80DD, 0x80D7, 0x00D2, 0x00F0, 0x80F5, 0x80FF, 0x00FA, 0x80EB, 0x00EE, 0x00E4, 0x80E1,
        0x00A0, 0x80A5, 0x80AF, 0x00AA, 0x80BB, 0x00BE, 0x00B4, 0x80B1, 0x8093, 0x0096, 0x009C, 0x8099,
        0x0088, 0x808D, 0x8087, 0x0082, 0x8183, 0x0186, 0x018C, 0x8189, 0x0198, 0x819D, 0x8197, 0x0192,
        0x01B0, 0x81B5, 0x81BF, 0x01BA, 0x81AB, 0x01AE, 0x01A4, 0x81A1, 0x01E0, 0x81E5, 0x81EF, 0x01EA,
        0x81FB, 0x01FE, 0x01F4, 0x81F1, 0x81D3, 0x01D6, 0x01DC, 0x81D9, 0x01C8, 0x81CD, 0x81C7, 0x01C2,
        0x0140, 0x8145, 0x814F, 0x014A, 0x815B, 0x015E, 0x0154, 0x8151, 0x8173, 0x0176, 0x017C, 0x8179,
        0x0168, 0x816D, 0x8167, 0x0162, 0x8123, 0x0126, 0x012C, 0x8129, 0x0138, 0x813D, 0x8137, 0x0132,
        0x0110, 0x8115, 0x811F, 0x011A, 0x810B, 0x010E, 0x0104, 0x8101, 0x8303, 0x0306, 0x030C, 0x8309,
        0x0318, 0x831D, 0x8317, 0x0312, 0x0330, 0x8335, 0x833F, 0x033A, 0x832B, 0x032E, 0x0324, 0x8321,
        0x0360, 0x8365, 0x836F, 0x036A, 0x837B, 0x037E, 0x0374, 0x8371, 0x8353, 0x0356, 0x035C, 0x8359,
        0x0348, 0x834D, 0x8347, 0x0342, 0x03C0, 0x83C5, 0x83CF, 0x03CA, 0x83DB, 0x03DE, 0x03D4, 0x83D1,
        0x83F3, 0x03F6, 0x03FC, 0x83F9, 0x03E8, 0x83ED, 0x83E7, 0x03E2, 0x83A3, 0x03A6, 0x03AC, 0x83A9,
        0x03B8, 0x83BD, 0x83B7, 0x03B2, 0x0390, 0x8395, 0x839F, 0x039A, 0x838B, 0x038E, 0x0384, 0x8381,
        0x0280, 0x8285, 0x828F, 0x028A, 0x829B, 0x029E, 0x0294, 0x8291, 0x82B3, 0x02B6, 0x02BC, 0x82B9,
        0x02A8, 0x82AD, 0x82A7, 0x02A2, 0x82E3, 0x02E6, 0x02EC, 0x82E9, 0x02F8, 0x82FD, 0x82F7, 0x02F2,
        0x02D0, 0x82D5, 0x82DF, 0x02DA, 0x82CB, 0x02CE, 0x02C4, 0x82C1, 0x8243, 0x0246, 0x024C, 0x8249,
        0x0258, 0x825D, 0x8257, 0x0252, 0x0270, 0x8275, 0x827F, 0x027A, 0x826B, 0x026E, 0x0264, 0x8261,
        0x0220, 0x8225, 0x822F, 0x022A, 0x823B, 0x023E, 0x0234, 0x8231, 0x8213, 0x0216, 0x021C, 0x8219,
        0x0208, 0x820D, 0x8207, 0x0202,
    ]
}

@inline(__always)
func littleEndianU16(_ v: UInt16) -> [UInt8] {
    [UInt8(v & 0xFF), UInt8(v >> 8)]
}
