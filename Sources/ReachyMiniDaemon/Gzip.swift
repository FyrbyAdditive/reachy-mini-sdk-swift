import Compression
import Foundation

/// Minimal gzip decompression (RFC 1952 framing + raw DEFLATE via the
/// Compression framework). Used by the `gzip+base64` move-upload encoding.
enum Gzip {
    enum GzipError: Error {
        case notGzip
        case truncated
        case decodeFailed
    }

    /// Decompress gzip data, reading at most `maxDecodedBytes` of output
    /// (mirrors upstream's bomb guard: callers treat output exceeding the
    /// limit as an error).
    static func decompress(_ data: Data, maxDecodedBytes: Int) throws -> Data {
        guard data.count >= 18, data[data.startIndex] == 0x1F, data[data.startIndex + 1] == 0x8B else {
            throw GzipError.notGzip
        }
        guard data[data.startIndex + 2] == 8 else {
            throw GzipError.notGzip  // only DEFLATE method exists in practice
        }
        let flags = data[data.startIndex + 3]
        var offset = data.startIndex + 10
        // FEXTRA
        if flags & 0x04 != 0 {
            guard data.count >= offset - data.startIndex + 2 else { throw GzipError.truncated }
            let xlen = Int(data[offset]) | (Int(data[offset + 1]) << 8)
            offset += 2 + xlen
        }
        // FNAME, FCOMMENT: zero-terminated strings
        for flag: UInt8 in [0x08, 0x10] where flags & flag != 0 {
            while offset < data.endIndex, data[offset] != 0 {
                offset += 1
            }
            offset += 1
        }
        // FHCRC
        if flags & 0x02 != 0 {
            offset += 2
        }
        guard offset < data.endIndex - 8 else {
            throw GzipError.truncated
        }
        let deflate = data[offset..<(data.endIndex - 8)]

        let capacity = maxDecodedBytes + 1
        var output = Data(count: capacity)
        let written = output.withUnsafeMutableBytes { (outPtr: UnsafeMutableRawBufferPointer) -> Int in
            deflate.withUnsafeBytes { (inPtr: UnsafeRawBufferPointer) -> Int in
                compression_decode_buffer(
                    outPtr.bindMemory(to: UInt8.self).baseAddress!,
                    capacity,
                    inPtr.bindMemory(to: UInt8.self).baseAddress!,
                    deflate.count,
                    nil,
                    COMPRESSION_ZLIB
                )
            }
        }
        guard written > 0 else {
            throw GzipError.decodeFailed
        }
        return output.prefix(written)
    }
}
