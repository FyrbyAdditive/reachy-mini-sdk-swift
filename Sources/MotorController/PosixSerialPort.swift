import Darwin
import DynamixelProtocol
import Foundation
import IOKit
import IOKit.serial
import IOKit.usb

// POSIX serial transport for macOS. The Reachy Mini Lite's bus runs at
// 1 Mbps, which macOS termios cannot express via cfsetspeed — the
// IOSSIOSPEED ioctl sets the arbitrary rate after the port is configured.

/// IOSSIOSPEED from <IOKit/serial/ioss.h>: _IOW('T', 2, speed_t).
private let IOSSIOSPEED: UInt = 0x80045402
/// FIONREAD from <sys/filio.h>: _IOR('f', 127, int).
private let FIONREAD: UInt = 0x4004667F

public final class PosixSerialPort: SerialTransport, @unchecked Sendable {
    public enum SerialError: Error {
        case openFailed(String, Int32)
        case configureFailed(String)
    }

    private var fd: Int32
    private let timeout: TimeInterval
    private let lock = NSLock()

    public init(path: String, baudRate: Int, timeout: TimeInterval) throws {
        self.timeout = timeout
        fd = open(path, O_RDWR | O_NOCTTY | O_NONBLOCK)
        guard fd >= 0 else {
            throw SerialError.openFailed(path, errno)
        }
        // Exclusive access; clear non-blocking now that we're open (reads use
        // poll(2) for the timeout instead).
        _ = ioctl(fd, TIOCEXCL)
        let flags = fcntl(fd, F_GETFL)
        _ = fcntl(fd, F_SETFL, flags & ~O_NONBLOCK)

        var tty = termios()
        guard tcgetattr(fd, &tty) == 0 else {
            Darwin.close(fd)
            throw SerialError.configureFailed("tcgetattr")
        }
        cfmakeraw(&tty)
        tty.c_cflag |= UInt(CLOCAL | CREAD)
        tty.c_cflag &= ~UInt(CSTOPB | PARENB | CRTSCTS)
        tty.c_cflag = (tty.c_cflag & ~UInt(CSIZE)) | UInt(CS8)
        // VMIN=0/VTIME=0: poll(2) provides the timeout.
        tty.c_cc.16 = 0  // VMIN
        tty.c_cc.17 = 0  // VTIME
        guard tcsetattr(fd, TCSANOW, &tty) == 0 else {
            Darwin.close(fd)
            throw SerialError.configureFailed("tcsetattr")
        }

        // Arbitrary baud (1 Mbps) via IOSSIOSPEED.
        var speed = speed_t(baudRate)
        guard ioctl(fd, IOSSIOSPEED, &speed) != -1 else {
            Darwin.close(fd)
            throw SerialError.configureFailed("IOSSIOSPEED \(baudRate)")
        }
        tcflush(fd, TCIOFLUSH)
    }

    deinit {
        close()
    }

    public func close() {
        lock.withLock {
            if fd >= 0 {
                Darwin.close(fd)
                fd = -1
            }
        }
    }

    public func write(_ bytes: [UInt8]) throws {
        try lock.withLock {
            var remaining = bytes[...]
            while !remaining.isEmpty {
                let n = remaining.withUnsafeBytes { buffer in
                    Darwin.write(fd, buffer.baseAddress, buffer.count)
                }
                if n < 0 {
                    if errno == EINTR {
                        throw DynamixelCommunicationError.interrupted
                    }
                    throw DynamixelCommunicationError.timeout
                }
                remaining = remaining.dropFirst(n)
            }
        }
    }

    public func readExact(_ count: Int) throws -> [UInt8] {
        try lock.withLock {
            var out = [UInt8]()
            out.reserveCapacity(count)
            let deadline = Date().addingTimeInterval(timeout)
            var buffer = [UInt8](repeating: 0, count: count)
            while out.count < count {
                let remainingTime = deadline.timeIntervalSinceNow
                guard remainingTime > 0 else {
                    throw DynamixelCommunicationError.timeout
                }
                var pollFd = pollfd(fd: fd, events: Int16(POLLIN), revents: 0)
                let pollResult = poll(&pollFd, 1, Int32(remainingTime * 1000) + 1)
                if pollResult < 0 {
                    if errno == EINTR {
                        throw DynamixelCommunicationError.interrupted
                    }
                    throw DynamixelCommunicationError.timeout
                }
                if pollResult == 0 {
                    throw DynamixelCommunicationError.timeout
                }
                let n = buffer.withUnsafeMutableBytes { ptr in
                    Darwin.read(fd, ptr.baseAddress, count - out.count)
                }
                if n <= 0 {
                    if n < 0 && errno == EINTR {
                        throw DynamixelCommunicationError.interrupted
                    }
                    throw DynamixelCommunicationError.timeout
                }
                out.append(contentsOf: buffer[0..<n])
            }
            return out
        }
    }

    public func bytesToRead() throws -> Int {
        try lock.withLock {
            var available: Int32 = 0
            guard ioctl(fd, FIONREAD, &available) != -1 else {
                throw DynamixelCommunicationError.timeout
            }
            return Int(available)
        }
    }
}

/// Serial-port discovery for the Reachy Mini Lite: the head plugs in via a
/// WCH CH343 USB-UART adapter (VID 0x1A86, PID 0x55D3). Port of
/// daemon/utils.py find_serial_port.
public enum SerialPortDiscovery {
    public static let liteVID = 0x1A86
    public static let litePID = 0x55D3

    /// Find callout devices (/dev/cu.*) whose USB parent matches VID/PID.
    public static func findLitePorts(vid: Int = liteVID, pid: Int = litePID) -> [String] {
        var ports: [String] = []

        var iterator: io_iterator_t = 0
        let matching = IOServiceMatching(kIOSerialBSDServiceValue)
        guard IOServiceGetMatchingServices(kIOMainPortDefault, matching, &iterator) == KERN_SUCCESS else {
            return []
        }
        defer { IOObjectRelease(iterator) }

        var service = IOIteratorNext(iterator)
        while service != 0 {
            defer {
                IOObjectRelease(service)
                service = IOIteratorNext(iterator)
            }
            guard let calloutRef = IORegistryEntryCreateCFProperty(
                service, kIOCalloutDeviceKey as CFString, kCFAllocatorDefault, 0),
                let callout = calloutRef.takeRetainedValue() as? String
            else {
                continue
            }
            // Walk up the registry to find the USB device properties.
            var current = service
            IOObjectRetain(current)
            var matched = false
            while current != 0 {
                var parent: io_registry_entry_t = 0
                let deviceVID = registryInt(current, "idVendor")
                let devicePID = registryInt(current, "idProduct")
                if deviceVID == vid && devicePID == pid {
                    matched = true
                    IOObjectRelease(current)
                    break
                }
                guard IORegistryEntryGetParentEntry(current, kIOServicePlane, &parent) == KERN_SUCCESS else {
                    IOObjectRelease(current)
                    break
                }
                IOObjectRelease(current)
                current = parent
            }
            if matched {
                ports.append(callout)
            }
        }
        return ports
    }

    private static func registryInt(_ entry: io_registry_entry_t, _ key: String) -> Int? {
        guard let ref = IORegistryEntryCreateCFProperty(entry, key as CFString, kCFAllocatorDefault, 0) else {
            return nil
        }
        return (ref.takeRetainedValue() as? NSNumber)?.intValue
    }
}
