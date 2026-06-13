import ArgumentParser
import DynamixelProtocol
import Foundation
import MotorController

// Motor tooling (ports of tools/scan_motors.py, parts of setup_motor.py, plus
// the e-stop required by the hardware bring-up runbook). Everything here
// works directly on the serial bus — never run while a daemon owns the port.

@main
struct ToolsCLI: ParsableCommand {
    static let configuration = CommandConfiguration(
        commandName: "reachy-mini-tools",
        abstract: "Reachy Mini motor bus tools (Swift port).",
        subcommands: [Scan.self, EStop.self, ReadState.self, VerifyEEPROM.self]
    )
}

func openBus(port: String?) throws -> (DynamixelBus, String) {
    let path: String
    if let port {
        path = port
    } else {
        let found = SerialPortDiscovery.findLitePorts()
        guard let first = found.first else {
            throw ValidationError("No CH343 serial adapter found (VID 0x1A86 PID 0x55D3). Pass --port explicitly.")
        }
        if found.count > 1 {
            print("multiple candidate ports found: \(found); using \(first)")
        }
        path = first
    }
    let transport = try PosixSerialPort(path: path, baudRate: 1_000_000, timeout: 0.010)
    return (DynamixelBus(transport: transport), path)
}

struct Scan: ParsableCommand {
    static let configuration = CommandConfiguration(
        abstract: "Read-only: ping IDs 1-30 and report what answers (torque untouched).")

    @Option(help: "Serial port (default: auto-detect CH343).")
    var port: String?

    func run() throws {
        let (bus, path) = try openBus(port: port)
        defer { bus.close() }
        print("scanning \(path) at 1 Mbps...")
        var found: [UInt8] = []
        for id in UInt8(1)...30 {
            if (try? bus.ping(id: id)) == true {
                let model = (try? bus.read(XL330.modelNumber, id: id)).map(String.init) ?? "?"
                let name = motorNameToID.first { $0.value == id }?.key ?? "(unexpected id)"
                print("  id \(id): model \(model)  \(name)")
                found.append(id)
            }
        }
        print("found \(found.count) motors: \(found)")
        if Set(found) == Set(allMotorIDs) {
            print("OK: exactly the expected Reachy Mini IDs 10-18")
        } else {
            print("WARNING: expected exactly IDs 10-18")
        }
    }
}

struct EStop: ParsableCommand {
    static let configuration = CommandConfiguration(
        commandName: "estop",
        abstract: "EMERGENCY STOP: broadcast torque-disable to IDs 10-18, retried 3x.")

    @Option(help: "Serial port (default: auto-detect CH343).")
    var port: String?

    func run() throws {
        let (bus, path) = try openBus(port: port)
        defer { bus.close() }
        var lastError: Error?
        for attempt in 1...3 {
            do {
                try XL330.syncWriteTorqueEnable(bus, ids: allMotorIDs, enables: allMotorIDs.map { _ in false })
                print("torque disabled on all motors (\(path), attempt \(attempt))")
                // Verify: read back torque_enable.
                if let states = try? XL330.syncReadTorqueEnable(bus, ids: allMotorIDs) {
                    print("verified torque_enable: \(states)")
                }
                return
            } catch {
                lastError = error
                Thread.sleep(forTimeInterval: 0.05)
            }
        }
        throw lastError ?? MotorError.communicationError
    }
}

struct ReadState: ParsableCommand {
    static let configuration = CommandConfiguration(
        commandName: "read-state",
        abstract: "Read-only: positions, voltage, temperature, torque, hardware errors for IDs 10-18.")

    @Option(help: "Serial port (default: auto-detect CH343).")
    var port: String?

    func run() throws {
        let (bus, _) = try openBus(port: port)
        defer { bus.close() }
        let idToName = Dictionary(uniqueKeysWithValues: motorNameToID.map { ($1, $0) })
        // NB: %s in String(format:) expects a C string, not a Swift String —
        // passing Swift Strings crashes in strlen. Use a plain tab-joined
        // header so it lines up with the \t-separated data rows below.
        print(["name", "id", "pos(rad)", "raw", "V", "temp", "errors"].joined(separator: "\t"))
        for id in allMotorIDs {
            do {
                let raw = try bus.read(XL330.presentPosition, id: id)
                let rad = XL330.AnglePosition.fromRaw(raw)
                let voltage = Double(try bus.read(XL330.presentInputVoltage, id: id)) / 10.0
                let temp = try bus.read(XL330.presentTemperature, id: id)
                let torque = try bus.read(XL330.torqueEnable, id: id)
                let errors = XL330HardwareError(rawValue: try bus.read(XL330.hardwareErrorStatus, id: id))
                let errorText = errors.descriptions.isEmpty ? "-" : errors.descriptions.joined(separator: ",")
                print("\(idToName[id] ?? "?")\t\(id)\t\(String(format: "%+.4f", rad))\t\(raw)\t\(voltage)V\t\(temp)C\ttorque=\(torque) \(errorText)")
            } catch {
                print("\(idToName[id] ?? "?")\t\(id)\tERROR: \(error)")
            }
        }
    }
}

struct VerifyEEPROM: ParsableCommand {
    static let configuration = CommandConfiguration(
        commandName: "verify-eeprom",
        abstract: "Read-only: compare each servo's EEPROM limits/offset/shutdown against hardware_config.yaml values. STOP bring-up if this fails.")

    @Option(help: "Serial port (default: auto-detect CH343).")
    var port: String?

    /// hardware_config.yaml @ reachy_mini 03fc795 (id: offset, lower, upper).
    static let expected: [(name: String, id: UInt8, offset: Int32, lower: Int32, upper: Int32)] = [
        ("body_rotation", 10, 0, 0, 4095),
        ("stewart_1", 11, 1024, 1502, 2958),
        ("stewart_2", 12, -1024, 1138, 2844),
        ("stewart_3", 13, 1024, 1502, 2958),
        ("stewart_4", 14, -1024, 1138, 2594),
        ("stewart_5", 15, 1024, 1252, 2958),
        ("stewart_6", 16, -1024, 1138, 2594),
        ("right_antenna", 17, 0, 0, 4095),
        ("left_antenna", 18, 0, 0, 4095),
    ]

    func run() throws {
        let (bus, _) = try openBus(port: port)
        defer { bus.close() }
        var failures = 0
        for motor in Self.expected {
            do {
                let offset = try bus.read(XL330.homingOffset, id: motor.id)
                // NOTE control-table order: max @ 48, min @ 52.
                let upperRaw = try bus.read(XL330.maxPositionLimit, id: motor.id)
                let lowerRaw = try bus.read(XL330.minPositionLimit, id: motor.id)
                let shutdown = try bus.read(XL330.shutdown, id: motor.id)
                let returnDelay = try bus.read(XL330.returnDelayTime, id: motor.id)

                var problems: [String] = []
                if offset != motor.offset { problems.append("offset \(offset) != \(motor.offset)") }
                if lowerRaw != motor.lower { problems.append("min \(lowerRaw) != \(motor.lower)") }
                if upperRaw != motor.upper { problems.append("max \(upperRaw) != \(motor.upper)") }
                if shutdown != 52 { problems.append("shutdown \(shutdown) != 52") }
                if returnDelay != 0 { problems.append("return_delay \(returnDelay) != 0") }

                if problems.isEmpty {
                    print("\(motor.name) (id \(motor.id)): OK")
                } else {
                    failures += 1
                    print("\(motor.name) (id \(motor.id)): MISMATCH — \(problems.joined(separator: ", "))")
                }
            } catch {
                failures += 1
                print("\(motor.name) (id \(motor.id)): READ FAILED — \(error)")
            }
        }
        if failures > 0 {
            print("\nEEPROM VERIFICATION FAILED (\(failures) motors).")
            print("The servo-side safety net is NOT in place — do not proceed with bring-up.")
            throw ExitCode(2)
        }
        print("\nEEPROM verification passed: servo-side limits match hardware_config.yaml.")
    }
}
