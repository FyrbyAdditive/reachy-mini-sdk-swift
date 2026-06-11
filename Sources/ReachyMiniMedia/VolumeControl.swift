import CoreAudio
import Foundation
import ReachyMiniDaemon

// Port of daemon/app/routers/volume_control_macos.py @ 03fc795 (already a
// CoreAudio implementation upstream, via ctypes). Volume is 0-100; getters
// return -1 on failure, setters return false — same contract.

public final class MacVolumeControl: VolumeControlling, @unchecked Sendable {
    /// Preferred devices, matched case-insensitively against device names
    /// (upstream SOUND_CARD_NAMES).
    public static let soundCardNames = ["reachy mini audio", "respeaker"]

    public init() {}

    // MARK: - Public API (upstream method names)

    public func getOutputVolume() -> Int {
        guard let device = findDevice(scope: kAudioDevicePropertyScopeOutput) else { return -1 }
        return getVolume(device: device, scope: kAudioDevicePropertyScopeOutput)
    }

    @discardableResult
    public func setOutputVolume(_ volume: Int) -> Bool {
        guard let device = findDevice(scope: kAudioDevicePropertyScopeOutput) else { return false }
        return setVolume(device: device, scope: kAudioDevicePropertyScopeOutput, volume: volume)
    }

    public func getInputVolume() -> Int {
        guard let device = findDevice(scope: kAudioDevicePropertyScopeInput) else { return -1 }
        return getVolume(device: device, scope: kAudioDevicePropertyScopeInput)
    }

    @discardableResult
    public func setInputVolume(_ volume: Int) -> Bool {
        guard let device = findDevice(scope: kAudioDevicePropertyScopeInput) else { return false }
        return setVolume(device: device, scope: kAudioDevicePropertyScopeInput, volume: volume)
    }

    // MARK: - Device lookup

    /// The matched Reachy/ReSpeaker device, or the system default for the scope.
    func findDevice(scope: AudioObjectPropertyScope) -> AudioDeviceID? {
        if let matched = matchedDevice(scope: scope) {
            return matched
        }
        return defaultDevice(scope: scope)
    }

    func matchedDevice(scope: AudioObjectPropertyScope) -> AudioDeviceID? {
        for device in allDevices() {
            guard let name = deviceName(device)?.lowercased() else { continue }
            guard Self.soundCardNames.contains(where: { name.contains($0) }) else { continue }
            if channelCount(device: device, scope: scope) > 0 {
                return device
            }
        }
        return nil
    }

    func allDevices() -> [AudioDeviceID] {
        var address = AudioObjectPropertyAddress(
            mSelector: kAudioHardwarePropertyDevices,
            mScope: kAudioObjectPropertyScopeGlobal,
            mElement: kAudioObjectPropertyElementMain
        )
        var size: UInt32 = 0
        guard AudioObjectGetPropertyDataSize(AudioObjectID(kAudioObjectSystemObject), &address, 0, nil, &size) == noErr else {
            return []
        }
        let count = Int(size) / MemoryLayout<AudioDeviceID>.size
        var devices = [AudioDeviceID](repeating: 0, count: count)
        guard AudioObjectGetPropertyData(AudioObjectID(kAudioObjectSystemObject), &address, 0, nil, &size, &devices) == noErr else {
            return []
        }
        return devices
    }

    func deviceName(_ device: AudioDeviceID) -> String? {
        var address = AudioObjectPropertyAddress(
            mSelector: kAudioObjectPropertyName,
            mScope: kAudioObjectPropertyScopeGlobal,
            mElement: kAudioObjectPropertyElementMain
        )
        var name: Unmanaged<CFString>?
        var size = UInt32(MemoryLayout<Unmanaged<CFString>?>.size)
        guard AudioObjectGetPropertyData(device, &address, 0, nil, &size, &name) == noErr,
              let cfName = name?.takeRetainedValue()
        else {
            return nil
        }
        return cfName as String
    }

    func channelCount(device: AudioDeviceID, scope: AudioObjectPropertyScope) -> Int {
        var address = AudioObjectPropertyAddress(
            mSelector: kAudioDevicePropertyStreamConfiguration,
            mScope: scope,
            mElement: kAudioObjectPropertyElementMain
        )
        var size: UInt32 = 0
        guard AudioObjectGetPropertyDataSize(device, &address, 0, nil, &size) == noErr, size > 0 else {
            return 0
        }
        let bufferList = UnsafeMutableRawPointer.allocate(byteCount: Int(size), alignment: MemoryLayout<AudioBufferList>.alignment)
        defer { bufferList.deallocate() }
        guard AudioObjectGetPropertyData(device, &address, 0, nil, &size, bufferList) == noErr else {
            return 0
        }
        let list = bufferList.assumingMemoryBound(to: AudioBufferList.self)
        var channels = 0
        let buffers = UnsafeMutableAudioBufferListPointer(list)
        for buffer in buffers {
            channels += Int(buffer.mNumberChannels)
        }
        return channels
    }

    func defaultDevice(scope: AudioObjectPropertyScope) -> AudioDeviceID? {
        var address = AudioObjectPropertyAddress(
            mSelector: scope == kAudioDevicePropertyScopeInput
                ? kAudioHardwarePropertyDefaultInputDevice
                : kAudioHardwarePropertyDefaultOutputDevice,
            mScope: kAudioObjectPropertyScopeGlobal,
            mElement: kAudioObjectPropertyElementMain
        )
        var device = AudioDeviceID(0)
        var size = UInt32(MemoryLayout<AudioDeviceID>.size)
        guard AudioObjectGetPropertyData(AudioObjectID(kAudioObjectSystemObject), &address, 0, nil, &size, &device) == noErr,
              device != kAudioObjectUnknown
        else {
            return nil
        }
        return device
    }

    // MARK: - Volume scalar (master element first, then channels 1 and 2)

    func getVolume(device: AudioDeviceID, scope: AudioObjectPropertyScope) -> Int {
        for element in [UInt32(kAudioObjectPropertyElementMain), 1, 2] {
            var address = AudioObjectPropertyAddress(
                mSelector: kAudioDevicePropertyVolumeScalar,
                mScope: scope,
                mElement: element
            )
            guard AudioObjectHasProperty(device, &address) else { continue }
            var value: Float32 = 0
            var size = UInt32(MemoryLayout<Float32>.size)
            if AudioObjectGetPropertyData(device, &address, 0, nil, &size, &value) == noErr {
                return Int((value * 100).rounded())
            }
        }
        return -1
    }

    func setVolume(device: AudioDeviceID, scope: AudioObjectPropertyScope, volume: Int) -> Bool {
        let clamped = Float32(min(100, max(0, volume))) / 100.0
        var anySet = false
        for element in [UInt32(kAudioObjectPropertyElementMain), 1, 2] {
            var address = AudioObjectPropertyAddress(
                mSelector: kAudioDevicePropertyVolumeScalar,
                mScope: scope,
                mElement: element
            )
            guard AudioObjectHasProperty(device, &address) else { continue }
            var settable = DarwinBoolean(false)
            guard AudioObjectIsPropertySettable(device, &address, &settable) == noErr, settable.boolValue else {
                continue
            }
            var value = clamped
            if AudioObjectSetPropertyData(device, &address, 0, nil, UInt32(MemoryLayout<Float32>.size), &value) == noErr {
                anySet = true
                if element == UInt32(kAudioObjectPropertyElementMain) {
                    break  // master worked; channels unnecessary
                }
            }
        }
        return anySet
    }
}
