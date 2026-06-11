import AVFoundation
import Foundation
import ReachyMiniAssets
import ReachyMiniDaemon

// Media server, part 1 (sound playback, volume, wobbler) — the macOS
// counterpart of GstMediaServer for the Lite robot. Camera capture and
// WebRTC arrive in the next media phase.

/// Plays WAV files (bundled asset names like "wake_up.wav", or absolute
/// paths e.g. uploaded audio) on the default or Reachy output device.
public final class SoundPlayer: @unchecked Sendable {
    private let lock = NSLock()
    private var player: AVAudioPlayer?

    public init() {}

    public func play(_ file: String) {
        let url: URL
        if file.hasPrefix("/") {
            url = URL(fileURLWithPath: file)
        } else {
            let name = file.hasSuffix(".wav") ? String(file.dropLast(4)) : file
            guard let bundled = ReachyMiniAssets.soundURL(named: name) else {
                Log(category: "sound").warning("unknown sound \(file)")
                return
            }
            url = bundled
        }
        lock.withLock {
            player?.stop()
            player = try? AVAudioPlayer(contentsOf: url)
            player?.play()
        }
    }

    public func stop() {
        lock.withLock {
            player?.stop()
            player = nil
        }
    }
}

/// Captures the default input device at the wobbler's rate and feeds it.
final class WobblerMicFeed: @unchecked Sendable {
    private let engine = AVAudioEngine()
    private let sway: SwayRollRT
    private let onOffsets: @Sendable (SpeechOffsets) -> Void
    private var running = false

    init(onOffsets: @escaping @Sendable (SpeechOffsets) -> Void) {
        self.sway = SwayRollRT(sampleRate: 16_000)
        self.onOffsets = onOffsets
    }

    func start() throws {
        let input = engine.inputNode
        let inputFormat = input.outputFormat(forBus: 0)
        guard let targetFormat = AVAudioFormat(
            commonFormat: .pcmFormatFloat32, sampleRate: 16_000, channels: 1, interleaved: false),
            let converter = AVAudioConverter(from: inputFormat, to: targetFormat)
        else {
            throw NSError(domain: "wobbler", code: 1)
        }
        input.installTap(onBus: 0, bufferSize: 1600, format: inputFormat) { [weak self] buffer, _ in
            guard let self else { return }
            let ratio = 16_000.0 / inputFormat.sampleRate
            let capacity = AVAudioFrameCount(Double(buffer.frameLength) * ratio) + 16
            guard let converted = AVAudioPCMBuffer(pcmFormat: targetFormat, frameCapacity: capacity) else {
                return
            }
            var consumed = false
            converter.convert(to: converted, error: nil) { _, status in
                if consumed {
                    status.pointee = .noDataNow
                    return nil
                }
                consumed = true
                status.pointee = .haveData
                return buffer
            }
            guard let channel = converted.floatChannelData?[0] else { return }
            let samples = Array(UnsafeBufferPointer(start: channel, count: Int(converted.frameLength)))
            for output in self.sway.feed(samples) {
                self.onOffsets((
                    x: output.xMm / 1000, y: output.yMm / 1000, z: output.zMm / 1000,
                    roll: output.rollRad, pitch: output.pitchRad, yaw: output.yawRad
                ))
            }
        }
        try engine.start()
        running = true
    }

    func stop() {
        guard running else { return }
        engine.inputNode.removeTap(onBus: 0)
        engine.stop()
        running = false
    }
}

/// MediaServing implementation for the daemon (part 1: sound + wobbling;
/// clearIncomingAudio becomes meaningful with the WebRTC phase).
public final class MacMediaServer: MediaServing, @unchecked Sendable {
    private let soundPlayer = SoundPlayer()
    private let lock = NSLock()
    private var wobbler: WobblerMicFeed?
    public let volumeControl = MacVolumeControl()

    public init() {}

    public func playSound(_ file: String) {
        soundPlayer.play(file)
    }

    public func stopSound() {
        soundPlayer.stop()
    }

    public func clearIncomingAudio() {
        // No incoming WebRTC audio path yet; no-op (matches upstream when no
        // audio is being received).
    }

    public func enableWobbling(_ offsetsCallback: @escaping @Sendable (SpeechOffsets) -> Void) {
        lock.withLock {
            wobbler?.stop()
            let feed = WobblerMicFeed(onOffsets: offsetsCallback)
            do {
                try feed.start()
                wobbler = feed
            } catch {
                Log(category: "media").warning("wobbler start failed: \(error)")
            }
        }
    }

    public func disableWobbling() {
        lock.withLock {
            wobbler?.stop()
            wobbler = nil
        }
    }
}
