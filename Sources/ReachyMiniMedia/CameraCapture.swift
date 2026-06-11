@preconcurrency import AVFoundation
import CoreMedia
import Foundation
import ReachyMiniDaemon

// Camera capture for the Lite robot's UVC head camera on macOS
// (the AVFoundation counterpart of the GStreamer capture branch in
// media/media_server.py). Frames fan out to SDK consumers as CVPixelBuffers;
// a BGRA accessor covers the Python get_frame() parity case.

public final class CameraCapture: NSObject, @unchecked Sendable {
    public enum CameraError: Error {
        case noCamera
        case cannotAddInput
        case cannotAddOutput
    }

    private let session = AVCaptureSession()
    private let output = AVCaptureVideoDataOutput()
    private let queue = DispatchQueue(label: "reachy.camera.capture")
    private let lock = NSLock()
    private var latest: CVPixelBuffer?
    private var consumers: [UUID: (CVPixelBuffer) -> Void] = [:]
    public private(set) var specs: CameraSpecs

    /// Find the Reachy Lite camera (VID 0x38FB PID 0x1002) among external
    /// cameras; fall back to any camera with generic specs (upstream warns
    /// and uses GenericWebcamSpecs the same way).
    public static func discoverDevice() -> (device: AVCaptureDevice, specs: CameraSpecs)? {
        let discovery = AVCaptureDevice.DiscoverySession(
            deviceTypes: [.external, .builtInWideAngleCamera],
            mediaType: .video,
            position: .unspecified
        )
        // AVFoundation encodes the USB location+VID+PID into uniqueID for
        // external devices; match the VID/PID hex anywhere in the ID.
        let vidPid = String(format: "%04x%04x", CameraSpecs.lite.vid, CameraSpecs.lite.pid)
        for device in discovery.devices {
            let id = device.uniqueID.lowercased().replacingOccurrences(of: "0x", with: "")
            if id.contains(vidPid)
                || device.localizedName.lowercased().contains("reachy")
            {
                return (device, .lite)
            }
        }
        guard let fallback = discovery.devices.first else {
            return nil
        }
        return (fallback, .generic)
    }

    public init(device: AVCaptureDevice, specs: CameraSpecs) throws {
        self.specs = specs
        super.init()

        session.beginConfiguration()
        let input = try AVCaptureDeviceInput(device: device)
        guard session.canAddInput(input) else {
            throw CameraError.cannotAddInput
        }
        session.addInput(input)

        // Pin the spec's default resolution/fps when the device offers it.
        let target = specs.defaultResolution
        if let format = device.formats.first(where: { format in
            let dims = CMVideoFormatDescriptionGetDimensions(format.formatDescription)
            return dims.width == target.width && dims.height == target.height
                && format.videoSupportedFrameRateRanges.contains { $0.maxFrameRate >= Double(target.fps) }
        }) {
            try device.lockForConfiguration()
            device.activeFormat = format
            device.activeVideoMinFrameDuration = CMTime(value: 1, timescale: CMTimeScale(target.fps))
            device.unlockForConfiguration()
        }

        output.videoSettings = [
            kCVPixelBufferPixelFormatTypeKey as String: kCVPixelFormatType_32BGRA
        ]
        output.alwaysDiscardsLateVideoFrames = true
        guard session.canAddOutput(output) else {
            throw CameraError.cannotAddOutput
        }
        session.addOutput(output)
        output.setSampleBufferDelegate(self, queue: queue)
        session.commitConfiguration()
    }

    /// Discover and open the best available camera.
    public static func autoDiscovered() throws -> CameraCapture {
        guard let (device, specs) = discoverDevice() else {
            throw CameraError.noCamera
        }
        return try CameraCapture(device: device, specs: specs)
    }

    public func start() {
        queue.async { [session] in
            session.startRunning()
        }
    }

    public func stop() {
        queue.async { [session] in
            session.stopRunning()
        }
    }

    /// Most recent frame (BGRA CVPixelBuffer), or nil before the first frame.
    public func latestFrame() -> CVPixelBuffer? {
        lock.withLock { latest }
    }

    /// Register a per-frame consumer (SDK stream, future WebRTC track, ...).
    @discardableResult
    public func addConsumer(_ consumer: @escaping (CVPixelBuffer) -> Void) -> UUID {
        let id = UUID()
        lock.withLock { consumers[id] = consumer }
        return id
    }

    public func removeConsumer(_ id: UUID) {
        lock.withLock { _ = consumers.removeValue(forKey: id) }
    }
}

extension CameraCapture: AVCaptureVideoDataOutputSampleBufferDelegate {
    public func captureOutput(
        _ output: AVCaptureOutput,
        didOutput sampleBuffer: CMSampleBuffer,
        from connection: AVCaptureConnection
    ) {
        guard let pixelBuffer = CMSampleBufferGetImageBuffer(sampleBuffer) else { return }
        let fanout: [(CVPixelBuffer) -> Void] = lock.withLock {
            latest = pixelBuffer
            return Array(consumers.values)
        }
        for consumer in fanout {
            consumer(pixelBuffer)
        }
    }
}
