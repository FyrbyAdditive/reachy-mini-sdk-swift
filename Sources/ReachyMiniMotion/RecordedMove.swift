import Foundation
import RMMath
import ReachyMiniProtocol

// Port of motion/recorded_move.py @ 03fc795 (the Move parsing/evaluation;
// HuggingFace dataset download is handled separately — moves load from local
// JSON files or uploaded payloads).

public enum RecordedMoveError: Error, Equatable {
    case malformedMove(String)
    case evaluatedBeyondDuration
}

/// One trajectory frame of a recorded move.
struct RecordedFrame {
    let head: Matrix4
    let antennas: [Double]
    let bodyYaw: Double
}

public struct RecordedMove: MoveProtocol {
    public let description: String
    public let timestamps: [Double]
    let trajectory: [RecordedFrame]
    /// Mean frame interval: (t_last - t_first) / count (upstream formula).
    public let dt: Double
    public private(set) var soundPath: URL?

    /// Copy with a different sound path (upstream mutates the private
    /// `_sound_path` attribute when attaching uploaded audio).
    public func replacingSoundPath(_ url: URL?) -> RecordedMove {
        var copy = self
        copy.soundPath = url
        return copy
    }

    public var duration: Double {
        Double(trajectory.count) * dt
    }

    /// Parse from the recorded-move JSON shape:
    /// {"description": ..., "time": [...], "set_target_data": [{"head": 4x4, "antennas": [r,l], "body_yaw": f}, ...]}
    public init(json: JSONValue, soundPath: URL? = nil) throws {
        guard let obj = json.objectValue else {
            throw RecordedMoveError.malformedMove("move is not an object")
        }
        self.description = obj["description"]?.stringValue ?? ""
        guard let timeArray = obj["time"]?.arrayValue, !timeArray.isEmpty else {
            throw RecordedMoveError.malformedMove("missing time array")
        }
        let timestamps = try timeArray.map { v -> Double in
            guard let d = v.doubleValue else {
                throw RecordedMoveError.malformedMove("non-numeric timestamp")
            }
            return d
        }
        guard let frames = obj["set_target_data"]?.arrayValue, !frames.isEmpty else {
            throw RecordedMoveError.malformedMove("missing set_target_data")
        }
        self.timestamps = timestamps
        self.trajectory = try frames.map { frame in
            guard let f = frame.objectValue else {
                throw RecordedMoveError.malformedMove("frame is not an object")
            }
            guard let headRows = f["head"]?.arrayValue, headRows.count == 4 else {
                throw RecordedMoveError.malformedMove("frame missing 4x4 head")
            }
            let rows: [[Double]] = try headRows.map { row in
                guard let cols = row.arrayValue, cols.count == 4 else {
                    throw RecordedMoveError.malformedMove("bad head row")
                }
                return try cols.map { v in
                    guard let d = v.doubleValue else {
                        throw RecordedMoveError.malformedMove("non-numeric head entry")
                    }
                    return d
                }
            }
            guard let antennasJSON = f["antennas"]?.arrayValue else {
                throw RecordedMoveError.malformedMove("frame missing antennas")
            }
            let antennas = try antennasJSON.map { v -> Double in
                guard let d = v.doubleValue else {
                    throw RecordedMoveError.malformedMove("non-numeric antenna")
                }
                return d
            }
            let bodyYaw = f["body_yaw"]?.doubleValue ?? 0.0
            return RecordedFrame(head: Matrix4(rowMajor: rows), antennas: antennas, bodyYaw: bodyYaw)
        }
        self.dt = (timestamps[timestamps.count - 1] - timestamps[0]) / Double(timestamps.count)
        self.soundPath = soundPath
    }

    public init(jsonData: Data, soundPath: URL? = nil) throws {
        let value = try JSONDecoder().decode(JSONValue.self, from: jsonData)
        try self.init(json: value, soundPath: soundPath)
    }

    public func evaluate(t: Double) throws -> (head: Matrix4?, antennas: [Double]?, bodyYaw: Double?) {
        guard t < timestamps[timestamps.count - 1] else {
            throw RecordedMoveError.evaluatedBeyondDuration
        }

        // bisect.bisect_right: insertion index keeping the array sorted,
        // i.e. the first index whose timestamp is strictly greater than t.
        let index = bisectRight(timestamps, t)
        let idxPrev = index > 0 ? index - 1 : 0
        let idxNext = index < timestamps.count ? index : idxPrev

        let tPrev = timestamps[idxPrev]
        let tNext = timestamps[idxNext]
        let alpha = tNext == tPrev ? 0.0 : (t - tPrev) / (tNext - tPrev)

        let prev = trajectory[idxPrev]
        let next = trajectory[idxNext]

        let antennas = zip(prev.antennas, next.antennas).map { a, b in
            a + alpha * (b - a)
        }
        let bodyYaw = prev.bodyYaw + alpha * (next.bodyYaw - prev.bodyYaw)
        let head = Interpolation.linearPoseInterpolation(start: prev.head, target: next.head, t: alpha)
        return (head, antennas, bodyYaw)
    }
}

/// Python `bisect.bisect_right`.
func bisectRight(_ sorted: [Double], _ value: Double) -> Int {
    var lo = 0
    var hi = sorted.count
    while lo < hi {
        let mid = (lo + hi) / 2
        if value < sorted[mid] {
            hi = mid
        } else {
            lo = mid + 1
        }
    }
    return lo
}

/// A library of recorded moves loaded from a local directory (the layout of a
/// HuggingFace dataset snapshot: *.json moves with optional sibling *.wav,
/// also searched in a data/ subdirectory).
public struct RecordedMoves {
    public private(set) var moves: [String: JSONValue] = [:]
    public private(set) var sounds: [String: URL] = [:]

    public init(directory: URL) throws {
        let fm = FileManager.default
        var jsonFiles: [URL] = []
        for dir in [directory, directory.appending(path: "data")] {
            guard let entries = try? fm.contentsOfDirectory(at: dir, includingPropertiesForKeys: nil) else {
                continue
            }
            jsonFiles.append(contentsOf: entries.filter { $0.pathExtension == "json" })
        }
        for file in jsonFiles {
            let name = file.deletingPathExtension().lastPathComponent
            let data = try Data(contentsOf: file)
            moves[name] = try JSONDecoder().decode(JSONValue.self, from: data)
            let wav = file.deletingPathExtension().appendingPathExtension("wav")
            if fm.fileExists(atPath: wav.path) {
                sounds[name] = wav
            }
        }
    }

    public func get(_ moveName: String) throws -> RecordedMove {
        guard let move = moves[moveName] else {
            throw RecordedMoveError.malformedMove("Move \(moveName) not found in recorded moves library")
        }
        return try RecordedMove(json: move, soundPath: sounds[moveName])
    }

    public var moveNames: [String] {
        Array(moves.keys)
    }
}
