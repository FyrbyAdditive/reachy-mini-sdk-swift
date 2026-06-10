import Foundation
import ReachyMiniMotion
import ReachyMiniProtocol

// Port of the inline-move upload + daemon-side playback handlers
// (abstract.py:1413-2018). All upload handlers are fire-and-forget;
// failures drop the slot silently and surface at play time.

extension Backend {
    func evictStaleUploads() {
        let now = Date()
        let stale = uploadTimestamps.filter { now.timeIntervalSince($0.value) > uploadTTL }.map(\.key)
        for uid in stale {
            uploadChunks[uid] = nil
            uploadMeta[uid] = nil
            uploadTimestamps[uid] = nil
            logger.warning("upload_move: evicted stale slot \(uid) (TTL exceeded)")
        }
    }

    func handleUploadStart(_ cmd: UploadMoveStartCmd) {
        uploadsLock.withLock {
            evictStaleUploads()
            if uploadChunks.count >= uploadMaxActiveSlots {
                logger.warning("upload_move_start: refusing \(cmd.uploadID), too many active slots")
                return
            }
            // Restart-friendly: same id resets the slot.
            uploadChunks[cmd.uploadID] = []
            uploadMeta[cmd.uploadID] = (cmd.totalChunks, cmd.description, cmd.encoding)
            uploadTimestamps[cmd.uploadID] = Date()
        }
    }

    func handleUploadChunk(_ cmd: UploadMoveChunkCmd) {
        uploadsLock.withLock {
            guard var slot = uploadChunks[cmd.uploadID], let meta = uploadMeta[cmd.uploadID] else {
                logger.warning("upload_move_chunk: no slot \(cmd.uploadID), dropping chunk \(cmd.chunkIndex)")
                return
            }
            let expectedIndex = slot.count
            if cmd.chunkIndex != expectedIndex || cmd.chunkIndex >= meta.totalChunks {
                logger.warning("upload_move_chunk: bad index on \(cmd.uploadID) (expected \(expectedIndex), got \(cmd.chunkIndex)); dropping slot")
                uploadChunks[cmd.uploadID] = nil
                uploadMeta[cmd.uploadID] = nil
                uploadTimestamps[cmd.uploadID] = nil
                return
            }
            slot.append(cmd.chunk)
            uploadChunks[cmd.uploadID] = slot
            uploadTimestamps[cmd.uploadID] = Date()
        }
    }

    func handleUploadFinish(_ cmd: UploadMoveFinishCmd) {
        let assembled: (payload: String, encoding: MoveUploadEncoding)? = uploadsLock.withLock {
            guard let slot = uploadChunks.removeValue(forKey: cmd.uploadID),
                  let meta = uploadMeta.removeValue(forKey: cmd.uploadID)
            else {
                logger.warning("upload_move_finish: no such slot \(cmd.uploadID)")
                return nil
            }
            uploadTimestamps[cmd.uploadID] = nil
            guard slot.count == meta.totalChunks else {
                logger.warning("upload_move_finish: chunk count mismatch on \(cmd.uploadID) (declared \(meta.totalChunks), received \(slot.count))")
                return nil
            }
            return (slot.joined(), meta.encoding)
        }
        guard let (payload, encoding) = assembled else { return }

        let maxDecodedBytes = 64 * 1024 * 1024
        do {
            let payloadData: Data
            switch encoding {
            case .gzipBase64:
                guard let raw = Data(base64Encoded: payload, options: .ignoreUnknownCharacters) else {
                    logger.warning("upload_move_finish: bad base64 for slot \(cmd.uploadID)")
                    return
                }
                let decoded = try Gzip.decompress(raw, maxDecodedBytes: maxDecodedBytes)
                guard decoded.count <= maxDecodedBytes else {
                    logger.warning("upload_move_finish: decoded payload exceeds \(maxDecodedBytes) bytes on \(cmd.uploadID); dropping")
                    return
                }
                payloadData = decoded
            case .json:
                guard payload.utf8.count <= maxDecodedBytes else {
                    logger.warning("upload_move_finish: payload exceeds \(maxDecodedBytes) bytes on \(cmd.uploadID); dropping")
                    return
                }
                payloadData = Data(payload.utf8)
            }
            let parsed = try RecordedMove(jsonData: payloadData, soundPath: nil)
            uploadsLock.withLock {
                uploadedMoves[cmd.uploadID] = parsed
            }
        } catch {
            logger.warning("upload_move_finish: parse failed for slot \(cmd.uploadID): \(error)")
        }
    }

    // MARK: - Audio slots

    func evictStaleAudios() {
        let now = Date()
        let stale = audioTimestamps.filter { now.timeIntervalSince($0.value) > uploadTTL }.map(\.key)
        for uid in stale {
            audioChunks[uid] = nil
            audioMeta[uid] = nil
            audioTimestamps[uid] = nil
            logger.warning("upload_audio: evicted stale slot \(uid) (TTL exceeded)")
        }
        // Orphaned finished audios past TTL.
        let fm = FileManager.default
        for (uid, path) in uploadedAudios {
            let age = (try? fm.attributesOfItem(atPath: path)[.modificationDate] as? Date)
                .flatMap { $0.map { now.timeIntervalSince($0) } } ?? .infinity
            if age > uploadTTL {
                uploadedAudios[uid] = nil
                try? fm.removeItem(atPath: path)
                logger.warning("upload_audio: evicted orphaned audio \(uid) (TTL exceeded)")
            }
        }
    }

    func handleAudioStart(_ cmd: UploadAudioStartCmd) {
        uploadsLock.withLock {
            evictStaleAudios()
            if audioChunks.count >= uploadMaxActiveSlots {
                logger.warning("upload_audio_start: refusing \(cmd.uploadID), too many active slots")
                return
            }
            audioChunks[cmd.uploadID] = []
            audioMeta[cmd.uploadID] = (cmd.totalChunks, cmd.encoding, cmd.description)
            audioTimestamps[cmd.uploadID] = Date()
        }
    }

    func handleAudioChunk(_ cmd: UploadAudioChunkCmd) {
        uploadsLock.withLock {
            guard var slot = audioChunks[cmd.uploadID], let meta = audioMeta[cmd.uploadID] else {
                logger.warning("upload_audio_chunk: no slot \(cmd.uploadID), dropping chunk \(cmd.chunkIndex)")
                return
            }
            let expectedIndex = slot.count
            if cmd.chunkIndex != expectedIndex || cmd.chunkIndex >= meta.totalChunks {
                logger.warning("upload_audio_chunk: bad index on \(cmd.uploadID); dropping slot")
                audioChunks[cmd.uploadID] = nil
                audioMeta[cmd.uploadID] = nil
                audioTimestamps[cmd.uploadID] = nil
                return
            }
            slot.append(cmd.chunk)
            audioChunks[cmd.uploadID] = slot
            audioTimestamps[cmd.uploadID] = Date()
        }
    }

    func handleAudioFinish(_ cmd: UploadAudioFinishCmd) {
        let payload: String? = uploadsLock.withLock {
            guard let slot = audioChunks.removeValue(forKey: cmd.uploadID),
                  let meta = audioMeta.removeValue(forKey: cmd.uploadID)
            else {
                logger.warning("upload_audio_finish: no such slot \(cmd.uploadID)")
                return nil
            }
            audioTimestamps[cmd.uploadID] = nil
            guard slot.count == meta.totalChunks else {
                logger.warning("upload_audio_finish: chunk count mismatch on \(cmd.uploadID) (declared \(meta.totalChunks), received \(slot.count))")
                return nil
            }
            return slot.joined()
        }
        guard let payload else { return }

        guard let raw = Data(base64Encoded: payload, options: .ignoreUnknownCharacters) else {
            logger.warning("upload_audio_finish: bad base64 for slot \(cmd.uploadID)")
            return
        }
        do {
            try FileManager.default.createDirectory(
                atPath: audioTempDir, withIntermediateDirectories: true)
            let path = (audioTempDir as NSString).appendingPathComponent("\(cmd.uploadID).wav")
            try raw.write(to: URL(fileURLWithPath: path))
            uploadsLock.withLock {
                if let old = uploadedAudios[cmd.uploadID], old != path {
                    try? FileManager.default.removeItem(atPath: old)
                }
                uploadedAudios[cmd.uploadID] = path
            }
            logger.info("upload_audio_finish: stored \(raw.count) bytes at \(path)")
        } catch {
            logger.warning("upload_audio_finish: write failed for slot \(cmd.uploadID): \(error)")
        }
    }

    // MARK: - Playback

    func handlePlayUploadedAudio(_ cmd: PlayUploadedAudioCmd) {
        let audioPath = uploadsLock.withLock { uploadedAudios[cmd.uploadID] }
        guard let audioPath else {
            broadcastJSON([
                "type": .from("play_uploaded_audio"),
                "upload_id": .from(cmd.uploadID),
                "error": .from("no such uploaded audio"),
            ])
            return
        }
        // Broadcast BEFORE play_sound (latency symmetry with play_uploaded_move).
        broadcastJSON([
            "type": .from("play_uploaded_audio"),
            "upload_id": .from(cmd.uploadID),
            "started": .from(true),
        ])
        uploadsLock.withLock {
            activeAudioUploadID = cmd.uploadID
        }
        playSound(audioPath)
    }

    func handleCancelAudio(_ cmd: CancelAudioCmd) {
        let shouldStop: Bool = uploadsLock.withLock {
            guard activeAudioUploadID == cmd.uploadID else { return false }
            activeAudioUploadID = nil
            return true
        }
        if shouldStop {
            stopSound()
        }
    }

    func handleCancelMove(_ cmd: CancelMoveCmd) {
        moveStateLock.lock()
        defer { moveStateLock.unlock() }
        guard let token = activeMoveToken, token.uploadID == cmd.uploadID else {
            return
        }
        token.cancel()
    }

    func asyncPlayUploadedMove(_ cmd: PlayUploadedMoveCmd) async {
        let uploadID = cmd.uploadID
        let (moveOpt, audioPath): (RecordedMove?, String?) = uploadsLock.withLock {
            (uploadedMoves.removeValue(forKey: uploadID), uploadedAudios.removeValue(forKey: uploadID))
        }
        guard var move = moveOpt else {
            if let audioPath {
                try? FileManager.default.removeItem(atPath: audioPath)
            }
            broadcastJSON([
                "type": .from("play_uploaded_move"),
                "upload_id": .from(uploadID),
                "error": .from("no such uploaded move (upload first)"),
            ])
            return
        }

        if let audioPath {
            // Attach the uploaded audio so playMove picks it up via soundPath.
            move = move.replacingSoundPath(URL(fileURLWithPath: audioPath))
        }

        broadcastJSON([
            "type": .from("play_uploaded_move"),
            "upload_id": .from(uploadID),
            "started": .from(true),
            "duration_s": .from(move.duration),
            "has_audio": .from(audioPath != nil),
        ])

        var result: [String: JSONValue] = [
            "type": .from("play_uploaded_move"),
            "upload_id": .from(uploadID),
            "has_audio": .from(audioPath != nil),
        ]
        let token = PlaybackCancelToken(uploadID: uploadID)
        moveStateLock.withLock {
            activeMoveToken = token
        }
        await playMove(
            move,
            playFrequency: cmd.playFrequency,
            initialGotoDuration: cmd.initialGotoDuration,
            audioLeadS: cmd.audioLeadMs / 1000.0,
            cancelToken: token
        )
        if token.cancelled {
            result["cancelled"] = .from(true)
        } else {
            result["finished"] = .from(true)
        }
        moveStateLock.withLock {
            if activeMoveToken === token {
                activeMoveToken = nil
            }
        }
        if let audioPath {
            stopSound()
            try? FileManager.default.removeItem(atPath: audioPath)
        }
        broadcastJSON(result)
    }

}
