import Foundation
import RMMath
import ReachyMiniProtocol

// Port of Backend.process_command @ abstract.py:1083 — transport-agnostic
// command dispatch. Response dict shapes match upstream exactly.

extension JSONValue {
    static func from(_ s: String) -> JSONValue { .string(s) }
    static func from(_ b: Bool) -> JSONValue { .bool(b) }
    static func from(_ d: Double) -> JSONValue { .number(d) }
    static func from(_ i: Int) -> JSONValue { .number(Double(i)) }
}

extension Backend {
    /// Process a validated command from any transport.
    /// `peerID` scopes per-peer state (log subscriptions) on multiplexed
    /// transports; WS leaves it nil.
    public func processCommand(
        _ cmd: ClientMessage,
        sendResponse: @escaping SendResponse,
        peerID: String? = nil
    ) {
        let blockTargets = isMoveRunning

        func maybeIgnore(_ field: String) -> Bool {
            guard blockTargets else { return false }
            logger.warning("Ignoring \(field) command: a move is currently running.")
            return true
        }

        switch cmd {
        case .setTarget(let c):
            if !maybeIgnore("set_target") {
                setTargetHeadPose(Matrix4(rowMajorFlat: c.head))
            }
            sendResponse(["status": .from("ok"), "command": .from("set_target")])

        case .setHeadJoints(let c):
            if !maybeIgnore("set_head_joints") {
                setTargetHeadJointPositions(c.joints)
            }
            sendResponse(["status": .from("ok"), "command": .from("set_head_joints")])

        case .setBodyYaw(let c):
            if !maybeIgnore("set_body_yaw") {
                setTargetBodyYaw(c.bodyYaw)
            }
            sendResponse(["status": .from("ok"), "command": .from("set_body_yaw")])

        case .setAntennas(let c):
            if !maybeIgnore("set_antennas") {
                setTargetAntennaJointPositions(c.antennas)
            }
            sendResponse(["status": .from("ok"), "command": .from("set_antennas")])

        case .setFullTarget(let c):
            if !maybeIgnore("set_full_target") {
                if let head = c.head {
                    setTargetHeadPose(Matrix4(rowMajorFlat: head))
                }
                if let bodyYaw = c.bodyYaw {
                    setTargetBodyYaw(bodyYaw)
                }
                if let antennas = c.antennas {
                    setTargetAntennaJointPositions(antennas)
                }
            }
            sendResponse(["status": .from("ok"), "command": .from("set_full_target")])

        case .gotoTarget(let c):
            // NOTE upstream uses Python truthiness (`if cmd.head`): an empty
            // list behaves like nil.
            let head = (c.head?.isEmpty == false) ? Matrix4(rowMajorFlat: c.head!) : nil
            let antennas = (c.antennas?.isEmpty == false) ? c.antennas : nil
            Task { [weak self] in
                guard let self else { return }
                await self.gotoTarget(head: head, antennas: antennas, duration: c.duration, bodyYaw: c.bodyYaw)
                sendResponse(["status": .from("ok"), "command": .from("goto_target"), "completed": .from(true)])
            }

        case .wakeUp:
            Task { [weak self] in
                guard let self else { return }
                await self.wakeUp()
                sendResponse(["status": .from("ok"), "command": .from("wake_up"), "completed": .from(true)])
            }

        case .gotoSleep:
            Task { [weak self] in
                guard let self else { return }
                await self.gotoSleep()
                sendResponse(["status": .from("ok"), "command": .from("goto_sleep"), "completed": .from(true)])
            }

        case .playSound(let c):
            playSound(c.file)
            sendResponse(["status": .from("ok"), "command": .from("play_sound")])

        case .clearIncomingAudio:
            clearIncomingAudio()
            sendResponse(["status": .from("ok"), "command": .from("clear_incoming_audio")])

        case .setSpeechOffsets(let c):
            if c.offsets.count == 6 {
                setSpeechOffsets((c.offsets[0], c.offsets[1], c.offsets[2], c.offsets[3], c.offsets[4], c.offsets[5]))
            }
            sendResponse(["status": .from("ok"), "command": .from("set_speech_offsets")])

        case .setWobbling(let c):
            if let media = mediaServer {
                if c.enabled {
                    media.enableWobbling { [weak self] offsets in
                        self?.setSpeechOffsets(offsets)
                    }
                } else {
                    media.disableWobbling()
                    setSpeechOffsets((0, 0, 0, 0, 0, 0))
                }
            }
            sendResponse(["status": .from("ok"), "command": .from("set_wobbling")])

        case .setMotorMode(let c):
            if let mode = MotorControlMode(rawValue: c.mode) {
                try? setMotorControlMode(mode)
            }
            sendResponse(["motor_mode": .from(c.mode), "status": .from("ok")])

        case .setTorque(let c):
            if let ids = c.ids {
                setMotorTorqueIDs(ids, on: c.on)
            } else if c.on {
                try? setMotorControlMode(.enabled)
            } else {
                try? setMotorControlMode(.disabled)
            }
            sendResponse(["status": .from("ok"), "command": .from("set_torque")])

        case .getMotorMode:
            sendResponse(["motor_mode": .from(getMotorControlMode().rawValue)])

        case .setGravityCompensation(let c):
            do {
                if c.enabled {
                    try setMotorControlMode(.gravityCompensation)
                } else {
                    try setMotorControlMode(.enabled)
                }
            } catch {
                sendResponse(["error": .from(String(describing: error)), "command": .from("set_gravity_compensation")])
                return
            }
            sendResponse(["status": .from("ok"), "command": .from("set_gravity_compensation")])

        case .setAutomaticBodyYaw(let c):
            setAutomaticBodyYaw(c.enabled)
            sendResponse(["status": .from("ok"), "command": .from("set_automatic_body_yaw")])

        case .getState:
            let headPose = currentHeadPoseIfSet
            let antennas = currentAntennaPositionsIfSet
            var stateDict: [String: JSONValue] = [
                "head_pose": headPose.map { pose in
                    .array(pose.rowMajor.map { row in .array(row.map { .number($0) }) })
                } ?? .null,
                "antennas": antennas.map { .array($0.map { .number($0) }) } ?? .null,
                "body_yaw": .number(getPresentBodyYaw()),
                "motor_mode": .from(getMotorControlMode().rawValue),
                "is_recording": .from(isRecording),
                "is_move_running": .from(isMoveRunning),
            ]
            // Upstream calls get_present_antenna_joint_positions().tolist()
            // only when current positions are set; preserved above.
            sendResponse(["state": .object(stateDict)])
            stateDict.removeAll()

        case .getVersion:
            sendResponse(["version": .from(Self.daemonVersion)])

        case .getHardwareID:
            sendResponse(["hardware_id": .null])

        case .setVolume(let c):
            guard let vc = volumeControl else {
                sendResponse(volumeUnavailable(cmd.typeName))
                return
            }
            let ok = vc.setOutputVolume(c.volume)
            sendResponse([
                "status": .from(ok ? "ok" : "error"),
                "command": .from("set_volume"),
                "volume": .from(ok ? c.volume : vc.getOutputVolume()),
            ])

        case .getVolume:
            guard let vc = volumeControl else {
                sendResponse(volumeUnavailable(cmd.typeName))
                return
            }
            sendResponse(["command": .from("get_volume"), "volume": .from(vc.getOutputVolume())])

        case .setMicrophoneVolume(let c):
            guard let vc = volumeControl else {
                sendResponse(volumeUnavailable(cmd.typeName))
                return
            }
            let ok = vc.setInputVolume(c.volume)
            sendResponse([
                "status": .from(ok ? "ok" : "error"),
                "command": .from("set_microphone_volume"),
                "volume": .from(ok ? c.volume : vc.getInputVolume()),
            ])

        case .getMicrophoneVolume:
            guard let vc = volumeControl else {
                sendResponse(volumeUnavailable(cmd.typeName))
                return
            }
            sendResponse(["command": .from("get_microphone_volume"), "volume": .from(vc.getInputVolume())])

        case .applyAudioConfig, .readAudioParameter:
            sendResponse([
                "error": .from("ReSpeaker audio board not available"),
                "command": .from(cmd.typeName),
            ])

        case .startRecording:
            startRecording()
            sendResponse(["status": .from("ok"), "command": .from("start_recording"), "is_recording": .from(true)])

        case .stopRecording:
            stopRecording()
            sendResponse(["status": .from("ok"), "command": .from("stop_recording"), "is_recording": .from(false)])

        case .appendRecord(let c):
            appendRecord(c.record)
            sendResponse(["status": .from("ok"), "command": .from("append_record")])

        case .subscribeLogs:
            // journalctl is Linux/systemd-only; upstream daemons on macOS
            // hosts answer exactly this way.
            sendResponse(["type": .from("log_stream_error"), "error": .from("journalctl not found")])

        case .unsubscribeLogs:
            break  // no active stream possible; silent no-op like upstream

        case .restartDaemon:
            guard let restart = restartDaemonCallback else {
                sendResponse([
                    "error": .from("restart_daemon not supported by this backend host"),
                    "command": .from("restart_daemon"),
                ])
                return
            }
            sendResponse(["status": .from("ok"), "command": .from("restart_daemon")])
            restart()

        case .uploadMoveStart(let c):
            handleUploadStart(c)
        case .uploadMoveChunk(let c):
            handleUploadChunk(c)
        case .uploadMoveFinish(let c):
            handleUploadFinish(c)
        case .uploadAudioStart(let c):
            handleAudioStart(c)
        case .uploadAudioChunk(let c):
            handleAudioChunk(c)
        case .uploadAudioFinish(let c):
            handleAudioFinish(c)
        case .playUploadedMove(let c):
            Task { [weak self] in
                await self?.asyncPlayUploadedMove(c)
            }
        case .cancelMove(let c):
            handleCancelMove(c)
        case .playUploadedAudio(let c):
            handlePlayUploadedAudio(c)
        case .cancelAudio(let c):
            handleCancelAudio(c)

        case .task:
            // TaskRequest is handled by the WS server, not process_command
            // (mirrors upstream's message_adapter split).
            break
        }
        _ = peerID
    }

    private func volumeUnavailable(_ command: String) -> [String: JSONValue] {
        [
            "error": .from("Volume control unavailable: not supported by this backend host"),
            "command": .from(command),
        ]
    }

    // MARK: - Broadcast

    public func broadcastToAllClients(_ payload: String) {
        // WebRTC path added with the media subsystem.
        if let cb = wsBroadcastCallback {
            cb(payload)
        }
    }

    func broadcastJSON(_ dict: [String: JSONValue]) {
        if let data = try? JSONEncoder().encode(JSONValue.object(dict)) {
            broadcastToAllClients(String(decoding: data, as: UTF8.self))
        }
    }
}
