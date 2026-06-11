import ArgumentParser
import Foundation
import ReachyMiniDaemon
import ReachyMiniMedia
#if HAS_MUJOCO
import MuJoCoBackend
#endif

@main
struct DaemonCLI: AsyncParsableCommand {
    static let configuration = CommandConfiguration(
        commandName: "reachy-mini-daemon",
        abstract: "Reachy Mini daemon (Swift port)."
    )

    @Flag(name: .customLong("mockup"), help: "Use the lightweight mockup simulation backend (no physics).")
    var mockupSim = false

    @Flag(name: .customLong("sim"), help: "Use the MuJoCo simulation backend.")
    var sim = false

    @Option(help: "Host/interface to bind.")
    var host: String = "0.0.0.0"

    @Option(help: "Port for the HTTP/WebSocket server.")
    var port: Int = 8000

    @Flag(name: .customLong("wake-up-on-start"), help: "Wake the robot up once the daemon is running.")
    var wakeUpOnStart = false

    @Flag(name: .customLong("no-goto-sleep-on-stop"), help: "Skip the goto-sleep sequence on shutdown.")
    var noGotoSleepOnStop = false

    @Flag(name: .customLong("no-media"), help: "Disable sound playback / volume control / wobbler.")
    var noMedia = false

    @Option(help: "MuJoCo scene name (with --sim).")
    var scene: String = "empty"

    func run() async throws {
        let backend: Backend
        if sim {
            #if HAS_MUJOCO
            backend = try MuJoCoBackend(scene: scene)
            #else
            throw ValidationError("--sim requires the MuJoCo library; run Scripts/setup_mujoco.sh and rebuild")
            #endif
        } else {
            backend = try MockupSimBackend()
        }

        var mediaServer: MacMediaServer?
        if !noMedia {
            let media = MacMediaServer()
            backend.mediaServer = media
            backend.volumeControl = media.volumeControl
            mediaServer = media
        }
        defer { _ = mediaServer }  // keep the (weakly-held) media server alive

        let daemon = ReachyMiniDaemon(
            backend: backend,
            simulationEnabled: sim,
            mockupSimEnabled: mockupSim || !sim
        )
        try await daemon.start(wakeUpOnStart: wakeUpOnStart)

        let server = DaemonServer(daemon: daemon, host: host, port: port)
        let gotoSleepOnStop = !noGotoSleepOnStop

        // Graceful Ctrl-C: stop the daemon (optionally sleeping) then exit.
        signal(SIGINT, SIG_IGN)
        let sigintSource = DispatchSource.makeSignalSource(signal: SIGINT, queue: .main)
        sigintSource.setEventHandler {
            Task {
                await daemon.stop(gotoSleepOnStop: gotoSleepOnStop)
                Foundation.exit(0)
            }
        }
        sigintSource.resume()

        try await server.run()
        await daemon.stop(gotoSleepOnStop: gotoSleepOnStop)
    }
}
