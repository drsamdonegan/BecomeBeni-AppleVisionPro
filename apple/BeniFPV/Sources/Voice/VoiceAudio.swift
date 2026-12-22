import AVFoundation
import BeniCore

/// One local intercom. Listening never touches the input node. Every mic transition uses
/// a fresh graph so an old tap, partial frame or queued packet cannot cross a release.
@MainActor
final class VoiceAudio {
    var onPacket: ((Data) -> Void)?
    var onFailure: ((String) -> Void)?
    private(set) var route = ""

    private let session = AVAudioSession.sharedInstance()
    private var engine: AVAudioEngine?
    private var player: AVAudioPlayerNode?
    private var decoder: VoiceCodec.Decoder?
    private var generation = 0
    private var timer: DispatchSourceTimer?
    private var observers: [NSObjectProtocol] = []
    private var level: Float = 0.7
    private var fullDuplex = false
    private var resumeListening = 0.0
    private var scheduled = 0
    private var decodeErrors = 0
    private var lastInput = 0.0
    private var now: TimeInterval { ProcessInfo.processInfo.systemUptime }

    func start() throws {
        stop()
        try configure(talking: false, duplex: false)
    }

    func transmit(_ enabled: Bool, duplex: Bool = false) throws {
        guard engine != nil else { throw VoiceCodec.Failure.unavailable }
        if enabled == (timer != nil), !enabled || duplex == fullDuplex { return }
        try configure(talking: enabled, duplex: duplex)
    }

    func receive(_ packet: Data) {
        guard canPlay, let decoder else { return }
        do {
            let output = try decoder.decode(packet)
            decodeErrors = 0
            schedule(output)
        } catch {
            decodeErrors += 1
            if decodeErrors >= 5 { fail("Couldn’t decode Beni’s microphone audio.") }
        }
    }

    /// A frame that is already decoded (and cleaned), in the codec's own format.
    func play(_ frame: AVAudioPCMBuffer) {
        if canPlay { schedule(frame) }
    }

    /// Playback is capped at six frames (~120 ms), irrespective of Wi-Fi or UI stalls.
    private var canPlay: Bool {
        guard player != nil, now >= resumeListening else { return false }
        guard engine?.isRunning == true || restartEngine() else {
            fail("Audio stopped. Start listening again.")
            return false
        }
        return scheduled < 6
    }

    private func schedule(_ output: AVAudioPCMBuffer) {
        guard let player else { return }
        let token = generation
        scheduled += 1
        player.scheduleBuffer(output, completionCallbackType: .dataRendered) { @Sendable [weak self] _ in
            Task { @MainActor in
                guard let self, self.generation == token else { return }
                self.scheduled -= 1
            }
        }
        // Absorb one frame of Wi-Fi jitter without holding a lone packet indefinitely.
        if scheduled == 1 && !player.isPlaying {
            let start = mach_absolute_time() + AVAudioTime.hostTime(forSeconds: 0.025)
            player.play(at: AVAudioTime(hostTime: start))
        }
    }

    private var restarts: [TimeInterval] = []
    private var rebuilds: [TimeInterval] = []     // whole-graph rebuilds; kept across rebuilds

    /// Voice processing (Open mic) reconfigures the audio graph a moment after it starts, which
    /// stops the engine (practice of 21 December: "Audio stopped" 1.3-1.9 s after Open mic, twice).
    /// Start the same engine again, at most four times in ten seconds, before calling it a fault.
    private func restartEngine() -> Bool {
        guard let engine else { return false }
        restarts = restarts.filter { now - $0 < 10 } + [now]
        guard restarts.count <= 4 else { return false }
        do {
            engine.prepare()
            try engine.start()
            lastInput = now
            return true
        } catch { return false }
    }

    func volume(_ value: Float) {
        level = max(0, min(1, value))
        player?.volume = level
    }

    func stop() {
        guard engine != nil else { return }
        clearGraph()
        try? session.setActive(false, options: .notifyOthersOnDeactivation)
    }

    private func clearGraph() {
        generation &+= 1
        restarts = []
        timer?.cancel()
        timer = nil
        observers.forEach(NotificationCenter.default.removeObserver)
        observers.removeAll()
        player?.stop()
        engine?.stop()
        player = nil
        engine = nil
        decoder = nil
        scheduled = 0
        decodeErrors = 0
        fullDuplex = false
        route = ""
    }

    private func fail(_ reason: String) {
        stop()
        onFailure?(reason)
    }

    private func configure(talking: Bool, duplex: Bool) throws {
        let releasing = timer != nil
        clearGraph()
        do {
            let allowed = AVAudioApplication.shared.recordPermission == .granted
            if talking && !allowed { throw VoiceCodec.Failure.unavailable }
            // With the microphone allowed, listening already uses the voice chat category, so
            // turning the mic on or off rebuilds the graph without changing the session: a
            // category change re-routes audio, blocks the main thread up to a second and posted
            // the route change that switched Open mic off again (practice of 21 December).
            if allowed {
                if session.category != .playAndRecord || session.mode != .voiceChat {
                    try session.setCategory(.playAndRecord, mode: .voiceChat)
                }
            } else if session.category != .playback {
                try session.setCategory(.playback, mode: .default)
            }
            try? session.setPreferredIOBufferDuration(0.010)
            try session.setActive(true)
            let graph = AVAudioEngine()
            engine = graph
            if talking { try connectMicrophone(to: graph, duplex: duplex) }
            let output = graph.outputNode.outputFormat(forBus: 0)
            guard output.channelCount > 0, output.sampleRate > 0 else { throw VoiceCodec.Failure.unavailable }
            let speaker = AVAudioPlayerNode()
            graph.attach(speaker)
            graph.connect(speaker, to: graph.mainMixerNode, format: VoiceCodec.pcm)
            speaker.volume = level
            player = speaker
            decoder = try VoiceCodec.Decoder()
            graph.prepare()
            try graph.start()
            lastInput = now
            fullDuplex = talking && duplex
            resumeListening = talking ? (duplex ? 0 : .infinity) : (releasing ? now + 0.22 : 0)
            let ports = session.currentRoute
            let inputName = ports.inputs.first?.portName ?? "Microphone"
            let outputName = ports.outputs.first?.portName ?? "System audio"
            route = talking ? "Mic · \(inputName)   Out · \(outputName)" : "Out · \(outputName)"
            watch(graph)
        } catch {
            clearGraph()
            try? session.setActive(false, options: .notifyOthersOnDeactivation)
            throw error
        }
    }

    private func connectMicrophone(to graph: AVAudioEngine, duplex: Bool) throws {
        guard session.isInputAvailable else { throw VoiceCodec.Failure.unavailable }
        let input = graph.inputNode
        // A route without voice processing can still use half-duplex hold-to-talk.
        if duplex { try input.setVoiceProcessingEnabled(true) }
        let format = input.outputFormat(forBus: 0)
        guard format.channelCount > 0, format.commonFormat == .pcmFormatFloat32 else {
            throw VoiceCodec.Failure.inputFormat
        }
        let encoder = try VoiceCodec.Encoder(sampleRate: format.sampleRate)
        let ring = VoiceSamples(frameSize: Int(encoder.input.frameLength))
        var talkGain = TalkGain()
        let sink = Self.makeSink(ring)
        graph.attach(sink)
        graph.connect(input, to: sink, format: format)

        // Pull complete frames outside the real-time callback. A dispatch timer coalesces
        // missed ticks, so a slow UI cannot queue up an unlimited number of mic callbacks.
        let token = generation
        let pump = DispatchSource.makeTimerSource(queue: .main)
        pump.schedule(deadline: .now() + .milliseconds(10), repeating: .milliseconds(10),
                      leeway: .milliseconds(1))
        pump.setEventHandler { [weak self] in
            guard let self, token == self.generation else { return }
            guard ring.take(into: encoder.input) else {
                if self.now - self.lastInput > 1.5 {
                    if self.engine?.isRunning != true, self.restartEngine() { return }
                    self.fail("Microphone stopped. Check the audio input.")
                }
                return
            }
            self.lastInput = self.now
            // Louder on Beni's speaker: slow gain toward full scale, soft-limited (build 38)
            if let channel = encoder.input.floatChannelData?[0] {
                talkGain.process(channel, count: Int(encoder.input.frameLength))
            }
            do { self.onPacket?(try encoder.encode()) }
            catch { self.fail("Couldn’t encode the microphone audio.") }
        }
        timer = pump
        pump.resume()
    }

    /// A standard input tap can batch 100 ms or more. A sink reads the native render blocks
    /// without allocating, locking, encoding, or making a dispatch call on the real-time thread.
    private nonisolated static func makeSink(_ ring: VoiceSamples) -> AVAudioSinkNode {
        AVAudioSinkNode { _, frames, buffers in
            let first = buffers.pointee.mBuffers
            let stride = Int(first.mNumberChannels)
            guard let data = first.mData, stride > 0,
                  Int(first.mDataByteSize) >= Int(frames) * stride * MemoryLayout<Float>.stride else {
                return kAudio_ParamError
            }
            ring.append(data.assumingMemoryBound(to: Float.self), count: Int(frames), stride: stride)
            return noErr
        }
    }

    private var portIDs: [String] {
        let ports = session.currentRoute
        return (ports.inputs + ports.outputs).map(\.uid)
    }

    private func watch(_ graph: AVAudioEngine) {
        let token = generation
        let original = portIDs
        let names: [Notification.Name] = [
            AVAudioSession.interruptionNotification, AVAudioSession.mediaServicesWereLostNotification,
            AVAudioSession.mediaServicesWereResetNotification, AVAudioSession.routeChangeNotification,
            .AVAudioEngineConfigurationChange
        ]
        observers = names.map { name in
            let source: AnyObject? = name == .AVAudioEngineConfigurationChange ? graph : nil
            return NotificationCenter.default.addObserver(forName: name, object: source, queue: nil) {
                @Sendable [weak self] notification in
                if name == AVAudioSession.interruptionNotification,
                   let type = notification.userInfo?[AVAudioSessionInterruptionTypeKey] as? UInt,
                   type == AVAudioSession.InterruptionType.ended.rawValue { return }
                // Never deallocate a graph from inside its engine notification handler.
                Task { @MainActor in
                    guard let self, self.generation == token else { return }
                    if name == AVAudioSession.routeChangeNotification || name == .AVAudioEngineConfigurationChange {
                        // Our own mic and voice-processing changes re-route too. While the graph
                        // still runs, carry on; if it stopped, rebuild it once as it was.
                        if self.engine?.isRunning == true || self.restartEngine() { return }
                        _ = original
                        let talking = self.timer != nil, duplex = self.fullDuplex
                        self.rebuilds = self.rebuilds.filter { self.now - $0 < 30 } + [self.now]
                        guard self.rebuilds.count <= 2 else {
                            self.fail("Audio keeps resetting. Try Hold to talk."); return
                        }
                        do { try self.configure(talking: talking, duplex: duplex) }
                        catch { self.fail("Audio route changed. Check your headphones and start listening again.") }
                    } else {
                        self.fail("Audio interrupted. Start listening again when ready.")
                    }
                }
            }
        }
    }
}
