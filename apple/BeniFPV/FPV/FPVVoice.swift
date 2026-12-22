import AVFAudio
import BeniCore
import Foundation
import Observation

/// BecomeBeni voice: Listen to Beni and talk through it, over the headset's own link to Beni.
/// VoiceAudio plays and records, BeniCore's BeniVoice moves the finished Opus packets, and FPVNoise
/// takes Beni's own fan out of what is played.
///
/// `want` says what the person asked for; Beni's side follows it. After a lapse Listen resumes by
/// itself; the microphone resumes only from Open mic and only when the lapse was under 60 s. Voice
/// never touches driving or the look.
@MainActor @Observable final class FPVVoice {
    typealias Mic = BeniVoice.Mic

    var listen = false { didSet { if listen != oldValue { wishChanged() } } }
    private(set) var mic = Mic.off
    var volume = UserDefaults.standard.object(forKey: "beniVolume") as? Float ?? 0.65 {
        didSet { audio.volume(volume); UserDefaults.standard.set(volume, forKey: "beniVolume") }
    }
    /// Beni's side of the voice link, and why it is off after a fault.
    private(set) var state = BeniVoice.State.off
    private(set) var detail = ""
    private(set) var hearing = false
    private(set) var notice = "" { didSet { if !notice.isEmpty && notice != oldValue { note(notice) } } }
    private(set) var permission = AVAudioApplication.shared.recordPermission
    /// The red mark: the microphone is live and its audio is going to Beni.
    var micLive: Bool { mic != .off && transmitting }

    /// Remembered on this headset. Low unless chosen otherwise, as on the Mac.
    var noise = FPVNoiseLevel(rawValue: UserDefaults.standard.string(forKey: "beniNoise") ?? "") ?? .low {
        didSet {
            guard noise != oldValue else { return }
            UserDefaults.standard.set(noise.rawValue, forKey: "beniNoise")
            note("noise \(noise.rawValue)")
            rawUntil = 0
            noiseFailed = false
            if noise != .off { filter.warmUp() }
        }
    }
    /// The filter could not run: Beni is played as it is, and the filter is tried again.
    private(set) var noiseFailed = false

    @ObservationIgnored var onWant: ((BeniVoice.Want) -> Void)?
    /// One packet from the microphone, and the utterance it belongs to.
    @ObservationIgnored var onTalk: ((Data, UInt64) -> Void)?
    @ObservationIgnored private let audio = VoiceAudio()
    @ObservationIgnored private let filter = FPVNoise()
    @ObservationIgnored private var talk: UInt64 = 0
    @ObservationIgnored private var playing = false
    private var transmitting = false
    @ObservationIgnored private var lapseStart: Double?
    @ObservationIgnored private var audioRetryAt = 0.0
    @ObservationIgnored private var holdLimit: Task<Void, Never>?
    // the noise filter: frames in it now, frames it could not clean in a row
    @ObservationIgnored private var filtering = 0
    @ObservationIgnored private var filterRun = 0
    @ObservationIgnored private var missed = 0
    @ObservationIgnored private var rawUntil = 0.0
    private static let filterLimit = 3           // 60 ms, as on the Mac: then the original is played
    private var now: Double { ProcessInfo.processInfo.systemUptime }

    init() {
        audio.onFailure = { [weak self] reason in self?.audioFailed(reason) }
        audio.onPacket = { [weak self] packet in
            guard let self, self.transmitting, self.mic != .off, self.state == .on else { return }
            self.onTalk?(packet, self.talk)
        }
    }

    var want: BeniVoice.Want { BeniVoice.Want(listen: listen, mic: mic, talk: talk) }

    private func note(_ text: String) { FPVLog.shared.add("voice \(text)") }

    /// Re-read the microphone permission (the menu shows it, with a way to Settings).
    func refreshPermission() { permission = AVAudioApplication.shared.recordPermission }

    // ---- the person's controls ---------------------------------------------------------------

    func setMic(_ mode: Mic) {
        guard mode != mic else { return }
        if mode != .off {
            permission = AVAudioApplication.shared.recordPermission
            guard permission == .granted else {
                note("mic \(mode.rawValue) asked, permission \(permission == .denied ? "denied" : "not decided")")
                askPermission(then: mode == .open ? .open : nil)
                return
            }
            // Talking needs Beni's voice link, which Listen opens: turn it on rather than refuse.
            // (The practice run of 21 December: Open mic stayed greyed out until Listen, so taps
            // on it did nothing.)
            if !listen { listen = true }
            talk += 1
        }
        mic = mode
        note("mic \(mode.rawValue) chosen")
        holdLimit?.cancel()
        holdLimit = nil
        if mode == .held {
            holdLimit = Task { [weak self] in
                try? await Task.sleep(for: .seconds(20))
                guard !Task.isCancelled else { return }
                self?.setMic(.off)
            }
        }
        wishChanged()
    }

    func askPermission(then mode: Mic? = nil) {
        Task { [weak self] in
            _ = await AVAudioApplication.requestRecordPermission()
            guard let self else { return }
            self.permission = AVAudioApplication.shared.recordPermission
            self.notice = self.permission == .granted ? "" : "Allow the microphone in Settings to talk."
            // Open mic was a tap, so it goes on once allowed; Hold to talk needs a fresh hold.
            if self.permission == .granted, let mode { self.setMic(mode) }
        }
    }

    /// One plain line for the mic, so its state is never a guess.
    var micLine: String {
        switch mic {
        case .off: return "Mic off: Beni cannot hear you"
        case .held: return transmitting ? "TALKING: Beni hears you while you hold" : "Hold to talk: starting…"
        case .open: return transmitting ? "MIC OPEN: Beni hears you" : "Mic open: waiting for Beni's voice link…"
        }
    }

    // ---- the link ----------------------------------------------------------------------------

    /// Called about every 25 ms by the link, with Beni's side of the voice.
    func tick(linked: Bool, state: BeniVoice.State, detail: String, hearing: Bool) {
        if self.state != state { self.state = state }
        if self.detail != detail { self.detail = detail }
        if self.hearing != hearing { self.hearing = hearing }
        if !linked {
            if lapseStart == nil {
                lapseStart = now
                if mic == .held { setMic(.off) }       // a held talk never survives a lapse
                stopTransmit()
            }
        } else if let start = lapseStart {
            lapseStart = nil
            if mic == .open && now - start >= 60 {
                notice = "Mic turned off after the link was down for a minute."
                setMic(.off)                            // a long lapse: the mic stays off
            }
        }
        applyLocal()
    }

    /// Beni's microphone: cleaned if the filter keeps up, otherwise exactly as it came.
    func heard(_ opus: Data) {
        guard listen, playing, VoiceCodec.isVoicePacket(opus) else { return }
        guard noise != .off, now >= rawUntil else { audio.receive(opus); return }
        guard filtering < Self.filterLimit else {
            filterRun += 1                              // what is still in the filter is too late now
            audio.receive(opus)
            return
        }
        filtering += 1
        let run = filterRun
        filter.clean(opus, wet: noise.wet) { [weak self] sound in
            DispatchQueue.main.async { MainActor.assumeIsolated { self?.cleaned(sound, opus, run) } }
        }
    }

    private func cleaned(_ sound: FPVNoise.Sound?, _ opus: Data, _ run: Int) {
        filtering -= 1
        guard listen, playing, run == filterRun else { return }
        if let sound {
            missed = 0
            if noiseFailed { noiseFailed = false }
            audio.play(sound.pcm)
            return
        }
        audio.receive(opus)
        missed += 1
        if missed >= 5 {
            missed = 0
            rawUntil = now + 10
            if !noiseFailed { noiseFailed = true; note("noise filter not running, playing Beni as it is") }
            filter.restart()
        }
    }

    func pause() {
        if mic == .held { setMic(.off) }
        stopTransmit()
    }

    func shutDown() {
        holdLimit?.cancel()
        holdLimit = nil
        mic = .off
        if listen { listen = false } else { wishChanged() }
        if playing { audio.stop(); playing = false }
    }

    private func wishChanged() {
        if !listen && mic != .off { mic = .off }
        if listen && noise != .off { filter.warmUp() }
        onWant?(want)
        applyLocal()
    }

    /// Local audio follows Beni's side: play only while Beni's microphone is on, send only while
    /// Beni takes talk.
    private func applyLocal() {
        let on = state == .on && listen
        if on && !playing {
            guard now >= audioRetryAt else { return }
            do {
                try audio.start()
                audio.volume(volume)
                playing = true
                notice = ""
            } catch {
                audioRetryAt = now + 2
                notice = "Audio output unavailable. Trying again…"
            }
        } else if !on && playing {
            stopTransmit()
            audio.stop()
            playing = false
        }
        let send = on && playing && mic != .off && lapseStart == nil
        if send != transmitting {
            do {
                try audio.transmit(send, duplex: mic == .open)
                transmitting = send
            } catch {
                transmitting = false
                notice = mic == .open ? "Open mic unavailable on this route. Try Hold to talk." :
                    "Microphone unavailable. Check your input and try again."
                mic = .off
                onWant?(want)
            }
        }
    }

    private func stopTransmit() {
        guard transmitting else { return }
        transmitting = false
        try? audio.transmit(false)
    }

    private func audioFailed(_ reason: String) {
        notice = reason
        transmitting = false
        playing = false
        mic = .off
        audioRetryAt = now + 2                  // Listen stays wanted: the sound starts again then
        onWant?(want)
    }
}
