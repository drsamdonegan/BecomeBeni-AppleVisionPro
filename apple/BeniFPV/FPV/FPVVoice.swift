import AVFAudio
import CryptoKit
import Foundation
import Observation

/// BecomeBeni voice: Listen to Beni and talk through it, over FPV's own link to the Mac.
/// VoiceAudio and VoiceCodec (Sources/Voice) do the audio and Opus work; there is no TLS,
/// certificate or code. Audio frames are sealed with
/// ChaCha20-Poly1305 under a key from the session key (the Mac's fpv_voice.Sealer).
///
/// The app tells the Mac what it wants ("voice <listen> <mic> <talk n>") and repeats it until the
/// Mac's "voice" line matches. After a lapse Listen resumes by itself; the microphone resumes only
/// from Open mic and only when the lapse was under 60 s. Voice never touches driving or the look.
@MainActor @Observable final class FPVVoice {
    enum Mic: String { case off, held, open }

    var listen = false { didSet { if listen != oldValue { wishChanged() } } }
    private(set) var mic = Mic.off
    var volume: Float = 0.65 { didSet { audio.volume(volume) } }
    /// The Mac's word: off, starting, on, stopping, error.
    private(set) var macState = "off"
    private(set) var macDetail = ""
    private(set) var hearing = false
    private(set) var notice = "" { didSet { if !notice.isEmpty && notice != oldValue { note(notice) } } }
    private(set) var permission = AVAudioApplication.shared.recordPermission
    /// The red mark: the microphone is live and its audio is going to Beni.
    var micLive: Bool { mic != .off && transmitting }

    @ObservationIgnored var sendWish: ((String) -> Void)?
    /// A short note for the Mac's report: why the mic went off, permission, audio faults.
    @ObservationIgnored var sendNote: ((String) -> Void)?
    private func note(_ text: String) {
        let clean = text.unicodeScalars.filter { $0.isASCII && $0.value >= 32 }.map(String.init).joined()
        sendNote?("vnote " + String(clean.prefix(110)))
    }
    /// Re-read the microphone permission (the menu shows it, with a way to Settings).
    func refreshPermission() { permission = AVAudioApplication.shared.recordPermission }
    @ObservationIgnored var sendTalk: ((Data) -> Void)?
    @ObservationIgnored private let audio = VoiceAudio()
    @ObservationIgnored private var talk = 0
    @ObservationIgnored private var playing = false
    @ObservationIgnored private var transmitting = false
    @ObservationIgnored private var lastWish = 0.0
    @ObservationIgnored private var lapseStart: Double?
    @ObservationIgnored private var holdLimit: Task<Void, Never>?
    private var now: Double { ProcessInfo.processInfo.systemUptime }

    init() {
        audio.onFailure = { [weak self] reason in self?.audioFailed(reason) }
        audio.onPacket = { [weak self] packet in
            guard let self, self.transmitting, self.mic != .off, self.macState == "on" else { return }
            self.sendTalk?(packet)
        }
    }

    var wish: String { "voice \(listen ? 1 : 0) \(mic.rawValue) \(talk)" }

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
        applyLocal()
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

    /// The Mac's "voice <state> <mic> <talk> <hearing> <detail…>" line.
    func macLine(_ fields: [String]) {
        guard fields.count >= 5, fields[0] == "voice" else { return }
        if macState != fields[1] { macState = fields[1] }
        let detail = fields.dropFirst(5).joined(separator: " ")
        if macDetail != detail { macDetail = detail }
        let hear = fields[4] == "1"
        if hearing != hear { hearing = hear }
        applyLocal()
        let agrees = (macState == "on") == listen && (!listen || fields[2] == (macState == "on" ? mic.rawValue : "off"))
        if !agrees && now - lastWish >= 0.5 { sayWish() }
    }

    /// Beni's microphone, opened.
    func heard(_ opus: Data) {
        guard listen, playing, VoiceCodec.isVoicePacket(opus) else { return }
        audio.receive(opus)
    }

    /// Called about every 25 ms by the link: repeats the wish every 2 s, and handles a lapse.
    func tick(linked: Bool) {
        if !linked {
            if lapseStart == nil {
                lapseStart = now
                if mic == .held { setMic(.off) }       // a held talk never survives a lapse
                stopTransmit()
            }
            return
        }
        if let start = lapseStart {
            lapseStart = nil
            if mic == .open && now - start >= 60 {
                mic = .off                              // a long lapse: the mic stays off
                notice = "Mic turned off after the link was down for a minute."
            }
            sayWish()
            applyLocal()
        }
        if now - lastWish >= 2 { sayWish() }
    }

    func pause() {
        if mic == .held { setMic(.off) }
        stopTransmit()
    }

    func shutDown() {
        listen = false
        mic = .off
        stopTransmit()
        if playing { audio.stop(); playing = false }
    }

    private func wishChanged() {
        if !listen && mic != .off { mic = .off }
        for delay in [0.0, 0.05, 0.15] {
            DispatchQueue.main.asyncAfter(deadline: .now() + delay) { [weak self] in self?.sayWish() }
        }
        applyLocal()
    }

    private func sayWish() {
        lastWish = now
        sendWish?(wish)
    }

    /// Local audio follows the Mac: play only while Beni's microphone is on, send only while the
    /// Mac accepts talk.
    private func applyLocal() {
        let on = macState == "on" && listen
        if on && !playing {
            do {
                try audio.start()
                audio.volume(volume)
                playing = true
                notice = ""
            } catch { notice = "Audio output unavailable. Try Listen again." }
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
        audio.stop()
        wishChanged()                // Listen stays wanted: it starts again on the next Mac line
    }
}

/// The Mac's fpv_voice.Sealer: b"bva1" direction counter(8) ChaCha20-Poly1305(opus).
struct VoiceSealer {
    static let talk: UInt8 = 0, listen: UInt8 = 1
    private let key: SymmetricKey
    private let sid: Data
    private var sent: UInt64 = 0
    private var last: UInt64 = 0
    private var any = false

    init(sessionKey: SymmetricKey, sid: String) {
        key = SymmetricKey(data: Data(HMAC<SHA256>.authenticationCode(for: Data("BeniFPV-voice-v1".utf8),
                                                                       using: sessionKey)))
        self.sid = Data(sid.utf8)
    }

    private static func nonce(_ direction: UInt8, _ counter: UInt64) -> ChaChaPoly.Nonce {
        var bytes = Data([0, 0, 0, direction])
        withUnsafeBytes(of: counter.bigEndian) { bytes.append(contentsOf: $0) }
        return try! ChaChaPoly.Nonce(data: bytes)
    }

    mutating func seal(_ opus: Data) -> Data? {
        sent += 1
        var head = Data("bva1".utf8)
        head.append(Self.talk)
        withUnsafeBytes(of: sent.bigEndian) { head.append(contentsOf: $0) }
        let aad = Data("bva1".utf8) + sid + Data([Self.talk])
        guard let box = try? ChaChaPoly.seal(opus, using: key, nonce: Self.nonce(Self.talk, sent),
                                             authenticating: aad) else { return nil }
        return head + box.ciphertext + box.tag
    }

    mutating func open(_ packet: Data) -> Data? {
        let p = [UInt8](packet)
        guard p.count >= 13 + 16, p[0...3] == [98, 118, 97, 49], p[4] == Self.listen else { return nil }
        let counter = p[5...12].reduce(UInt64(0)) { $0 << 8 | UInt64($1) }
        guard !any || counter > last else { return nil }
        let body = Data(p[13...])
        let aad = Data("bva1".utf8) + sid + Data([Self.listen])
        guard let box = try? ChaChaPoly.SealedBox(nonce: Self.nonce(Self.listen, counter),
                                                  ciphertext: body.dropLast(16), tag: body.suffix(16)),
              let opus = try? ChaChaPoly.open(box, using: key, authenticating: aad) else { return nil }
        last = counter
        any = true
        return opus
    }
}
