import Foundation

/// 20 ms of mono Opus at 48 kHz in one packet (RFC 6716 §3.1 and §3.2), 1...960 bytes.
public enum BeniOpus {
    public static let maxBytes = 960

    public static func isFrame(_ packet: [UInt8]) -> Bool {
        guard (1...maxBytes).contains(packet.count), packet[0] & 4 == 0 else { return false }
        let config = Int(packet[0] >> 3)
        let samples = config < 12 ? [480, 960, 1920, 2880][config & 3]
            : config < 16 ? [480, 960][config & 1] : [120, 240, 480, 960][config & 3]
        switch packet[0] & 3 {
        case 0: return samples == 960
        case 1, 2: return samples * 2 == 960
        default: return packet.count >= 2 && samples * Int(packet[1] & 63) == 960
        }
    }
}

/// Beni's microphone and speaker over the owner session: a port of the Mac's fpv_voice (OwnerVoice
/// and FpvVoice). It only moves finished Opus packets; decoding, noise and the headset's own audio
/// happen elsewhere. A fault turns the voice off and tries again in 2 s. It never touches driving.
public struct BeniVoice {
    public enum State: String, Sendable { case off, starting, on, stopping, error }
    public enum Mic: String, Sendable { case off, held, open }

    /// What the person asked for. A new `talk` number is a new utterance.
    public struct Want: Equatable, Sendable {
        public var listen: Bool, mic: Mic, talk: UInt64
        public init(listen: Bool = false, mic: Mic = .off, talk: UInt64 = 0) {
            self.listen = listen; self.mic = mic; self.talk = talk
        }
    }

    static let path = "/cmd/audio/op", reply = "device/cmd/audio/op_rsp", playTopic = "app/data/audio/playback_data"
    static let frame = 0.020, maxAge = 0.150, ackLimit = 0.4, ackPause = 1.0, retry = 2.0
    static let startTimeout = 5.0, stopTimeout = 1.2, heldLimit = 20.0, queueLimit = 5

    public private(set) var state = State.off
    public private(set) var mic = Mic.off
    /// Why the voice is off after a fault, or "".
    public private(set) var detail = ""
    public private(set) var heard = 0, played = 0, droppedOld = 0, pauses = 0, retries = 0
    public var want = Want()

    private var talk: UInt64 = 0
    private var operation: (seq: UInt32, deadline: Double, on: Bool)?
    private var retryAt = 0.0, heldSince: Double?
    private var queue: [(at: Double, opus: [UInt8])] = []
    private var nextFrame: Double?, pausedUntil = 0.0
    private var sequence: UInt32 = 0
    private var sent: [(sn: UInt16, at: Double)] = []
    private var fragment: [UInt8] = []
    private var heardAt = -Double.infinity
    private var lines: [String] = []

    public init() {}

    public func hearing(_ now: Double) -> Bool { now - heardAt < 1 }

    public mutating func takeLines() -> [String] {
        defer { lines = [] }
        return lines
    }

    private mutating func note(_ s: String) { if lines.count < 50 { lines.append("voice: \(s)") } }

    // ---- in ------------------------------------------------------------------------------

    /// Beni's audio substream. Returns a whole valid packet while the voice is on.
    public mutating func media(_ body: [UInt8], flags: UInt8, _ now: Double) -> [UInt8]? {
        guard state == .on, !body.isEmpty else { return nil }
        guard fragment.count + body.count <= BeniOpus.maxBytes else { fragment = []; return nil }
        fragment += body
        if flags & UCP.fMore != 0 { return nil }
        defer { fragment = [] }
        guard BeniOpus.isFrame(fragment) else { return nil }
        heard += 1
        heardAt = now
        return fragment
    }

    /// One packet from the headset's microphone, for utterance `number`.
    public mutating func say(_ opus: [UInt8], talk number: UInt64, _ now: Double) {
        guard state == .on, mic != .off, number == talk, BeniOpus.isFrame(opus) else { return }
        if queue.count >= Self.queueLimit { queue.removeFirst(); droppedOld += 1 }
        queue.append((now, opus))
    }

    // ---- the loop ------------------------------------------------------------------------

    static func data(on: Bool) -> [UInt8] { [0x08, on ? 0 : 1] }

    /// Mondo's playback message: 48 kHz, one channel, 20 ms, time and number from the utterance's start.
    static func playback(_ opus: [UInt8], _ n: UInt32) -> [UInt8] {
        let numbers: [UInt64] = [0, 48000, 1, 20, UInt64(n) * 20 & 0xFFFF_FFFF, UInt64(n), UInt64(opus.count)]
        return Protobuf.bytes(2, numbers.enumerated().flatMap { Protobuf.u32($0.offset + 1, $0.element) } + Protobuf.bytes(8, opus))
    }

    private mutating func quiet() {
        queue = []
        nextFrame = nil
        fragment = []
    }

    private mutating func fail(_ now: Double, _ why: String, _ link: BeniRequests) {
        if let operation { _ = link.take(operation.seq) }
        operation = nil
        state = .error
        mic = .off
        detail = why
        retryAt = now + Self.retry
        quiet()
        note("\(why); trying again in \(Int(Self.retry)) s")
    }

    /// The session is ending: Beni's microphone off, best effort. Everything starts again after it.
    public mutating func detach(_ link: BeniRequests?) {
        if state == .on || state == .starting, let link, link.isReady {
            _ = try? link.request(Self.path, data: Self.data(on: false), topic: nil)
        }
        if state != .off { note("off with the link to Beni") }
        state = .off
        operation = nil
        mic = .off
        sent = []
        quiet()
    }

    public mutating func update(_ now: Double, _ link: BeniRequests) {
        step(now, link)
        if state == .on && mic != .off { play(now, link) }
    }

    private mutating func operate(_ on: Bool, _ now: Double, _ link: BeniRequests) {
        do {
            let seq = try link.request(Self.path, data: Self.data(on: on), topic: nil)
            operation = (seq, now + (on ? Self.startTimeout : Self.stopTimeout), on)
            state = on ? .starting : .stopping
            mic = .off
            detail = ""
            quiet()
        } catch { fail(now, "Couldn’t ask Beni for sound", link) }
    }

    private mutating func step(_ now: Double, _ link: BeniRequests) {
        if let op = operation {
            if let got = link.take(op.seq), got.topic == Self.reply {
                guard let r = try? Protobuf.parseMessage(got.plain), r.seq == op.seq, let code = r.data[1]?.uint else {
                    return fail(now, "Beni’s sound answer was unreadable", link)
                }
                if code != 0 { return fail(now, "Beni declined the intercom (\(code))", link) }
                operation = nil
                state = op.on ? .on : .off
                note(op.on ? "listening to Beni" : "Beni’s microphone off")
            } else if now > op.deadline {
                fail(now, "Beni didn’t answer about sound", link)
            }
            return
        }
        if state == .error {
            if !want.listen { state = .off; detail = "" } else if now >= retryAt { retries += 1; state = .off } else { return }
        }
        if want.listen && state == .off && link.isReady { return operate(true, now, link) }
        if !want.listen && state == .on { return operate(false, now, link) }
        guard state == .on else { return }
        var next = want.mic
        if next == .held, talk == want.talk, let heldSince, now - heldSince > Self.heldLimit { next = .off }
        if next != .off && (mic == .off || want.talk != talk) {
            if next == .held && talk == want.talk && heldSince == nil && ended { next = .off } else {
                sequence = 0
                sent = []
                queue = []
                nextFrame = nil
                heldSince = next == .held ? now : nil
                talk = want.talk
                ended = false
            }
        }
        if next == .off && mic != .off {
            queue = []
            heldSince = nil
            ended = true
        }
        mic = next
    }

    /// The utterance `talk` is over: a held talk that ran out cannot start again under its number.
    private var ended = false

    private mutating func play(_ now: Double, _ link: BeniRequests) {
        sent.removeAll { !link.isWaiting($0.sn) }
        if let oldest = sent.first, now - oldest.at > Self.ackLimit {
            if now >= pausedUntil {
                pauses += 1
                note("Beni slow to take talk: paused for 1 s")
            }
            pausedUntil = now + Self.ackPause
            queue = []
            nextFrame = nil
            return
        }
        guard now >= pausedUntil else { return }
        if nextFrame == nil {
            if queue.isEmpty { return }
            nextFrame = now
        }
        guard let due = nextFrame, now >= due else { return }
        while let first = queue.first, now - first.at > Self.maxAge { queue.removeFirst(); droppedOld += 1 }
        guard !queue.isEmpty else { nextFrame = nil; return }
        let opus = queue.removeFirst().opus, sn = link.nextPacket
        do {
            try link.putPlain(topic: Self.playTopic, plain: Self.playback(opus, sequence))
            sent.append((sn, now))
            sequence &+= 1
            played += 1
            nextFrame = max(due + Self.frame, now + 0.015)
        } catch { fail(now, "Couldn’t send talk to Beni", link) }
    }
}
