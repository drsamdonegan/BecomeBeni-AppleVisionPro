import Foundation

// Jump, flips, dance and horn on the headset: a port of the Mac's fpv_actions, inside the same
// 50 Hz loop as the drive. There is no second writer of heartbeats and no queue of commands.

extension FPVAction {
    /// Mondo's /cmd/rc/joystick: bit 50 is an ordinary jump, bits 51-53 the flip.
    var stunt: UInt64? {
        switch self {
        case .jump: return 1 << 50
        case .forward: return 1 << 51
        case .back: return 2 << 51
        case .left: return 3 << 51
        case .right: return 4 << 51
        case .dance, .horn: return nil
        }
    }

    /// Heartbeats that carry the stunt bits.
    var pulses: Int { self == .jump ? 10 : stunt == nil ? 0 : 9 }

    /// How long the tilt and lean stops are suspended for a stunt, from its first word.
    var window: Double { self == .jump ? 1.5 : stunt == nil ? 0 : 3 }
}

public struct BeniMoves {
    /// What the Moves panel shows; `ready` is the only one a move is accepted in.
    public enum Status: String, Sendable {
        case drive, status, charging, auto, video, gear, steady, dance, cooldown, settle, ready
    }

    public enum Event: Equatable, Sendable {
        case status(Status)
        /// `why` is the status that refused it, nil when it was accepted.
        case reply(index: UInt64, action: FPVAction, why: Status?)
        /// The horn was allowed: the link plays it, and answers.
        case horn(index: UInt64)
        case note(String)
    }

    /// The Moves panel is open (action nil), or one press.
    public struct Ask: Equatable, Sendable {
        public let index: UInt64, action: FPVAction?
        public init(index: UInt64, action: FPVAction?) { self.index = index; self.action = action }
    }

    static let settle = 0.5, cooldown = 3.0, dance = 2.8, hornGap = 1.0, tell = 0.2
    static let steadyTenths = 40.0, steadySeconds = 1.0

    // kept from one follow to the next
    var motionUntil = -Double.infinity
    var hornUntil = -Double.infinity

    private(set) var events: [Event] = []
    private(set) var parked = false
    fileprivate var menuSince: Double?
    fileprivate var inMenu = false
    fileprivate var stillSince: Double?
    fileprivate(set) var active: FPVAction?
    fileprivate var started = 0.0
    fileprivate var remaining = 0
    fileprivate var lastStatus: Status?
    fileprivate var tellAt = -Double.infinity
    fileprivate var pending: Ask?
    fileprivate var needSteady = false
    fileprivate var steadySince: Double?

    init(motionUntil: Double = -.infinity, hornUntil: Double = -.infinity) {
        self.motionUntil = motionUntil
        self.hornUntil = hornUntil
    }

    mutating func takeEvents() -> [Event] {
        defer { events = [] }
        return events
    }

    /// With every head pose. A press lives for one update only. Poses can come faster than updates:
    /// a pose without a press leaves one alone, unless the Moves panel has closed.
    mutating func pose(_ ask: Ask?) {
        if ask == nil && pending?.action != .horn { pending = nil }
        inMenu = ask != nil && ask?.action != .horn
        if inMenu { parked = true } else if ask == nil { parked = false }
        if ask?.action != nil { pending = ask }
    }

    /// The Moves panel owns the look and the hands, or a move is still running.
    func holding(_ now: Double) -> Bool { parked || now < motionUntil }

    mutating func interrupt() {
        active = nil
        stillSince = nil
        inMenu = false
        menuSince = nil
    }

    /// Called once per heartbeat actually sent: the stunt bits it carries, if any.
    mutating func takeStunt() -> UInt64? {
        guard let bits = active?.stunt, remaining > 0 else { return nil }
        remaining -= 1
        return bits
    }

    /// Two side-to-side sways with four nods, tapering to level; otherwise level, with the one-count
    /// nudge each second that keeps Beni's own movement from resuming while a move is chosen.
    func offsets(_ now: Double) -> (tilt: Int, pan: Int) {
        guard active == .dance else {
            if let menuSince, now >= motionUntil {
                return (BeniWord.level - Int(((now - menuSince) / BeniFollow.dither).rounded(.down)) % 2, 0)
            }
            return (BeniWord.level, 0)
        }
        let phase = max(0, min(1, (now - started) / Self.dance))
        let envelope = min(1, 6 * phase, 6 * (1 - phase))
        let nod = Int((12 * envelope * sin(8 * .pi * phase)).rounded(.toNearestOrEven))
        return (BeniWord.level + nod, BeniPan.counts(5 * envelope * sin(4 * .pi * phase)))
    }

    fileprivate mutating func steadied(_ now: Double, _ watch: BeniWatch) -> Bool {
        guard let last = watch.rows.last, now - last.at <= 0.5, let p = last.pitch, let r = last.roll,
              abs(p) <= Self.steadyTenths, abs(r) <= Self.steadyTenths else {
            steadySince = nil
            return false
        }
        let since = steadySince ?? now
        steadySince = since
        return now - since >= Self.steadySeconds
    }

    fileprivate mutating func say(_ event: Event) { if events.count < 100 { events.append(event) } }
}

extension BeniFollow {
    /// After the status and pose checks, before the word: may a move start, is one running, and
    /// what became of the press that came with the last pose.
    mutating func updateMoves(_ now: Double, _ watch: inout BeniWatch, pictureAt: Double?, radioGap: Bool) {
        let ask = moves.pending
        moves.pending = nil
        guard phase == .follow, reason == nil, !gap, !lost, let headAt,
              (0...Self.poseLimit).contains(now - headAt) else { return moves.interrupt() }
        if !moves.inMenu { moves.menuSince = nil } else if moves.menuSince == nil { moves.menuSince = now }
        var reason = block(now, watch, pictureAt, radioGap)
        // Even a stalled loop must never stretch a stunt pulse across a long gap.
        let limit = moves.active == .dance ? BeniMoves.dance : 0.25
        if reason != nil || (moves.active != nil && now - moves.started >= limit) { moves.active = nil }
        if moves.needSteady && now >= moves.motionUntil {
            if moves.steadied(now, watch) {
                moves.needSteady = false
                moves.say(.note("Beni steady after the move"))
            } else {
                moves.motionUntil = now + 0.1       // wheels and moves stay held until Beni is level
                reason = reason ?? .steady
            }
        }
        var status: BeniMoves.Status
        if reason != nil || now < moves.motionUntil {
            moves.stillSince = nil
            status = reason ?? (moves.active == .dance ? .dance : .cooldown)
        } else {
            if !stationary(now, watch) { moves.stillSince = nil } else if moves.stillSince == nil { moves.stillSince = now }
            status = moves.stillSince.map { now - $0 >= BeniMoves.settle } == true ? .ready : .settle
        }
        if let ask, let action = ask.action {
            var why: BeniMoves.Status? = status
            if action == .horn {
                why = now < moves.hornUntil ? .cooldown : watch.problem(now) != nil ? .status : nil
                if why == nil {
                    moves.hornUntil = now + BeniMoves.hornGap
                    moves.say(.horn(index: ask.index))
                }
            } else if status == .ready {
                moves.active = action
                moves.started = now
                moves.remaining = action.pulses
                moves.motionUntil = now + max(BeniMoves.cooldown, action.window)
                if action.stunt != nil {
                    watch.stuntUntil = now + action.window
                    moves.needSteady = true
                    moves.steadySince = nil
                }
                moves.stillSince = nil
                why = nil
                status = action == .dance ? .dance : .cooldown
            }
            if action != .horn || why != nil { moves.say(.reply(index: ask.index, action: action, why: why)) }
        }
        if status != moves.lastStatus || now >= moves.tellAt {
            moves.lastStatus = status
            moves.tellAt = now + BeniMoves.tell
            moves.say(.status(status))
        }
    }

    private func block(_ now: Double, _ watch: BeniWatch, _ pictureAt: Double?, _ radioGap: Bool) -> BeniMoves.Status? {
        if !moves.inMenu { return .drive }
        if radioGap || watch.problem(now) != nil { return .status }
        if (watch.status.powerBits ?? 2) & 2 != 0 { return .charging }
        if watch.status.egoActive != 0 { return .auto }
        if BeniWatch.late(pictureAt, now, Self.frozen) { return .video }
        return gear == BeniWord.sport ? .gear : nil       // never a stunt in Sport
    }

    private func stationary(_ now: Double, _ watch: BeniWatch) -> Bool {
        let s = watch.status
        guard !BeniWatch.late(s.robotAt, now, 0.25), let v = s.velocity, abs(v) < 10,
              let p = s.pitchTenths, let r = s.rollTenths, max(abs(p), abs(r)) <= 80 else { return false }
        return hands == nil && wheels == (0, 0) && look.offset == 0 && pan.offset == 0 && !look.handing(now)
            && abs(tilt - BeniWord.level) <= 1
    }

    /// The word while the Moves panel or a move owns Beni: wheels at zero, head look ignored. The
    /// hands must let go and pinch again before they drive.
    mutating func park(_ now: Double, rolling: Bool) {
        armed = false
        hands = nil
        drive.zero(now)
        wheels = (0, 0)
        hold = moves.active == nil ? "moves" : "move running"
        if zeroSince == nil { zeroSince = now }
        if case .asking = sportCheck { sportCheck = .unknown }        // ask again after the move
        if gear == BeniWord.sport, baseGear != BeniWord.sport, let zeroSince, now - zeroSince >= Self.gearZero, !rolling {
            gear = baseGear                               // out of Sport before any move
        }
        let want = moves.offsets(now), delta = want.tilt - tilt
        if delta != 0, moved.map({ now - $0 >= Self.period - 1e-9 }) ?? true || moves.active?.stunt != nil {
            tilt += max(-16, min(16, delta))
            moved = now
        }
        look.stationary(now, pan: want.pan)
    }
}
