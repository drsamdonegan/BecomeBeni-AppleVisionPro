import Foundation

// BecomeBeni without the Mac: the control loop that used to run on the Mac, for the headset.
// Pure logic with no sockets, timers or views: status, head and hands go in, one 8-byte drive word
// comes out every 20 ms. A port of the Mac's standing_nod (Watch), standing_follow (Follow),
// standing_combo (the head pan), standing_fpv (FpvGate, mix) and standing_posture (Posture);
// BeniPilotTests replays runs recorded from that Python and expects the same words.
//
// Moves are in BeniMoves.swift (fpv_actions), the Fast top speed in BeniSpeed.swift (fpv_speed) and
// turning Beni's body from the head in BeniTurn.swift.

/// The only words this headset can send. Bits 58 (emergency stop) and 62 are always zero. Jump and
/// flip bits exist only in `stunt`, on a level word with the wheels centred.
///
/// Mondo's protocol reference puts the speed gear in bits 54-55 and obstacle avoidance in 56-57
/// (0 off, 1 avoid, 2 jump by itself). nebi-lib names them a posture trigger and the speed gear, and
/// this app followed it before version 0.3.0: "Sport" went out as 2 in bits 56-57 and Beni stayed at
/// about 1 m/s. Bits 54-55 now hold 0 or Sport's 2, and Sport drives only after Beni reports it.
public enum BeniWord {
    public static let centre = 31          // tilt channel centre
    public static let level = 4            // tilt counts above centre that read level
    public static let driveFull = 1000, panFull = 60
    /// The everyday words: Beni's slow gear, with obstacle avoidance off or on. And Sport.
    public static let soft = 0, standard = 1, sport = 2

    private static func field(_ value: Int, _ shift: UInt64) -> UInt64 { UInt64(value) << shift }
    private static func clamp(_ v: Int, _ limit: Int) -> Int { max(-limit, min(limit, v)) }

    /// Standing, with these offsets from centre (clamped to each channel's range).
    public static func standing(tilt: Int, throttle: Int = 0, turn: Int = 0, pan: Int = 0,
                                gear: Int = standard, avoid: Int = standard) -> UInt64 {
        var word = field(1000 + clamp(throttle, driveFull), 0)
        word |= field(1000 + clamp(turn, driveFull), 11)
        word |= field(1000 + clamp(pan, panFull), 22)
        word |= field(centre + clamp(tilt, centre), 33)
        word |= field(31, 39)              // roll centred
        word |= field(16, 45)              // the app's default height
        if gear == sport { word |= field(2, 54) }
        word |= field(max(soft, min(standard, gear == sport ? avoid : gear)), 56)
        return word
    }

    /// A jump or flip: the level, stationary word with that move's bits and nothing else.
    static func stunt(_ bits: UInt64, gear: Int) -> UInt64 {
        standing(tilt: level, gear: gear) | bits & (0xF << 50)
    }

    /// The folded word: Pilot's own locked idle shape with everything centred.
    public static let folded: UInt64 = standing(tilt: 0) | 1 << 59 | 1 << 60

    public static func bytes(_ word: UInt64) -> [UInt8] {
        (0..<8).map { UInt8(truncatingIfNeeded: word >> (8 * UInt64($0))) }
    }
}

func median(_ values: [Double]) -> Double {
    let v = values.sorted()
    guard !v.isEmpty else { return 0 }
    return v.count % 2 == 1 ? v[v.count / 2] : (v[v.count / 2 - 1] + v[v.count / 2]) / 2
}

/// Beni's status over the last seconds: whether it supports control now, a level baseline, and the
/// pitch history the picture is placed with. A reading can stop control, never extend it.
public struct BeniWatch {
    public static let pitchLimit = 250.0, rollLimit = 80.0      // tenths of a degree
    public static let takeoverGrace = 2.0
    /// Pulling away and braking at Beni's 3.5 to 5 m/s2 leans it 20 to 27 degrees.
    static let sportPitchLimit = 400.0
    var inSport = false
    static let keep = 12.0

    public private(set) var status = BeniStatus()
    var rows: [(at: Double, pitch: Double?, roll: Double?, speed: Double?)] = []
    var okSince: Double?
    var baseline: (pitch: Double, roll: Double)?
    var takeover: Double?
    /// A jump or flip pitches and rolls Beni: no tilt or lean stop until then. Every other check stays.
    var stuntUntil: Double?

    public init() {}

    /// Call after every status message, with the status as it is now.
    public mutating func observe(_ new: BeniStatus) {
        let robot = new.robotAt != status.robotAt
        status = new
        guard robot, let at = new.robotAt else { return }
        rows.append((at, new.pitchTenths.map(Double.init), new.rollTenths.map(Double.init), new.velocity.map(Double.init)))
        if let first = rows.first, at - first.at > Self.keep + 3 { rows.removeAll { at - $0.at > Self.keep } }
    }

    static func late(_ at: Double?, _ now: Double, _ limit: Double) -> Bool {
        guard let at else { return true }
        return !(0...limit).contains(now - at)
    }

    /// The first reason this status cannot support control.
    public func problem(_ now: Double) -> String? {
        let s = status
        if Self.late(s.robotAt, now, 0.4) { return "Body status missing or late" }
        if Self.late(s.modeAt, now, 0.6) { return "Mode status missing or late" }
        if Self.late(s.powerAt, now, 3.5) { return "Power status missing or late" }
        if s.robotState != BeniStatus.standing { return "Beni is not standing (state \(s.robotState.map(String.init) ?? "?"))" }
        if s.bodyFlags != 0 { return "Body reports a fault" }
        guard s.mode == 1, s.subMode == 0, s.locked == 0, s.paused == 0, (s.egoActive ?? 9) <= 1,
              s.manualSteering == 0 else { return "Beni is not in Camera Manual with separate steering" }
        guard let battery = s.battery, (26...100).contains(battery), s.powerFlags == 0, s.powerBits != nil else {
            return "Battery low, faulty or unknown (charge \(s.battery.map(String.init) ?? "?")%)"
        }
        guard let pitch = s.pitchTenths.map(Double.init), let roll = s.rollTenths.map(Double.init),
              s.velocity != nil else { return "Body attitude or speed unavailable" }
        if let stuntUntil, now < stuntUntil { return nil }
        let level = baseline ?? (0, roll)
        if let takeover, now - takeover >= Self.takeoverGrace, abs(pitch - level.pitch) > (inSport ? Self.sportPitchLimit : Self.pitchLimit) {
            return "Pitch beyond the limit"
        }
        if abs(roll - level.roll) > Self.rollLimit { return "Roll changed" }
        return nil
    }

    /// True once good status has held for 1.5 s: the level baseline is taken then.
    mutating func steady(_ now: Double) -> Bool {
        guard problem(now) == nil else { okSince = nil; return false }
        let since = okSince ?? now
        okSince = since
        let good = rows.filter { $0.at >= since }
        guard now - since >= 1.5, good.count >= 10 else { return false }
        let pitch = median(good.compactMap(\.pitch)), roll = median(good.compactMap(\.roll))
        baseline = (max(-20, min(20, pitch)), roll)
        takeover = now
        return true
    }

    mutating func startAgain() {
        okSince = nil
        baseline = nil
        takeover = nil
        stuntUntil = nil
    }

    /// Body pitch in degrees at a time, between the two nearest readings.
    func pitch(at t: Double) -> Double? {
        let known = rows.compactMap { r in r.pitch.map { (r.at, $0 / 10) } }
        guard let first = known.first, let last = known.last else { return nil }
        if t <= first.0 { return first.1 }
        if t >= last.0 { return last.1 }
        let i = known.firstIndex { $0.0 >= t } ?? known.count - 1
        guard i > 0 else { return known[0].1 }
        let (t0, v0) = known[i - 1], (t1, v1) = known[i]
        return t1 <= t0 ? v1 : v0 + (v1 - v0) * (t - t0) / (t1 - t0)
    }
}

/// Two hands' pushes to the wheels, as the Mac's FPV: mixed first, then the curve on each axis.
public struct BeniDrive {
    public static let dead = 8.0, straight = 0.10
    public static let forwardStart = 200, backStart = 40, turnStart = 25   // counts where Beni starts to move
    public static let riseSeconds = 0.3
    public static let commandAge = 0.15        // s: an older hand reading drives nothing

    public var travelMM = 250.0
    public var curve = 2.0
    /// Set while the gear in use is Sport: forward pushes then follow `BeniSport`.
    var sport = false
    public private(set) var out = (throttle: 0, turn: 0)
    private var last: Double?

    public init() {}

    /// Pushes in millimetres, away positive, to throttle and turn in -1...1.
    public static func mix(_ left: Double, _ right: Double, travel: Double, curve: Double) -> (throttle: Double, turn: Double) {
        func cut(_ v: Double) -> Double { let a = max(0, abs(v) - dead); return v < 0 ? -a : a }
        let l = cut(left), r = cut(right)
        let y = (l + r) / 2
        var x = (l - r) / 2
        if abs(x) < straight * abs(y) { x = 0 }
        let span = max(1, travel - dead)
        func shaped(_ v: Double) -> Double {
            guard v != 0 else { return 0 }
            let size = pow(min(1, abs(v) / span), curve)
            return v < 0 ? -size : size
        }
        return (shaped(y), shaped(x))
    }

    /// -1...1 to counts: past the dead band at once, then evenly to full.
    static func counts(_ value: Double, full: Int, start: Int) -> Int {
        guard value != 0 else { return 0 }
        let size = Int((Double(start) + abs(value) * Double(full - start)).rounded(.toNearestOrEven))
        return value < 0 ? -size : size
    }

    func want(_ left: Int, _ right: Int) -> (Int, Int) {
        let a = Self.mix(Double(left), Double(right), travel: travelMM, curve: curve)
        let start = a.throttle > 0 ? Self.forwardStart : Self.backStart
        let turn = Self.counts(a.turn, full: BeniWord.driveFull, start: Self.turnStart)
        if sport && a.throttle > 0 {
            let forward = BeniSport.counts(pow(a.throttle, 1 / curve), curve: curve)
            return (forward, BeniSport.turn(turn, at: forward))
        }
        return (Self.counts(a.throttle, full: BeniWord.driveFull, start: start), turn)
    }

    public mutating func zero(_ now: Double) {
        out = (0, 0)
        last = now
    }

    /// This heartbeat's wheels. More speed comes over 0.3 s (0.8 s in Sport), less at once, a reversal through zero.
    public mutating func step(_ now: Double, left: Int, right: Int) -> (throttle: Int, turn: Int) {
        let wanted = want(left, right)
        let dt = last.map { max(0, min(0.05, now - $0)) } ?? 0.02
        last = now
        let rise = max(1, Int((Double(BeniWord.driveFull) * dt / (sport ? BeniSport.riseSeconds : Self.riseSeconds)).rounded(.toNearestOrEven)))
        func next(_ w: Int, _ o: Int) -> Int {
            if o != 0 && w != 0 && (w > 0) != (o > 0) { return 0 }
            if w == 0 || abs(w) <= abs(o) { return w }
            let size = min(abs(w), abs(o) + rise)
            return w < 0 ? -size : size
        }
        out = (next(wanted.0, out.throttle), next(wanted.1, out.turn))
        return out
    }
}

/// Beni's head pan (channel 2): about 8 degrees either way, on the measured table.
public struct BeniPan {
    static let table: [(counts: Double, degrees: Double)] = [(0, 0), (20, 3.9), (40, 5), (60, 8)]
    static let slew = 6, step = 2
    static let lag = 0.24, period = 0.020
    public static let range = 8.0

    public private(set) var offset = 0
    private var log: [(at: Double, offset: Int)] = [(0, 0)]
    private var last: Double?

    static func counts(_ angle: Double) -> Int {
        let want = min(abs(angle), range)
        var n = 0.0
        for (a, b) in zip(table, table.dropFirst()) where want <= b.degrees {
            n = a.counts + (b.counts - a.counts) * (want - a.degrees) / (b.degrees - a.degrees)
            break
        }
        let size = min(BeniWord.panFull, step * Int((n / Double(step)).rounded(.toNearestOrEven)))
        return angle < 0 ? -size : size
    }

    static func angle(_ offset: Int) -> Double {
        let a = min(Double(abs(offset)), table[table.count - 1].counts)
        for (p, q) in zip(table, table.dropFirst()) where a <= q.counts {
            let d = p.degrees + (q.degrees - p.degrees) * (a - p.counts) / (q.counts - p.counts)
            return offset < 0 ? -d : d
        }
        return 0
    }

    mutating func towards(_ now: Double, _ want: Int) {
        if let last, now - last < Self.period - 1e-9 { return }
        last = now
        let move = max(-Self.slew, min(Self.slew, want - offset))
        set(now, offset + (abs(move) >= Self.step ? Self.step * (move / Self.step) : want - offset))
    }

    mutating func centre(_ now: Double) { set(now, 0) }

    private mutating func set(_ now: Double, _ new: Int) {
        guard new != offset else { return }
        offset = new
        log.append((now, new))
        if log.count > 400 {
            let start = log[log.count - 300].at, before = log[log.count - 301].offset
            log.removeFirst(log.count - 300)
            log.insert((start, before), at: 0)
        }
    }

    /// The head angle the offsets so far show at a time: first order, 0.24 s.
    func model(_ t: Double) -> Double {
        var angle = 0.0, last = 0.0, goal = 0.0
        for entry in log where entry.at <= t {
            angle = goal + (angle - goal) * exp(-max(0, entry.at - last) / Self.lag)
            last = entry.at
            goal = Self.angle(entry.offset)
        }
        return goal + (angle - goal) * exp(-max(0, t - last) / Self.lag)
    }
}

/// Head pitch to Beni's tilt, head yaw to its head pan and body, hands to its wheels, while Beni stands.
public struct BeniFollow {
    public enum Phase: String, Sendable { case check, center, follow, settle, done }

    static let checkLimit = 12.0, centerSeconds = 3.0, settleSeconds = 1.0
    static let period = 0.020, ramp = 0.060, dither = 1.0
    static let degPerCount = 0.355, engage = 0.5, release = 0.25     // degrees
    static let poseLimit = 0.145, gapLimit = 0.40, frozen = 0.5
    static let lead = 0.2, leadClamp = 8.0, rateWindow = 0.120, rateSpan = 0.020, rateDecay = 0.100
    static let reckonLimit = 0.25, rateLimit = 300.0
    static let steadyTenths = 40.0, steadySeconds = 1.0
    static let gearZero = 0.06          // s of zero wheels before and after a gear change

    public private(set) var phase = Phase.check
    public private(set) var reason: String?
    public internal(set) var tilt = 0
    public internal(set) var wheels = (throttle: 0, turn: 0)
    /// Why the wheels are at zero now ("" while they may turn).
    public internal(set) var hold = "not following"
    /// The gear in the words, and the one chosen (a forward push in Fast drives in Sport).
    public internal(set) var gear = BeniWord.standard
    var baseGear = BeniWord.standard
    /// Forward pushes in Sport, once Beni has reported that gear.
    var fast = false
    var sportCheck = BeniSport.Check.unknown
    /// The gear when a fault ended this follow.
    private(set) var stoppedInSport = false
    var moves = BeniMoves()
    private(set) var samples = BeniSpeedSamples()
    public private(set) var waitingSteady = false
    public var drive = BeniDrive()
    var look = BeniLook()
    var pan: BeniPan { look.pan }
    /// After a tilt or lean stop: Beni must be within 4 degrees of level for a second first.
    var steadyFirst = false

    private var began: Double?, started = 0.0
    private var steadySince: Double?
    var moved: Double?
    private var dithering = false
    private var goal = 0
    private var engaged = false
    private var head: Double?                                        // tenths
    var headAt: Double?
    private var recent: [(at: Double, degrees: Double)] = []
    private var rate = 0.0, rateAt: Double?
    private var yaw: Double?
    var hands: (at: Double, left: Int, right: Int)?
    var armed = false
    var gap = false, lost = false
    private var centrePitch: [Double] = []
    private var lastRow = 0.0
    var zeroSince: Double?                       // the throttle has been zero since
    private var gearPending = false, gearZeroUntil = -Double.infinity
    private var sampledTo = -Double.infinity
    private(set) var levelPitch: Double?

    public init() {}

    static func counts(_ x: Double) -> Int { Int(x < 0 ? -(abs(x) + 0.5).rounded(.down) : (abs(x) + 0.5).rounded(.down)) }

    /// Tilt counts for a head pitch in tenths, up positive, with a small dead band.
    static func target(_ tenths: Double, engaged was: Bool) -> (Int, Bool) {
        let p = tenths / 10
        var on = was
        if on && abs(p) < release { on = false } else if !on && abs(p) >= engage { on = true }
        guard on else { return (BeniWord.level, false) }
        let size = max(0, abs(p) - engage)
        let k = BeniWord.level + counts((p < 0 ? -size : size) / degPerCount)
        return (max(-BeniWord.centre, min(BeniWord.centre, k)), true)
    }

    static func headRate(_ poses: [(at: Double, degrees: Double)]) -> Double? {
        guard poses.count >= 3, let t0 = poses.first?.at, let t1 = poses.last?.at, t1 - t0 >= rateSpan else { return nil }
        let xs = poses.map { $0.at - t0 }, ys = poses.map(\.degrees)
        let mx = xs.reduce(0, +) / Double(xs.count), my = ys.reduce(0, +) / Double(ys.count)
        let den = xs.reduce(0) { $0 + ($1 - mx) * ($1 - mx) }
        guard den > 0 else { return nil }
        let num = zip(xs, ys).reduce(0) { $0 + ($1.0 - mx) * ($1.1 - my) }
        return max(-rateLimit, min(rateLimit, num / den))
    }

    mutating func stop(_ now: Double, _ why: String) {
        guard phase != .settle && phase != .done else { return }
        reason = reason ?? why
        stoppedInSport = gear == BeniWord.sport
        hands = nil
        armed = false
        if phase == .check { phase = .done } else { phase = .settle; started = now; goal = 0 }
    }

    /// One head pose, and the hands' pushes in millimetres while both pinch. Taken at `at`.
    /// `ask`: the Moves panel is open, or one press.
    mutating func pose(at: Double, pitchTenths: Int, yawTenths: Int, push: (left: Int, right: Int)?,
                       ask: BeniMoves.Ask? = nil, now: Double) {
        moves.pose(ask)
        if let push, ask == nil { hands = armed ? (at, push.left, push.right) : nil } else {
            hands = nil
            if phase == .follow { armed = true }          // a pinch held from before never drives
        }
        guard phase != .settle && phase != .done else { return }
        yaw = Double(yawTenths)
        if lost {
            lost = false
            recent = []
            engaged = false
            rate = 0
        }
        head = Double(pitchTenths)
        headAt = at
        recent.removeAll { at - $0.at > Self.rateWindow }
        recent.append((at, Double(pitchTenths) / 10))
        if let fit = Self.headRate(recent) { rate = fit } else if let rateAt {
            rate *= exp(-max(0, at - rateAt) / Self.rateDecay)
        }
        rateAt = at
        if phase == .follow { aim(now) }
    }

    /// The hands let go: the wheels stop on the next heartbeat, whatever else arrives.
    mutating func letGo() { hands = nil }

    private mutating func aim(_ now: Double) {
        guard let head, let headAt else { return }
        let age = min(max(0, now - headAt), Self.poseLimit)
        let ahead = max(-Self.leadClamp, min(Self.leadClamp, rate * min(age + Self.lead, Self.reckonLimit)))
        let tenths = ((head / 10 + ahead) * 10).rounded(.toNearestOrEven)
        (goal, engaged) = Self.target(tenths, engaged: engaged)
    }

    /// One of Beni's pictures: how far it moved against the one before (nil: no measurement).
    mutating func picture(_ now: Double, _ shift: BeniShift?) { look.yaw.add(now, shift) }

    private mutating func steadied(_ now: Double, _ status: BeniStatus) -> Bool {
        guard let p = status.pitchTenths, let r = status.rollTenths,
              abs(Double(p)) <= Self.steadyTenths, abs(Double(r)) <= Self.steadyTenths else {
            steadySince = nil
            return false
        }
        let since = steadySince ?? now
        steadySince = since
        if now - since < Self.steadySeconds { return false }
        steadyFirst = false
        return true
    }

    mutating func tick(_ now: Double, _ watch: inout BeniWatch) {
        if began == nil { began = now }
        let odometer: BeniLook.Odometer = (watch.status.tripMetres, watch.status.sessionMetres)
        if phase == .follow { look.holdBody(now) }
        switch phase {
        case .done: return
        case .check:
            waitingSteady = steadyFirst && !steadied(now, watch.status)
            if waitingSteady { began = now; return }
            if watch.steady(now) {
                phase = .center
                started = now
                moved = now
                lastRow = now
                look.centring(now, odometer)
            } else if now - (began ?? now) > Self.checkLimit {
                stop(now, watch.problem(now) ?? "Beni was not standing and steady")
            }
            return
        case .center, .follow, .settle: break
        }
        if phase == .center {
            for row in watch.rows where row.at > lastRow { if let p = row.pitch { centrePitch.append(p / 10) } }
            lastRow = watch.rows.last?.at ?? lastRow
            levelPitch = centrePitch.isEmpty ? nil : median(centrePitch)
        }
        if let issue = watch.problem(now) { stop(now, issue) } else if phase == .follow {
            let age = now - (headAt ?? started)
            gap = age > Self.poseLimit && age <= Self.gapLimit
            if age > Self.gapLimit { lost = true }
        }
        for row in watch.rows.suffix(5) where row.at > sampledTo {
            if phase == .follow, let v = row.speed { samples.row(row.at, v) }
            sampledTo = row.at
        }
        if phase == .center && now - started >= Self.centerSeconds {
            phase = .follow
            started = now
            engaged = false
            goal = BeniWord.level
            look.following(now, odometer)
        } else if phase == .settle {
            if tilt != 0 { started = now } else if now - started >= Self.settleSeconds { phase = .done }
        }
        if phase == .follow, let doubt = look.check(now, odometer) { stop(now, doubt) }
    }

    /// The word for this moment, or nil while nothing may be sent.
    mutating func request(_ now: Double, _ watch: inout BeniWatch, pictureAt: Double?, radioGap: Bool) -> UInt64? {
        updateMoves(now, &watch, pictureAt: pictureAt, radioGap: radioGap)
        if phase == .check || phase == .done { return nil }
        if phase == .follow && moves.holding(now) {
            park(now, rolling: rolling(now, watch.status))
            return BeniWord.standing(tilt: tilt, pan: pan.offset, gear: gear, avoid: baseGear)
        }
        if phase == .follow, let hands, hands.left != 0 || hands.right != 0,
           !BeniWatch.late(hands.at, now, BeniDrive.commandAge) { look.handsDrove(now) }
        nod(now)
        let seen = headAt.map { (0...Self.poseLimit).contains(now - $0) } ?? false
        look.step(now, head: (yaw ?? 0) / 10, allowed: phase == .follow && !gap && !lost && seen,
                  wheels: gear != BeniWord.sport)           // never a look turn in Sport
        push(now, watch.status, pictureAt: pictureAt, radioGap: radioGap)
        watch.inSport = gear == BeniWord.sport
        let driven = wheels != (0, 0)
        return BeniWord.standing(tilt: tilt, throttle: wheels.throttle, turn: driven ? wheels.turn : look.offset,
                                 pan: pan.offset, gear: gear, avoid: baseGear)
    }

    /// Sport for a forward push in Fast, else the chosen gear. The gear changes only once the
    /// throttle has been zero for 60 ms, and the new gear starts with 60 ms of zero wheels. Beni
    /// brakes in Sport before it leaves it.
    ///
    /// The first time, Beni is asked for Sport at rest and must report it back before a push may use it.
    private mutating func shift(_ now: Double, _ status: BeniStatus, allowed: Bool) {
        gearPending = false
        let resting = drive.out == (0, 0) && zeroSince.map { now - $0 >= Self.gearZero } ?? false
        if case .asking(let since) = sportCheck {
            let answered = (status.modeAt ?? -.infinity) > since && status.speedGear == 2
            if answered { sportCheck = .confirmed }
            else if let reason, reason != BeniPilot.stopped { sportCheck = .refused }     // Beni sat down or faulted
            else if !fast || !allowed { sportCheck = .unknown }
            else if now - since > BeniSport.answerTime { sportCheck = .refused }
            else { gearPending = true; return }
        } else if sportCheck == .unknown, fast, allowed, resting, !rolling(now, status) {
            sportCheck = .asking(since: now)
            gear = BeniWord.sport
            gearPending = true
            return
        }
        var target = baseGear
        if fast, sportCheck == .confirmed, allowed, let hands, !BeniWatch.late(hands.at, now, BeniDrive.commandAge),
           hands.left + hands.right > 0, drive.want(hands.left, hands.right).0 > 0 { target = BeniWord.sport }
        guard target != gear, target != BeniWord.sport || drive.out.throttle == 0 else { return }
        guard drive.out.throttle == 0, let zeroSince, now - zeroSince >= Self.gearZero,
              gear != BeniWord.sport || !rolling(now, status) else {
            gearPending = true                           // wheels at zero until the gear has changed
            return
        }
        gear = target
        gearZeroUntil = now + Self.gearZero
    }

    /// Still coasting from a Sport push. Never holds the gear for more than 3 s of zero wheels.
    private func rolling(_ now: Double, _ status: BeniStatus) -> Bool {
        guard let v = status.velocity, let zeroSince, now - zeroSince < BeniSport.brakeTime else { return false }
        return abs(v) > BeniSport.slow
    }

    private mutating func nod(_ now: Double) {
        if phase == .follow && gap { return }             // a late pose holds the request
        let holding = phase == .center || phase == .follow
        let tracking = phase == .follow && !lost
        if tracking && headAt != nil { aim(now) }
        let base = phase == .follow ? goal : phase == .center ? BeniWord.level : 0
        if !holding { dithering = false }
        func want() -> Int { base + (dithering ? (base > -BeniWord.centre ? -1 : 1) : 0) }
        // Beni's own movement resumes about 2 s after the request last changed: keep it moving.
        if holding && tilt == want(), let moved, now - moved >= Self.dither { dithering.toggle() }
        let to = want()
        guard tilt != to else { return }
        let wait = moved.map { now - $0 } ?? .infinity
        if tracking {
            guard wait >= Self.period - 1e-9 else { return }
            tilt += max(-16, min(16, to - tilt))
        } else {
            guard wait >= Self.ramp else { return }
            tilt += to > tilt ? 1 : -1
        }
        moved = now
    }

    private mutating func push(_ now: Double, _ status: BeniStatus, pictureAt: Double?, radioGap: Bool) {
        hold = ""
        if phase != .follow { hold = "not following" }
        else if lost || gap { hold = "head tracking" }
        else if radioGap { hold = "radio gap" }
        else if BeniWatch.late(pictureAt, now, Self.frozen) { hold = "picture frozen" }
        else if hands == nil { hold = "hands released" }
        else if BeniWatch.late(hands?.at, now, BeniDrive.commandAge) { hold = "hands late" }
        shift(now, status, allowed: phase == .follow && reason == nil && !lost && !gap)
        if hold.isEmpty && (gearPending || now < gearZeroUntil) { hold = "gear change" }
        drive.sport = gear == BeniWord.sport
        if hold.isEmpty, let hands {
            wheels = drive.step(now, left: hands.left, right: hands.right)
        } else {
            drive.zero(now)
            wheels = (0, 0)
        }
        if wheels.throttle != 0 { zeroSince = nil } else if zeroSince == nil { zeroSince = now }
        samples.command(now, wheels.throttle, wheels.turn, gear)
    }
}

/// One stand or sit. Beni folds when bit 59 goes 0 to 1 and stands when it goes 1 to 0, and it
/// remembers the last value, so the first words match where Beni is and only one edge is ever
/// sent. Any problem ends in the folded word, the safe direction.
public struct BeniPosture {
    public enum Goal: Sendable { case stand, sit }
    public enum Phase: String, Sendable { case check, baseline, move, after, hold, end, abort, done }

    static let checkLimit = 12.0, steady = 1.5, countdown = 3.0, baseline = 0.5
    static let sitDone = 1.0, sitTimeout = 15.0, sitAfter = 1.0, sitAbort = 3.0
    static let standDone = 1.5, standTimeout = 20.0, standHold = 2.0, standAbort = 5.0
    static let rollDone = 80, sitBattery: UInt32 = 26, standBattery: UInt32 = 30

    public let goal: Goal
    public private(set) var phase = Phase.check
    public private(set) var reason: String?
    public private(set) var complete = false
    /// Whole seconds before Beni starts to stand, during the countdown.
    public private(set) var secondsLeft: Int?
    private var began: Double?, started = 0.0
    private var okSince: Double?
    private var tilt = 0
    private var moved: Double?
    private var dithering = false

    public init(_ goal: Goal) { self.goal = goal }

    static func fault(_ s: BeniStatus) -> String? {
        if s.bodyFlags != 0 { return "Body reports a fault (\(s.bodyFlags.map(String.init) ?? "?"))" }
        if s.powerFlags != 0 || s.powerBits == nil { return "Power reports a fault or is unknown" }
        return nil
    }

    static func stale(_ s: BeniStatus, _ now: Double) -> String? {
        if BeniWatch.late(s.robotAt, now, 0.5) { return "Body status missing or late" }
        if BeniWatch.late(s.modeAt, now, 1.0) { return "Mode status missing or late" }
        if BeniWatch.late(s.powerAt, now, 3.5) { return "Power status missing or late" }
        return nil
    }

    func starting(_ s: BeniStatus, _ now: Double) -> String? {
        if let issue = Self.stale(s, now) ?? Self.fault(s) { return issue }
        let soc = s.battery ?? 0, need = goal == .sit ? Self.sitBattery : Self.standBattery
        if soc < need || soc > 100 { return "Battery \(soc)% (needs \(need)%)" }
        switch goal {
        case .sit:
            if s.robotState != BeniStatus.standing || s.locked != 0 { return "Beni is not standing" }
        case .stand:
            if !s.isFolded { return "Beni is not folded" }
            if (s.powerBits ?? 0) & 2 != 0 { return "Beni is charging. Unplug the cable first" }
        }
        return nil
    }

    func reached(_ s: BeniStatus) -> Bool {
        if goal == .sit { return s.isFolded }
        guard s.robotState == BeniStatus.standing, let roll = s.rollTenths else { return false }
        return abs(Int(roll)) <= Self.rollDone
    }

    public mutating func stop(_ now: Double, _ why: String) {
        guard phase != .done else { return }
        reason = reason ?? why
        if phase == .check { phase = .done } else if phase != .abort { phase = .abort; started = now }
    }

    mutating func tick(_ now: Double, _ s: BeniStatus) {
        if began == nil { began = now; started = now }
        if phase == .done { return }
        if phase == .abort {
            if now - started >= (goal == .sit ? Self.sitAbort : Self.standAbort) { phase = .done }
            return
        }
        if phase == .check {
            if let issue = starting(s, now) {
                okSince = nil
                secondsLeft = nil
                if now - (began ?? now) > Self.checkLimit { stop(now, issue) }
                return
            }
            let since = okSince ?? now
            okSince = since
            let wait = Self.steady + (goal == .stand ? Self.countdown : 0)
            if goal == .stand && now - since >= Self.steady { secondsLeft = Int((wait - (now - since)).rounded(.up)) }
            if now - since >= wait { phase = .baseline; started = now; secondsLeft = nil }
            return
        }
        if let issue = Self.stale(s, now) ?? Self.fault(s) { return stop(now, issue) }
        switch phase {
        case .baseline where now - started >= Self.baseline:
            phase = .move
            started = now
            okSince = nil
        case .move:
            if reached(s) {
                let since = okSince ?? now
                okSince = since
                if now - since >= (goal == .sit ? Self.sitDone : Self.standDone) {
                    phase = goal == .sit ? .after : .hold
                    started = now
                    moved = now
                }
            } else {
                okSince = nil
                let timeout = goal == .sit ? Self.sitTimeout : Self.standTimeout
                if now - started >= timeout {
                    stop(now, "\(goal == .sit ? "Fold" : "Stand") not confirmed within \(Int(timeout)) s")
                }
            }
        case .after where now - started >= Self.sitAfter:
            phase = .done
            complete = true
        case .hold:
            if s.robotState != BeniStatus.standing { stop(now, "Beni stopped standing") }
            else if now - started >= Self.standHold { phase = .end; started = now }
        case .end:
            if tilt != 0 { started = now } else if now - started >= BeniFollow.settleSeconds {
                phase = .done
                complete = true
            }
        default: break
        }
    }

    mutating func request(_ now: Double) -> UInt64? {
        switch phase {
        case .check, .done: return nil
        case .abort, .after: return BeniWord.folded
        case .baseline: return goal == .sit ? BeniWord.standing(tilt: 0) : BeniWord.folded
        case .move: return goal == .sit ? BeniWord.folded : BeniWord.standing(tilt: 0)
        case .hold, .end: break
        }
        let holding = phase == .hold
        let base = holding ? BeniWord.level : 0
        if !holding { dithering = false }
        var want = base - (dithering ? 1 : 0)
        let wait = moved.map { now - $0 } ?? .infinity
        if holding && tilt == want && wait >= BeniFollow.dither {
            dithering.toggle()
            want = base - (dithering ? 1 : 0)
            moved = now
        }
        if tilt != want && (moved.map { now - $0 } ?? .infinity) >= BeniFollow.ramp {
            tilt += want > tilt ? 1 : -1
            moved = now
        }
        return BeniWord.standing(tilt: tilt)
    }
}

/// The whole run: what the Mac's supervisor did between Begin and Stop. One of these lives as long
/// as the app is connected (or reconnecting) to Beni; `tick` returns the word to send, at 50 Hz.
public struct BeniPilot {
    public enum State: String, Sendable {
        case looking                    // connected, nothing sent
        case sitting                    // begun, but Beni is folded: waits for Stand
        case checking, running, paused, standingUp, sittingDown, stopping
    }

    static let retry = 2.0, stopped = "Stopped"
    static let gapLimit = 0.06          // s a hole in Beni's packets may last before the wheels stop

    public private(set) var watch = BeniWatch()
    public private(set) var follow: BeniFollow?
    public private(set) var posture: BeniPosture?
    public private(set) var wanted = false
    public private(set) var lastStop = ""
    public private(set) var word: UInt64?
    public private(set) var wordsSent = 0
    public var travelMM = 250.0
    public var curve = 2.0
    /// The everyday word: obstacle avoidance off (`soft`) or on (`standard`), both in Beni's slow gear.
    /// Sport is refused here: turning in place was never measured in it. Fast is the way to it.
    public private(set) var baseGear = BeniWord.standard
    public var fast = true
    /// Why Fast gives nothing this run ("refused" or "fault"), or "".
    public private(set) var fastOff = ""
    /// What has been measured, and Beni's own top-speed setting once read. The owner of the pilot
    /// keeps `speeds` between runs.
    public var speeds = BeniSpeedStore()
    public var cap: Double?
    /// Whether Beni has reported its sport gear on this link. A refusal lasts until the app connects afresh.
    public internal(set) var sportCheck = BeniSport.Check.unknown
    private var cooldowns = (motion: -Double.infinity, horn: -Double.infinity)
    private var pendingEvents: [BeniMoves.Event] = []
    private var next: BeniPosture.Goal?
    private var retryAt = 0.0
    private var nextFrame = 0.0
    private var gapSince: Double?

    public init() {}

    // ---- from the person -----------------------------------------------------------------

    public mutating func begin() {
        wanted = true
        lastStop = ""
    }

    /// Stop, or the app is leaving: wheels to zero now, level, then quiet. A stand or sit under
    /// way ends in the folded word.
    public mutating func finish(_ now: Double) {
        wanted = false
        next = nil
        follow?.stop(now, Self.stopped)
        posture?.stop(now, Self.stopped)
    }

    public mutating func stand(_ now: Double) { move(.stand, now) }
    public mutating func sit(_ now: Double) { move(.sit, now) }

    private mutating func move(_ goal: BeniPosture.Goal, _ now: Double) {
        if let p = posture {                                 // Sit cancels a stand; else one at a time
            if p.goal == .stand && goal == .sit { posture?.stop(now, "Cancelled") }
            return
        }
        if (goal == .stand ? watch.status.isStanding : watch.status.isFolded) { return }   // already there
        next = goal
        follow?.stop(now, goal == .sit ? "Sit" : "Stand")
    }

    public mutating func pose(at: Double, pitchTenths: Int, yawTenths: Int, push: (left: Int, right: Int)?,
                              ask: BeniMoves.Ask? = nil, now: Double) {
        follow?.pose(at: at, pitchTenths: pitchTenths, yawTenths: yawTenths, push: push, ask: ask, now: now)
    }

    /// False when refused: never while the wheels turn or a move holds Beni, and never Sport.
    @discardableResult
    public mutating func choose(gear: Int, _ now: Double) -> Bool {
        guard gear == BeniWord.soft || gear == BeniWord.standard else { return false }
        if gear == baseGear { return true }
        if let f = follow, f.wheels != (0, 0) || f.moves.holding(now) { return false }
        baseGear = gear
        return true
    }

    /// Replies and status for the Moves panel, and lines for the run log, since the last call.
    public mutating func takeEvents() -> [BeniMoves.Event] {
        let out = pendingEvents + (follow?.moves.takeEvents() ?? [])
        pendingEvents = []
        return out
    }

    /// Beni's answer about its sport gear, logged once.
    private mutating func heard(_ new: BeniSport.Check) {
        guard new != sportCheck else { return }
        sportCheck = new
        if new == .confirmed { pendingEvents.append(.note("Beni reports its sport gear")) }
        if new == .refused {
            fastOff = "refused"
            pendingEvents.append(.note("Fast off: Beni did not report its sport gear (reports \(watch.status.speedGear.map(String.init) ?? "nothing"))"))
        }
    }

    /// Files what a finished follow measured. The next one drives by it.
    private mutating func file(_ f: BeniFollow) {
        cooldowns = (f.moves.motionUntil, f.moves.hornUntil)
        var ended = f
        pendingEvents += ended.moves.takeEvents()
        if let why = f.reason, f.stoppedInSport, why.hasPrefix("Pitch") || why.hasPrefix("Roll") {
            fastOff = "fault"
            pendingEvents.append(.note("Fast off for this run: \(why) in Sport"))
        }
        guard !f.samples.got.isEmpty else { return }
        speeds.add(f.samples, cap: cap)
    }

    public mutating func letGo() { follow?.letGo() }

    /// Call for every picture from Beni as it is decoded, before `camera(at:)`.
    public mutating func picture(_ now: Double, shift: BeniShift?) { follow?.picture(now, shift) }

    /// Head look is leaving Beni's body alone for a moment: the measured turn was in doubt.
    public func lookPaused(_ now: Double) -> Bool { follow?.look.paused(now) ?? false }

    /// Following with the wheels at zero, no move running and Beni not rolling.
    public var atRest: Bool {
        guard let f = follow, f.phase == .follow, f.reason == nil, f.wheels == (0, 0), f.moves.active == nil,
              let v = watch.status.velocity else { return false }
        return abs(v) < 5
    }

    // ---- from Beni -----------------------------------------------------------------------

    public mutating func observe(_ status: BeniStatus) { watch.observe(status) }

    /// The session with Beni ended: nothing can be sent. A begun run carries on when it is back.
    public mutating func linkLost() {
        if posture != nil { lastStop = "The link to Beni was lost" }
        if let f = follow { file(f) }
        follow = nil
        if sportCheck != .refused { sportCheck = .unknown }
        posture = nil
        next = nil
        watch = BeniWatch()
        word = nil
        gapSince = nil
    }

    // ---- the loop ------------------------------------------------------------------------

    /// Nothing is being sent and nothing is left to finish.
    public var quiet: Bool { follow == nil && posture == nil && next == nil }

    public mutating func tick(_ now: Double, pictureAt: Double?, held: Bool) -> [UInt8]? {
        gapSince = held ? gapSince ?? now : nil
        advance(now)
        if posture != nil {
            posture?.tick(now, watch.status)
            word = posture?.request(now)
        } else if follow != nil {
            follow?.drive.travelMM = travelMM
            follow?.drive.curve = curve
            follow?.sportCheck = sportCheck
            follow?.fast = fast && fastOff.isEmpty
            follow?.baseGear = baseGear
            follow?.tick(now, &watch)
            word = follow?.request(now, &watch, pictureAt: pictureAt,
                                   radioGap: gapSince.map { now - $0 > Self.gapLimit } ?? false)
            heard(follow?.sportCheck ?? .unknown)
        } else {
            word = nil
        }
        guard let word, now >= nextFrame - 1e-6 else { return nil }
        // A true 50 Hz grid; after a longer gap it restarts from now, never a burst to catch up.
        let late = now - nextFrame
        nextFrame = late >= BeniFollow.period ? now + BeniFollow.period : nextFrame + BeniFollow.period
        wordsSent += 1
        // A stunt's bits go out once per heartbeat sent, never in a word that was not.
        if let bits = follow?.moves.takeStunt(), let gear = follow?.gear {
            self.word = BeniWord.stunt(bits, gear: gear)
            return BeniWord.bytes(BeniWord.stunt(bits, gear: gear))
        }
        return BeniWord.bytes(word)
    }

    private mutating func advance(_ now: Double) {
        if let p = posture, p.phase == .done {
            lastStop = p.complete ? "" : p.reason ?? ""
            posture = nil
            retryAt = now
        }
        if let f = follow, f.phase == .done {
            let why = f.reason ?? ""
            file(f)
            follow = nil
            if wanted && next == nil {
                let paused = why == Self.stopped                // the app was away: carry on at once
                lastStop = paused ? "" : why
                retryAt = paused ? now : now + Self.retry
            }
        }
        if let f = follow, f.phase == .check, watch.status.isFolded { file(f); follow = nil }   // sat down: wait for Stand
        guard posture == nil, follow == nil else { return }
        if let goal = next {
            next = nil
            lastStop = ""
            posture = BeniPosture(goal)
            return
        }
        guard wanted, now >= retryAt, watch.status.robotState != nil, watch.status.modeAt != nil,
              !watch.status.isFolded else { return }
        watch.startAgain()
        watch.inSport = false
        var f = BeniFollow()
        f.gear = baseGear
        f.moves = BeniMoves(motionUntil: cooldowns.motion, hornUntil: cooldowns.horn)
        f.steadyFirst = lastStop.hasPrefix("Pitch") || lastStop.hasPrefix("Roll")
        follow = f
    }

    // ---- for the view --------------------------------------------------------------------

    public var state: State {
        if let next { return next == .stand ? .standingUp : .sittingDown }
        if let posture { return posture.goal == .stand && posture.phase != .abort ? .standingUp : .sittingDown }
        if let follow {
            switch follow.phase {
            case .follow: return .running
            case .check, .center: return .checking
            case .settle, .done: return wanted ? .paused : .stopping
            }
        }
        if !wanted { return .looking }
        if watch.status.isFolded { return .sitting }
        return lastStop.isEmpty ? .checking : .paused
    }

    /// One line for the person: what Beni is doing, or why it is not.
    public var detail: String {
        switch state {
        case .looking: return lastStop
        case .sitting: return lastStop.isEmpty ? "Beni is sitting. Tap Stand to carry on." : "\(lastStop). Tap Stand to try again."
        case .running: return ""
        case .checking:
            if follow?.waitingSteady == true { return "Waiting for Beni to steady" }
            return follow?.phase == .center ? "Holding Beni level" : "Reading Beni's status"
        case .paused: return "Driving stopped: \(follow?.reason ?? lastStop)"
        case .standingUp:
            if let n = posture?.secondsLeft { return "Beni stands up in \(n)… keep 1 m clear. Sit cancels." }
            return posture?.phase == .check ? "Checking Beni before it stands" : "Beni is standing up. Keep 1 m clear."
        case .sittingDown: return "Beni is sitting down"
        case .stopping: return "Returning Beni to level"
        }
    }

    /// Where the camera pointed when a picture that arrived at `t` was taken, in hundredths of a
    /// degree: up from Beni's own pitch against its level pose, right as measured from the
    /// pictures. The picture is 0.21 s behind Beni's status (measured on the Mac).
    public func camera(at t: Double) -> (up: Int, yaw: Int) {
        let seen = t - 0.21
        let turned = follow.map { $0.phase == .check ? 0 : $0.look.yaw.value } ?? 0
        let yaw = Int((max(-180, min(180, turned)) * 100).rounded(.toNearestOrEven))
        guard let level = follow?.levelPitch, let pitch = watch.pitch(at: seen) else { return (0, yaw) }
        let up = -((pitch - level) * 100).rounded(.toNearestOrEven)
        return (Int(max(-9000, min(9000, up))), yaw)
    }
}
