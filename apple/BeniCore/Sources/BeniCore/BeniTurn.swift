import Foundation

// Turning Beni's body from the head, without the Mac. Beni reports no usable heading of its own,
// so the turn is measured from its pictures: each picture's shift against the one before, added up.
// A port of the Mac's standing_look (TurnControl), standing_combo (BodyWheels, ComboControl) and
// standing_fpv (DriveLook); BeniPilotTests replays runs recorded from that Python.

/// How far one picture moved against the one before, in pixels at 384x288 (right and down
/// positive), and how well the two matched (0...1).
public struct BeniShift: Equatable, Sendable {
    public var dx: Double, dy: Double, expand: Double, quality: Double

    public init(dx: Double, dy: Double = 0, expand: Double = 0, quality: Double) {
        self.dx = dx
        self.dy = dy
        self.expand = expand
        self.quality = quality
    }
}

/// Where the camera points, from the pictures, right positive. A missing or poor match holds the
/// angle, so one picture's motion is lost.
public struct BeniYaw {
    static let pixelsPerDegree = 3.724, qualityLimit = 0.3, blindAfter = 0.3, rateSpan = 0.15

    var value = 0.0
    private(set) var lastGood: Double?
    private var series: [(at: Double, value: Double)] = []

    mutating func add(_ t: Double, _ shift: BeniShift?) {
        guard let shift, shift.quality >= Self.qualityLimit, abs(shift.dx) <= 96 else { return }
        value -= shift.dx / Self.pixelsPerDegree          // the picture moving left: turning right
        lastGood = t
        series.append((t, value))
        if series.count > 240 { series.removeFirst(120) }
    }

    mutating func reset(_ now: Double) {
        value = 0
        series = lastGood == nil ? [] : [(now, 0)]
    }

    func blind(_ now: Double) -> Bool { lastGood.map { now - $0 > Self.blindAfter } ?? true }

    /// Degrees a second over the newest 0.15 s of pictures.
    var rate: Double? {
        guard let newest = series.last,
              let old = series.dropLast().last(where: { newest.at - $0.at >= Self.rateSpan }) else { return nil }
        return (newest.value - old.value) / (newest.at - old.at)
    }
}

/// How fast Beni turns on the spot for a turn request (channel 1), as measured on the Mac.
public struct BeniTurnRate {
    var dead: Int, lowest: Int, highest: Int, slew: Int
    var delay: Double                                     // s from a request to the turn
    var curve: [(counts: Double, rate: Double)]           // degrees a second
    static let step = 10

    init(dead: Int, lowest: Int, highest: Int, slew: Int, delay: Double, curve: [(Double, Double)]) {
        self.dead = dead
        self.lowest = Self.step * ((lowest + Self.step - 1) / Self.step)
        self.highest = Self.step * (highest / Self.step)
        self.slew = slew
        self.delay = delay
        self.curve = [(Double(dead), 0)] + curve.map { (counts: $0.0, rate: $0.1) }
    }

    func rate(_ offset: Int) -> Double {
        let a = Double(min(abs(offset), highest))
        guard offset != 0, a > curve[0].counts else { return 0 }
        var size = curve[curve.count - 1].rate
        for (p, q) in zip(curve, curve.dropFirst()) where a <= q.counts {
            size = p.rate + (q.rate - p.rate) * (a - p.counts) / max(q.counts - p.counts, 1e-9)
            break
        }
        return offset < 0 ? -size : size
    }

    func counts(_ rate: Double) -> Int {
        guard rate != 0 else { return 0 }
        let want = abs(rate)
        var c = curve[curve.count - 1].counts
        for (p, q) in zip(curve, curve.dropFirst()) where want <= q.rate {
            c = p.counts + (q.counts - p.counts) * (want - p.rate) / max(q.rate - p.rate, 1e-9)
            break
        }
        let size = max(lowest, min(highest, Self.step * Int((c / Double(Self.step)).rounded(.toNearestOrEven))))
        return rate < 0 ? -size : size
    }

    /// One Beni in Standard gear, as measured: about 30 degrees a second at most.
    public static let measured = BeniTurnRate(
        dead: 25, lowest: 40, highest: 400, slew: 27, delay: 0.243,
        curve: [(40, 3.2), (80, 7.9), (120, 12.3), (160, 15.9), (200, 28), (280, 29.9), (400, 29.9)])
}

/// Head yaw to Beni: the head pan covers the quick, small part (about 8 degrees), the wheels turn
/// the body so the pan comes back to centre. While the hands drive, and 0.8 s after, the body's
/// heading is held as it is, so letting go never turns Beni back.
public struct BeniLook {
    static let kp = 4.0, rateMax = 30.0
    static let startDegrees = 6.0, stopDegrees = 1.0      // 3/4 of the pan's range
    static let trimDegrees = 2.0, trimAfter = 1.0
    static let smooth = 0.2, ffSpan = 0.1, ffStill = 5.0
    static let headLimit = 60.0
    static let pictureAge = 0.21                          // s a picture is behind its arrival
    static let handAfter = 0.8, pause = 1.5
    static let cameraLimit = 90.0
    static let lateRate = 5.0, lateAt = 0.8, lateConfirm = 0.5, lateWait = 3.0
    static let panSpan = 0.25, panBusy = 4.0
    static let travelled = 0.05, still = 0.5, fresh = 0.3

    var cal: BeniTurnRate
    var pan = BeniPan()
    var yaw = BeniYaw()
    /// The turn request (channel 1), only while the hands are not driving.
    private(set) var offset = 0
    /// Why head look last left the body alone, and until when.
    private(set) var pausedUntil: Double?
    private(set) var pauseReason = ""

    private var log: [(at: Double, offset: Int)] = [(0, 0)]
    private var turning = false, last: Double?
    private var smoothed: (at: Double, value: Double)?
    private var targets: [(at: Double, value: Double)] = []
    private var quietSince: Double?
    private var centredAt: Double?
    private var body = 0.0                                // the last estimate from a good picture
    private var handUntil: Double?, held: Double?
    private var centreAt: Double?, centreOdometer: Odometer?, rocking = 0.0
    private var episode: (at: Double, body: Double, odometer: Odometer, farthest: Double)?
    private var lateChecked: Double?, lateSuspect: (centred: Double, due: Double)?

    typealias Odometer = (trip: Double?, session: Double?)

    init(_ cal: BeniTurnRate = .measured) { self.cal = cal }

    static func rise(_ a: Odometer?, _ b: Odometer) -> Double? {
        guard let a else { return nil }
        var all: [Double] = []
        if let x = a.trip, let y = b.trip { all.append(y - x) }
        if let x = a.session, let y = b.session { all.append(y - x) }
        return all.max()
    }

    func handing(_ now: Double) -> Bool { handUntil.map { now < $0 } ?? false }
    func paused(_ now: Double) -> Bool { pausedUntil.map { now < $0 } ?? false }

    // ---- phases --------------------------------------------------------------------------

    mutating func centring(_ now: Double, _ odometer: Odometer) {
        yaw.reset(now)
        body = 0
        centreAt = now
        centreOdometer = odometer
    }

    mutating func following(_ now: Double, _ odometer: Odometer) {
        guard let centreAt, let rise = Self.rise(centreOdometer, odometer) else { return }
        rocking = max(0, rise) / max(now - centreAt, 1e-9)
    }

    /// The hands own the wheels: the body's heading stays what it was when they took over.
    mutating func holdBody(_ now: Double) {
        guard handing(now) else { held = nil; return }
        let shown = pan.model(now)
        let was = held ?? yaw.value - shown
        held = was
        yaw.value = was + shown
    }

    mutating func handsDrove(_ now: Double) { handUntil = now + Self.handAfter }

    // ---- the turn ------------------------------------------------------------------------

    /// Degrees asked for between two times that Beni may not have shown yet.
    private func pending(_ since: Double, _ now: Double) -> Double {
        var total = 0.0, end = now
        for entry in log.reversed() {
            let start = max(entry.at, since)
            if end > start { total += cal.rate(entry.offset) * (end - start) }
            if entry.at <= since { break }
            end = entry.at
        }
        return total
    }

    /// Where Beni's body points once every turn asked for has happened. Without a good picture the
    /// last one stands (the pan alone must not look like a turn of the body).
    private mutating func estimate(_ now: Double) -> Double {
        guard !yaw.blind(now), let good = yaw.lastGood else { return body }
        let seen = good - Self.pictureAge
        body = yaw.value - pan.model(seen) + pending(seen - cal.delay, now)
        return body
    }

    private mutating func set(_ now: Double, _ new: Int) {
        guard new != offset else { return }
        if new == 0 { centredAt = now }
        offset = new
        log.append((now, new))
        if log.count > 400 { log.removeFirst(200) }       // the model looks back under a second
    }

    private mutating func centre(_ now: Double) {
        turning = false
        set(now, 0)
    }

    /// One heartbeat: head yaw in degrees, right positive. The wheels turn only while `wheels`.
    mutating func step(_ now: Double, head: Double, allowed: Bool, wheels: Bool) {
        let target = max(-Self.headLimit, min(Self.headLimit, head))
        let enabled = wheels && !handing(now) && !paused(now)
        if let s = smoothed, enabled && allowed {
            smoothed = (now, s.value + (target - s.value) * (1 - exp(-max(0, now - s.at) / Self.smooth)))
        } else { smoothed = (now, target) }
        turn(now, smoothed?.value ?? target, allowed: enabled && allowed)
        let ahead = target - estimate(now)
        pan.towards(now, allowed ? BeniPan.counts(ahead) : 0)
    }

    /// Moves own the look: no turn of the body, and the head pan where the move wants it.
    mutating func stationary(_ now: Double, pan want: Int) {
        centre(now)
        pan.towards(now, want)
    }

    private mutating func turn(_ now: Double, _ target: Double, allowed: Bool) {
        guard allowed, !yaw.blind(now) else { return centre(now) }
        let error = target - estimate(now)
        targets.append((now, target))
        while targets.count > 2 && now - targets[1].at >= Self.ffSpan { targets.removeFirst() }
        let first = targets[0]
        let ff = now - first.at >= Self.ffSpan / 2 ? (target - first.value) / (now - first.at) : 0
        quietSince = abs(error) > Self.trimDegrees && abs(ff) < Self.ffStill ? quietSince ?? now : nil
        let trim = quietSince.map { now - $0 >= Self.trimAfter } ?? false
        if !turning && (abs(error) > Self.startDegrees || trim) { turning = true }
        else if turning && abs(error) < Self.stopDegrees && abs(ff) < Self.ffStill { turning = false }
        guard turning else { return centre(now) }
        if let last, now - last < BeniPan.period - 1e-9 { return }
        last = now
        // The lowest rate, growing with the error, plus the head's own rate when it helps.
        let size = cal.rate(cal.lowest) + Self.kp * max(0, abs(error) - Self.startDegrees * 0.5)
        let wanted = (error < 0 ? -size : size) + (ff * error >= 0 ? ff : 0)
        let want = cal.counts(max(-Self.rateMax, min(Self.rateMax, wanted)))
        if offset != 0 && want != 0 && (want > 0) != (offset > 0) {
            if abs(error) < Self.startDegrees { return centre(now) }     // a small overshoot: stop
            return set(now, 0)                                           // a reversal goes through zero
        }
        if want == 0 || abs(want) <= abs(offset) { return set(now, want) }
        var next = min(abs(want), max(abs(offset) + cal.slew, cal.lowest))
        next = BeniTurnRate.step * (next / BeniTurnRate.step)
        set(now, want < 0 ? -next : next)
    }

    // ---- doubts --------------------------------------------------------------------------

    private mutating func leaveBodyAlone(_ now: Double, _ why: String) {
        pauseReason = why
        pausedUntil = now + Self.pause
        episode = nil
        lateSuspect = nil
        lateChecked = centredAt
        centre(now)
        pan.centre(now)
    }

    /// Checks the measured turn against what was asked. A doubt leaves the body alone for 1.5 s;
    /// only a camera beyond 90 degrees from the start is returned, and ends the follow.
    mutating func check(_ now: Double, _ odometer: Odometer) -> String? {
        if handing(now) || paused(now) {
            episode = nil
            lateSuspect = nil
            lateChecked = centredAt
            return nil
        }
        if abs(yaw.value) > Self.cameraLimit {
            centre(now)
            pan.centre(now)
            return "Camera turned beyond 90 degrees"
        }
        let body = yaw.value - pan.model(now)
        if offset != 0 && episode == nil { episode = (now, body, odometer, 0) }
        if let centred = centredAt, lateChecked != centred, offset == 0,
           now - centred >= (lateSuspect?.due ?? Self.lateAt) {
            let seen = now - Self.pictureAge
            let shown = (pan.model(seen) - pan.model(seen - Self.panSpan)) / Self.panSpan
            let moving = (pan.model(now) - pan.model(now - Self.panSpan)) / Self.panSpan
            let busy = max(abs(shown), abs(moving)) > Self.panBusy && now - centred < Self.lateWait
            var rate = yaw.blind(now) ? nil : yaw.rate
            if busy { rate = nil } else { lateChecked = centred }
            if let r = rate.map({ $0 - shown }), abs(r) > Self.lateRate {
                if lateSuspect?.centred != centred {
                    // One reading can be a coast or a poor match; a real runaway still turns later.
                    lateSuspect = (centred, now - centred + Self.lateConfirm)
                    lateChecked = nil
                    return nil
                }
                leaveBodyAlone(now, "Still turning after centring")
                return nil
            }
            lateSuspect = nil
        }
        guard var e = episode else { return nil }
        if offset == 0, let centredAt, now - centredAt > Self.lateAt {
            episode = nil
            return nil
        }
        guard let good = yaw.lastGood, now - good < Self.fresh else { return nil }
        e.farthest = max(e.farthest, abs(body - e.body))
        episode = e
        if let rise = Self.rise(e.odometer, odometer), rise > Self.travelled + rocking * (now - e.at),
           e.farthest < Self.still {
            leaveBodyAlone(now, "Beni moved instead of turning")
        }
        return nil
    }
}
