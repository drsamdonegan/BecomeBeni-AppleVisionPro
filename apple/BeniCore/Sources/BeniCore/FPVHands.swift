import Foundation
import simd

/// BecomeBeni's two-hand drive, from two sources per hand, so pinches are recognised reliably:
///
/// - ARKit hand tracking: the hand's position (wrist to middle-knuckle midpoint) and the
///   thumb-to-index gap. Contact is on at a gap of 18 mm or less and off once the gap has been
///   22 mm or more for 100 ms. The home practice run of 21 December measured real pinches at 4 to
///   19 mm and relaxed hands at 22 to 40 mm, which the old 25/45 mm kept "held", so Beni would
///   have crept forward. An untracked or stale hand keeps its last state for 300 ms.
/// - Apple's own pinch (SpatialEventGesture), by chirality. It counts only while that hand's gap
///   is under 60 mm when the hand is tracked.
///
/// A hand is held while either source says so. Drive engages when both hands are held and each
/// hold began after FPV went live; the origins are the hand positions and the level head-forward
/// axis at that moment. Each hand's stick is its travel along that axis, in millimetres. A hold that
/// drops for under 300 ms and returns resumes with the same origins (the last values are kept for
/// 150 ms, then ramp to zero); at 300 ms the drive is released ("drive0" to the Mac).
public struct FPVHands: Equatable, Sendable {
    public enum Side: Int, CaseIterable, Sendable { case left = 0, right = 1 }

    public static let contactOn: Float = 0.018
    public static let contactOff: Float = 0.022
    public static let offFor = 0.10
    public static let stale = 0.30
    public static let systemGap: Float = 0.060
    public static let dropHold = 0.15
    public static let dropRelease = 0.30
    public static let limitMM = 999

    public struct Hand: Equatable, Sendable {
        public var position: SIMD3<Float>?
        public var gap: Float?
        public var seen: Double?            // last tracked reading
        public var contact = false
        public var farSince: Double?
        public var system = false           // Apple's pinch is active for this hand
        public var heldSince: Double?
        public var lastSource = "none"      // what held it last: contact, system or both
        public var held: Bool { heldSince != nil }

        public func fresh(_ now: Double) -> Bool {
            guard let seen else { return false }
            return now - seen <= FPVHands.stale
        }

        public func trackingAgeMS(_ now: Double) -> Int {
            guard let seen else { return -1 }
            return Int(((now - seen) * 1000).rounded())
        }

        public var gapMM: Int { gap.map { Int(($0 * 1000).rounded()) } ?? -1 }
    }

    public struct Drop: Equatable, Sendable {
        public let side: Side
        public let source: String           // contact, system, both or tracking
        public let gapMM: Int
        public let trackingAgeMS: Int
        public let at: Double
    }

    public enum Event: Equatable, Sendable {
        case engaged
        case released(Drop)
    }

    public private(set) var hands = [Hand(), Hand()]
    public private(set) var live: Double?
    public private(set) var origins: [SIMD3<Float>]?
    public private(set) var axis: SIMD3<Float>?
    public private(set) var mm = [0, 0]
    private var lastMM = [0, 0]
    public private(set) var dropStart: Double?
    private var dropSide: Side?
    private var lastTick: Double?
    public private(set) var bothHeldSeconds = 0.0
    public private(set) var drops: [Drop] = []
    public private(set) var engagements = 0

    public init() {}

    public var engaged: Bool { origins != nil }
    public func hand(_ side: Side) -> Hand { hands[side.rawValue] }
    public var heldCount: Int { hands.filter(\.held).count }

    /// FPV went live (the run is in its driving phase). Holds that began earlier never drive.
    public mutating func goLive(_ now: Double) {
        if live == nil { live = now }
    }

    /// The run left its driving phase or the link paused: nothing drives until a fresh hold.
    public mutating func goIdle() -> Event? {
        live = nil
        return release(at: lastTick ?? 0, side: .left, source: "idle")
    }

    /// One ARKit reading. nil position or gap: the hand is not tracked.
    public mutating func reading(_ side: Side, position: SIMD3<Float>?, gap: Float?, now: Double) {
        var hand = hands[side.rawValue]
        if let position, let gap, position.x.isFinite, position.y.isFinite, position.z.isFinite,
           gap.isFinite, gap >= 0 {
            hand.position = position
            hand.gap = gap
            hand.seen = now
        }
        hands[side.rawValue] = hand
    }

    /// Apple's pinch for one hand, on or off.
    public mutating func system(_ side: Side, _ on: Bool) {
        hands[side.rawValue].system = on
    }

    /// The hand an unhanded system pinch belongs to: the one with the smaller gap.
    public func closerHand(_ now: Double) -> Side {
        let l = hands[0], r = hands[1]
        let lg = l.fresh(now) ? (l.gap ?? .infinity) : .infinity
        let rg = r.fresh(now) ? (r.gap ?? .infinity) : .infinity
        return rg < lg ? .right : .left
    }

    /// Every frame. Returns an engage or release to act on.
    public mutating func tick(_ now: Double, forward: SIMD3<Float>?) -> Event? {
        let dt = lastTick.map { max(0, min(0.1, now - $0)) } ?? 0
        lastTick = now
        for i in 0..<2 {
            var h = hands[i]
            let fresh = h.fresh(now)
            if fresh, let gap = h.gap {
                if gap <= Self.contactOn {
                    h.contact = true
                    h.farSince = nil
                } else if gap >= Self.contactOff {
                    let since = h.farSince ?? now
                    h.farSince = since
                    if now - since >= Self.offFor { h.contact = false }
                } else {
                    h.farSince = nil
                }
            } else if !fresh {
                h.contact = false
                h.farSince = nil
            }
            let systemCounts = h.system && (!fresh || (h.gap ?? .infinity) < Self.systemGap)
            let heldNow = h.contact || systemCounts
            if heldNow {
                if h.heldSince == nil { h.heldSince = now }
                h.lastSource = h.contact && systemCounts ? "both" : h.contact ? "contact" : "system"
            } else if h.heldSince != nil {
                h.heldSince = nil
                if !fresh { h.lastSource = "tracking" }
            }
            hands[i] = h
        }
        let both = hands.allSatisfy(\.held)
        if let origins, let axis {
            if both {
                dropStart = nil
                dropSide = nil
                bothHeldSeconds += dt
                for i in 0..<2 {
                    if let p = hands[i].position {
                        let push = simd_dot(p - origins[i], axis) * 1000
                        lastMM[i] = Int(max(-Float(Self.limitMM), min(Float(Self.limitMM), push.rounded())))
                    }
                }
                mm = lastMM
                return nil
            }
            let start = dropStart ?? now
            if dropStart == nil {
                dropStart = now
                dropSide = hands[0].held ? .right : .left
            }
            let elapsed = now - start
            if elapsed >= Self.dropRelease {
                let side = dropSide ?? .left
                let h = hands[side.rawValue]
                return release(at: now, side: side, source: h.fresh(now) ? h.lastSource : "tracking")
            }
            if elapsed <= Self.dropHold {
                mm = lastMM
            } else {
                let keep = max(0, 1 - (elapsed - Self.dropHold) / (Self.dropRelease - Self.dropHold))
                mm = lastMM.map { Int((Double($0) * keep).rounded()) }
            }
            return nil
        }
        guard both, let live, hands.allSatisfy({ ($0.heldSince ?? -1) >= live }),
              let l = hands[0].position, let r = hands[1].position,
              let level = Self.level(forward) else { return nil }
        origins = [l, r]
        axis = level
        lastMM = [0, 0]
        mm = [0, 0]
        engagements += 1
        return .engaged
    }

    private mutating func release(at now: Double, side: Side, source: String) -> Event? {
        guard origins != nil else { return nil }
        let h = hands[side.rawValue]
        let drop = Drop(side: side, source: source, gapMM: h.gapMM,
                        trackingAgeMS: h.trackingAgeMS(now), at: now)
        origins = nil
        axis = nil
        dropStart = nil
        dropSide = nil
        mm = [0, 0]
        lastMM = [0, 0]
        if drops.count < 500 { drops.append(drop) }
        return .released(drop)
    }

    /// The Mac's answer suffix while driving, ":t<left>:<right>" millimetres, else nil.
    public var answer: String? {
        guard engaged else { return nil }
        return ":t\(mm[0]):\(mm[1])"
    }

    public static func level(_ forward: SIMD3<Float>?) -> SIMD3<Float>? {
        guard let forward else { return nil }
        let flat = SIMD3<Float>(forward.x, 0, forward.z)
        let length = simd_length(flat)
        return length > 0.2 ? flat / length : nil
    }

    /// The smallest thumb-tip distance to the index tip, its intermediate tip or base (metres).
    public static func gap(thumb: SIMD3<Float>, index: [SIMD3<Float>]) -> Float? {
        index.map { simd_distance(thumb, $0) }.min()
    }

    /// The hand's position: midway between the wrist and the middle knuckle, if the palm is plausible.
    public static func palm(wrist: SIMD3<Float>, knuckle: SIMD3<Float>) -> SIMD3<Float>? {
        let d = simd_distance(wrist, knuckle)
        guard (0.02...0.20).contains(d) else { return nil }
        return (wrist + knuckle) / 2
    }
}

/// Counts of Apple's pinch events by hand, for the Mac's diagnostics.
public struct PinchEvents: Equatable, Sendable {
    public enum Kind: Int, Sendable { case began = 0, ended = 1, cancelled = 2 }
    /// [left, right, none][began, ended, cancelled]
    public private(set) var counts = [[0, 0, 0], [0, 0, 0], [0, 0, 0]]
    public private(set) var poseNil = 0
    private var active: [Int: Int] = [:]      // event id: hand index (2 = no chirality)
    private var lastPhase: [Int: Int] = [:]   // 0 active, 1 ended, 2 cancelled

    public init() {}

    public struct Seen: Equatable, Sendable {
        public let id: Int
        public let hand: Int       // 0 left, 1 right, 2 none
        public let phase: Int      // 0 active, 1 ended, 2 cancelled
        public let hasPose: Bool
        public init(id: Int, hand: Int, phase: Int, hasPose: Bool) {
            self.id = id
            self.hand = hand
            self.phase = phase
            self.hasPose = hasPose
        }
    }

    /// The gesture's current events (empty when it ends or the system cancels it).
    /// Returns the hands (0, 1, 2) with an active pinch now.
    public mutating func update(_ events: [Seen]) -> Set<Int> {
        var now: [Int: Int] = [:]
        for e in events {
            if active[e.id] == nil && lastPhase[e.id] == nil {
                counts[e.hand][Kind.began.rawValue] += 1
                if !e.hasPose { poseNil += 1 }
            }
            lastPhase[e.id] = e.phase
            if e.phase == 0 { now[e.id] = e.hand } else {
                counts[e.hand][e.phase == 1 ? Kind.ended.rawValue : Kind.cancelled.rawValue] += 1
            }
        }
        for (id, hand) in active where now[id] == nil && (lastPhase[id] ?? 0) == 0 {
            counts[hand][Kind.cancelled.rawValue] += 1        // vanished while active: cancelled
            lastPhase[id] = 2
        }
        active = now
        if lastPhase.count > 64 { lastPhase = lastPhase.filter { now[$0.key] != nil } }
        return Set(now.values)
    }

    public var compact: String {
        counts.map { $0.map(String.init).joined(separator: ":") }.joined(separator: ",")
    }
}

/// The diagnostics line sent to the Mac every 0.5 s: "hdiag L<t>:<gap>:<c>:<s>:<h> R... E<events>
/// P<pose nil> B<both-held tenths> D<drops> G<engagements>".
public enum FPVHandReport {
    public static func line(_ hands: FPVHands, _ events: PinchEvents, now: Double) -> String {
        func side(_ s: FPVHands.Side) -> String {
            let h = hands.hand(s)
            let t = h.fresh(now) ? 1 : 0
            return "\(s == .left ? "L" : "R")\(t):\(h.gapMM):\(h.contact ? 1 : 0):\(h.system ? 1 : 0):\(h.held ? 1 : 0)"
        }
        return "hdiag \(side(.left)) \(side(.right)) E\(events.compact) P\(events.poseNil)"
            + " B\(Int((hands.bothHeldSeconds * 10).rounded())) D\(hands.drops.count) G\(hands.engagements)"
    }

    public static func drop(_ d: FPVHands.Drop) -> String {
        "hdrop \(d.side == .left ? "L" : "R") \(d.source) \(d.gapMM) \(d.trackingAgeMS)"
    }
}
