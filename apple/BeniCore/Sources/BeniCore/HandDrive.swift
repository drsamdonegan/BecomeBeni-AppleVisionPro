import Foundation
import simd

/// A clutch operated with one hand. The basis is fixed in the room until
/// the operator pauses. Each deliberate pinch chooses its own resting point.
public struct HandDrive: Sendable {
    public enum Side: String, CaseIterable, Sendable { case left, right }
    public enum Phase: Equatable, Sendable {
        case off, findHand, openFingers, ready, settling, engaged, outOfRange
    }

    public struct Sample: Sendable {
        public let side: Side
        public let id: UUID
        public let time: Double
        public let thumb: SIMD3<Double>
        public let index: SIMD3<Double>

        public init(side: Side, id: UUID, time: Double, thumb: SIMD3<Double>, index: SIMD3<Double>) {
            self.side = side
            self.id = id
            self.time = time
            self.thumb = thumb
            self.index = index
        }
    }

    public struct Output: Equatable, Sendable {
        public fileprivate(set) var phase: Phase = .off
        public fileprivate(set) var x = 0.0
        public fileprivate(set) var y = 0.0
        public var held: Bool { phase == .engaged }
        public var enabled: Bool { phase != .off }
        public init() {}
    }

    public private(set) var output = Output()
    private var side = Side.right
    private var forward = SIMD3<Double>(0, 0, -1)
    private var right = SIMD3<Double>(1, 0, 0)
    private var enabledAt = 0.0
    private var lastTime: Double?
    private var anchor: UUID?
    private var openSince: Double?
    private var pinchSince = 0.0
    private var origin = SIMD3<Double>.zero
    private var previous = SIMD3<Double>.zero
    private static let maxAge = 0.100

    public init() {}

    public mutating func enable(side: Side, forward: SIMD3<Double>, now: Double) {
        self = HandDrive()
        let horizontal = SIMD3<Double>(forward.x, 0, forward.z)
        let length = simd_length(horizontal)
        guard now.isFinite, length.isFinite, length > 0.25, forward.y.isFinite else { return }
        self.side = side
        self.forward = horizontal / length
        right = simd_cross(self.forward, [0, 1, 0])
        enabledAt = now
        output.phase = .findHand
    }

    public mutating func pause() { self = HandDrive() }

    private mutating func release(_ phase: Phase) {
        output = Output()
        output.phase = phase
        openSince = nil
    }

    /// Poll even during silence. Merely rereading a sample never renews it.
    public mutating func expire(now: Double) {
        guard output.enabled, let lastTime else { return }
        if !(0..<Self.maxAge).contains(now - lastTime) { release(.findHand) }
    }

    /// nil means an explicit tracking fault for the selected hand.
    public mutating func observe(_ sample: Sample?, now: Double) {
        guard output.enabled else { return }
        expire(now: now)
        guard let sample else { release(.findHand); return }
        guard sample.side == side else { return }
        let gap = simd_distance(sample.thumb, sample.index)
        let point = (sample.thumb + sample.index) / 2
        guard sample.time >= enabledAt, sample.time > (lastTime ?? -.infinity),
              (0..<Self.maxAge).contains(now - sample.time),
              (0...0.24).contains(gap), simd_length_squared(point).isFinite else {
            release(.findHand)
            return
        }
        if anchor != sample.id { release(.openFingers) }
        anchor = sample.id
        lastTime = sample.time

        // Hysteresis avoids chattering around fingertip contact. Opening
        // immediately zeros both axes. Require a fresh open before regripping.
        if gap >= 0.034 {
            if openSince == nil {
                release(.openFingers)
                openSince = sample.time
            }
            if sample.time - (openSince ?? sample.time) >= 0.10 { output.phase = .ready }
            return
        }
        openSince = nil
        switch output.phase {
        case .off: return
        case .findHand, .openFingers:
            release(.openFingers)
        case .outOfRange: return
        case .ready:
            guard gap <= 0.022 else { return }
            output.phase = .settling
            pinchSince = sample.time
            origin = point
        case .settling:
            // A quick UI tap or swipe must never launch a moving command.
            guard simd_distance(origin, point) < 0.025 else { release(.openFingers); return }
            if sample.time - pinchSince >= 0.16 {
                origin = point
                previous = point
                output.phase = .engaged
            }
        case .engaged:
            let delta = point - origin
            guard simd_length(delta) <= 0.20, simd_distance(previous, point) <= 0.065 else {
                release(.outOfRange)
                return
            }
            previous = point
            // Ignore vertical movement. Preserve a straight lane and a pure
            // pivot near the axes. DriveInput applies the final stick curve.
            output.x = axis(simd_dot(delta, right), travel: 0.08)
            output.y = axis(simd_dot(delta, forward), travel: 0.10)
        }
    }

    private func axis(_ distance: Double, travel: Double) -> Double {
        let amount = min(1, max(0, (abs(distance) - 0.010) / (travel - 0.010)))
        return distance < 0 ? -amount : amount
    }
}
