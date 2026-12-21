import Foundation
import simd

/// Pinch mapping shared by the practice map and the connected Tank controller. Pinch contact and steering use separate signals
/// so finger movement does not steer or change the neutral position.
public struct PinchDrive: Sendable {
    public enum Mode: CaseIterable, Sendable { case wheel, tank, sticks, pinch }
    public enum Phase: Equatable, Sendable {
        case off, findHands, release, ready, settling, engaged, outOfRange
    }

    public struct Sample: Sendable {
        public let side: HandDrive.Side
        public let id: UUID
        public let time: Double
        public let point: SIMD3<Double>
        public let gap: Double

        public init(side: HandDrive.Side, id: UUID, time: Double, point: SIMD3<Double>, gap: Double) {
            self.side = side
            self.id = id
            self.time = time
            self.point = point
            self.gap = gap
        }
    }

    public struct Output: Sendable, Equatable {
        public init() {}
        public fileprivate(set) var phase = Phase.off
        public fileprivate(set) var x = 0.0, y = 0.0
        public fileprivate(set) var left = 0.0, right = 0.0, angle = 0.0
        public fileprivate(set) var leftTracked = false, rightTracked = false
        public fileprivate(set) var leftPinched = false, rightPinched = false
        fileprivate var single = false
        public var enabled: Bool { phase != .off }
        public var held: Bool { phase == .engaged }

        public func request(scale: Double) -> DriveInput {
            if single { return DriveInput(x: x, y: y, throttleScale: scale) }
            return DriveInput(twoHands: self, throttleScale: scale)
        }
    }

    private struct Hand: Sendable {
        var latest: Sample?
        var updated = false
        var contact = false
        var systemPinch = false
        var releasedAt = -Double.infinity
        var pinched: Bool { latest != nil && (systemPinch || contact) }

        mutating func accept(_ sample: Sample) {
            latest = sample
            updated = true
            // Touching more firmly never drops a pinch. Separate thresholds
            // keep a few millimetres of joint jitter from toggling the grip.
            if sample.gap >= 0.040 { contact = false }
            if sample.gap <= 0.025 && sample.time - releasedAt >= 0.12 { contact = true }
        }
    }

    public private(set) var output = Output()
    public private(set) var mode = Mode.tank
    private var selected = HandDrive.Side.right
    private var forward = SIMD3<Double>(0, 0, -1)
    private var right = SIMD3<Double>(1, 0, 0)
    private var enabledAt = 0.0
    private var lhs = Hand(), rhs = Hand()
    private var originL = SIMD3<Double>.zero, originR = SIMD3<Double>.zero
    private var filteredL = SIMD3<Double>.zero, filteredR = SIMD3<Double>.zero
    private var since = 0.0
    // Only LiveTankDrive can turn on the connected interlocks. It exposes
    // neither practice mode switching nor the estimated pinch override.
    fileprivate var connected = false
    private var released: Set<HandDrive.Side> = []
    private var pairedAt: Double?
    private static let maxAge = 0.10

    public init() {}

    public mutating func select(_ mode: Mode) {
        pause()
        self.mode = mode
    }

    public mutating func start(hand: HandDrive.Side, forward: SIMD3<Double>, now: Double) {
        pause()
        let flat = SIMD3<Double>(forward.x, 0, forward.z)
        let length = simd_length(flat)
        guard now.isFinite, forward.y.isFinite, length.isFinite, length > 0.25 else { return }
        selected = hand
        self.forward = flat / length
        right = simd_cross(self.forward, [0, 1, 0])
        enabledAt = now
        resetMotion(.findHands)
    }

    public mutating func pause() {
        let choice = mode
        self = Self()
        mode = choice
    }

    private func needs(_ side: HandDrive.Side) -> Bool { mode != .pinch || side == selected }

    private mutating func resetMotion(_ phase: Phase) {
        output = Output()
        output.single = mode == .pinch
        output.phase = phase
        reflectHands()
    }

    private mutating func reflectHands() {
        output.leftTracked = lhs.latest != nil
        output.rightTracked = rhs.latest != nil
        output.leftPinched = lhs.pinched
        output.rightPinched = rhs.pinched
    }

    /// An actual visionOS pinch on the practice board can establish contact
    /// even when the estimated fingertip gap is uncertain. It never supplies
    /// position or keeps a stale hand alive. Elsewhere, ARKit works gaze-free.
    public mutating func systemPinch(_ side: HandDrive.Side, active: Bool, now: Double) {
        guard !connected, output.enabled, needs(side), now.isFinite, now >= enabledAt else { return }
        var hand = side == .left ? lhs : rhs
        hand.systemPinch = active
        if !active {
            hand.contact = false
            hand.releasedAt = now
        }
        if side == .left { lhs = hand } else { rhs = hand }
        if active { reflectHands() }
        else { resetMotion(allTracked ? .ready : .findHands) }
    }

    private var allTracked: Bool {
        (!needs(.left) || lhs.latest != nil) && (!needs(.right) || rhs.latest != nil)
    }

    public mutating func lost(_ side: HandDrive.Side) {
        guard output.enabled, needs(side) else { return }
        if connected && (output.held || output.phase == .settling) {
            pause()
            return
        }
        released.remove(side)
        if side == .left { lhs = Hand() } else { rhs = Hand() }
        resetMotion(.findHands)
    }

    public mutating func expire(now: Double) {
        guard output.enabled else { return }
        // Use the older capture of the pair that produced the current
        // command. An unpaired newer sample must never extend its deadline.
        if connected, let pairedAt, output.held || output.phase == .settling,
           !(0..<Self.maxAge).contains(now - pairedAt) {
            pause()
            return
        }
        if let l = lhs.latest, !(0..<Self.maxAge).contains(now - l.time) { lost(.left) }
        if let r = rhs.latest, !(0..<Self.maxAge).contains(now - r.time) { lost(.right) }
    }

    public mutating func observe(_ sample: Sample, now: Double) {
        guard output.enabled, needs(sample.side) else { return }
        expire(now: now)
        guard output.enabled else { return }
        let old = sample.side == .left ? lhs.latest : rhs.latest
        guard sample.time >= enabledAt, sample.time > (old?.time ?? -.infinity),
              (0..<Self.maxAge).contains(now - sample.time), (0...0.24).contains(sample.gap),
              simd_length_squared(sample.point).isFinite else {
            lost(sample.side)
            return
        }
        if let old, old.id != sample.id || simd_distance(old.point, sample.point) > 0.08 {
            lost(sample.side)
            return
        }
        if connected {
            // An already held pinch (including the Start gesture) cannot
            // arm a lever. Each hand need only release once, in either order.
            if sample.gap >= 0.040 { released.insert(sample.side) }
            if output.held {
                let origin = sample.side == .left ? originL : originR
                guard simd_distance(sample.point, origin) <= 0.25 else { pause(); return }
            }
        }
        if sample.side == .left { lhs.accept(sample) } else { rhs.accept(sample) }
        reflectHands()
        guard allTracked else { return }
        if connected && released.count != 2 { resetMotion(.release); return }

        // The first hand can stay pinched while the other repositions. A
        // release stops both axes immediately, even between paired samples.
        guard (!needs(.left) || lhs.pinched) && (!needs(.right) || rhs.pinched) else {
            resetMotion(.ready)
            return
        }
        guard (!needs(.left) || lhs.updated) && (!needs(.right) || rhs.updated) else { return }
        let l = lhs.latest ?? sample, r = rhs.latest ?? sample
        if connected && abs(l.time - r.time) > 0.05 {
            if output.held || output.phase == .settling { pause() }
            return
        }
        lhs.updated = false
        rhs.updated = false
        let time = min(l.time, r.time)
        pairedAt = time
        let left = l.point, right = r.point
        if mode == .wheel && simd_dot(right - left, self.right) < 0.05 {
            resetMotion(.outOfRange)
            return
        }
        switch output.phase {
        case .off: break
        case .findHands, .release, .ready, .outOfRange:
            originL = left
            originR = right
            since = time
            output.phase = .settling
        case .settling:
            // Ignore quick button taps. No open pose, force or simultaneous
            // timing is required, and every re-pinch gets a fresh origin.
            if connected && max(simd_distance(left, originL), simd_distance(right, originR)) > 0.025 {
                pause()
                return
            }
            guard time - since >= 0.12 else { return }
            originL = left
            originR = right
            filteredL = .zero
            filteredR = .zero
            since = time
            output.phase = .engaged
        case .engaged:
            // Smooth position only. Do not delay stop or tracking loss.
            let weight = 1 - exp(-max(0, time - since) / 0.024)
            since = time
            filteredL += ((left - originL) - filteredL) * weight
            filteredR += ((right - originR) - filteredR) * weight
            map(left: filteredL, right: filteredR)
        }
    }

    private func angle(_ span: SIMD3<Double>) -> Double {
        atan2(-span.y, simd_dot(span, right))
    }

    private mutating func map(left dl: SIMD3<Double>, right dr: SIMD3<Double>) {
        let left = simd_dot(dl, forward), right = simd_dot(dr, forward)
        func axis(_ distance: Double, travel: Double = 0.10) -> Double {
            let value = min(1, max(0, (abs(distance) - 0.008) / (travel - 0.008)))
            return distance < 0 ? -value : value
        }
        switch mode {
        case .wheel:
            let neutral = originR - originL
            let turn = angle(neutral + dr - dl) - angle(neutral)
            let limit = Double.pi / 6
            output.angle = max(-limit, min(limit, turn))
            output.y = axis((left + right) / 2)
            output.x = output.angle / limit * (1 - 0.4 * abs(output.y))
        case .tank:
            output.left = axis(left)
            output.right = axis(right)
            output.y = (output.left + output.right) / 2
            output.x = (output.left - output.right) / 2
        case .sticks:
            output.left = axis(left)
            output.right = axis(simd_dot(dr, self.right), travel: 0.08)
            output.y = output.left
            output.x = output.right
        case .pinch:
            output.x = axis(simd_dot(dl, self.right), travel: 0.08)
            output.y = axis(left)
        }
    }
}

extension DriveInput {
    /// A circular stick limit would reduce throttle when the other hand steers.
    fileprivate init(twoHands: PinchDrive.Output, throttleScale: Double) {
        let scale = throttleScale.isFinite ? min(1, max(0, throttleScale)) : 0
        throttle = shapeStick(twoHands.y) * scale
        yaw = throttleScale.isFinite ? shapeStick(twoHands.x) : 0
    }
}


/// Connected controls never use the practice map's synthetic contact events.
/// Loss during a hold disarms the controller until another explicit Start.
public struct LiveTankDrive: Sendable {
    private var drive = PinchDrive()
    public var output: PinchDrive.Output { drive.output }

    public init() {}

    public mutating func start(forward: SIMD3<Double>, now: Double) {
        drive.select(.tank)
        drive.start(hand: .right, forward: forward, now: now)
        drive.connected = true
    }

    public mutating func pause() { drive.pause() }
    public mutating func expire(now: Double) { drive.expire(now: now) }

    public mutating func observe(_ side: HandDrive.Side, _ sample: PinchDrive.Sample?, now: Double) {
        guard let sample, sample.side == side else {
            drive.lost(side)
            return
        }
        drive.observe(sample, now: now)
    }
}
