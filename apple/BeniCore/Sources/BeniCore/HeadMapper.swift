import Foundation

/// Turns the headset's facing direction into head pan and tilt commands.
///
/// Input is the head's forward unit vector in ARKit world space (+Y up, the
/// user initially faces -Z). Output axes are -1...1 where full scale is the
/// robot's own pan or tilt limit.
public struct HeadMapper {
    public struct Config: Sendable, Equatable {
        /// Robot head limits in degrees either side of centre. Measure in Phase 0.
        public var panLimitDeg: Double = 60
        public var tiltLimitDeg: Double = 30
        /// Movement smaller than this around the centre is ignored.
        public var deadbandDeg: Double = 2
        /// Smoothing time constant in seconds. 0 disables smoothing.
        public var smoothingS: Double = 0.08
        /// Largest change of the output per second, in full-scale units.
        public var maxRatePerS: Double = 4
        public init() {}
    }

    public struct Output: Equatable, Sendable {
        public var pan: Double = 0
        public var tilt: Double = 0
        /// How far the head has turned past the pan limit, -1...1 at 30 degrees
        /// beyond it. Diagnostic only. Chassis steering is independent.
        public var panOverflow: Double = 0
        public init() {}
    }

    public var config: Config
    private var yawZero: Double = 0
    private var pitchZero: Double = 0
    private var current = Output()
    private var hasOutput = false

    public init(config: Config = Config()) {
        self.config = config
    }

    /// Yaw (right positive) and pitch (up positive) in degrees of a forward vector.
    public static func angles(forwardX x: Double, y: Double, z: Double) -> (yaw: Double, pitch: Double) {
        let len = (x * x + y * y + z * z).squareRoot()
        guard len > 1e-9, len.isFinite else { return (0, 0) }
        let yaw = atan2(x, -z) * 180 / .pi
        let pitch = asin(max(-1, min(1, y / len))) * 180 / .pi
        return (yaw, pitch)
    }

    /// Makes the current head direction the centre.
    public mutating func recenter(forwardX x: Double, y: Double, z: Double) {
        let a = HeadMapper.angles(forwardX: x, y: y, z: z)
        yawZero = a.yaw
        pitchZero = a.pitch
        current = Output()
        hasOutput = false
    }

    public mutating func update(forwardX x: Double, y: Double, z: Double, dt: Double) -> Output {
        let a = HeadMapper.angles(forwardX: x, y: y, z: z)
        let yaw = HeadMapper.wrap180(a.yaw - yawZero)
        let pitch = a.pitch - pitchZero

        let yawDB = HeadMapper.deadband(yaw, config.deadbandDeg)
        let pitchDB = HeadMapper.deadband(pitch, config.deadbandDeg)
        let panLimit = max(1, config.panLimitDeg)
        let tiltLimit = max(1, config.tiltLimitDeg)

        var target = Output()
        target.pan = max(-1, min(1, yawDB / panLimit))
        target.tilt = max(-1, min(1, pitchDB / tiltLimit))
        let beyond = abs(yawDB) - panLimit
        if beyond > 0 {
            target.panOverflow = (yawDB < 0 ? -1 : 1) * min(1, beyond / 30)
        }

        guard hasOutput, dt > 0, dt.isFinite else {
            current = target
            hasOutput = true
            return current
        }
        let alpha = config.smoothingS <= 0 ? 1 : 1 - exp(-dt / config.smoothingS)
        let maxStep = config.maxRatePerS * dt
        current.pan = HeadMapper.step(from: current.pan, toward: target.pan, alpha: alpha, maxStep: maxStep)
        current.tilt = HeadMapper.step(from: current.tilt, toward: target.tilt, alpha: alpha, maxStep: maxStep)
        current.panOverflow = target.panOverflow
        return current
    }

    static func wrap180(_ deg: Double) -> Double {
        var d = deg.truncatingRemainder(dividingBy: 360)
        if d > 180 { d -= 360 }
        if d < -180 { d += 360 }
        return d
    }

    /// Soft deadband: zero inside the band, continuous outside it.
    static func deadband(_ v: Double, _ band: Double) -> Double {
        if abs(v) <= band { return 0 }
        return v > 0 ? v - band : v + band
    }

    static func step(from: Double, toward: Double, alpha: Double, maxStep: Double) -> Double {
        let wanted = (toward - from) * alpha
        return from + max(-maxStep, min(maxStep, wanted))
    }
}
