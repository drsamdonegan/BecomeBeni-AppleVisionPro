import Foundation

/// Hand tracking, the drive pad and the left stick share chassis-relative coordinates.
/// Keep camera aim out of the drive calculation, even at the pan limit.
public struct DriveInput: Sendable, Equatable {
    public let throttle: Double
    public let yaw: Double

    public init(x: Double = 0, y: Double = 0, throttleScale: Double = 1) {
        guard x.isFinite, y.isFinite, throttleScale.isFinite else {
            throttle = 0
            yaw = 0
            return
        }
        let radius = max(1, hypot(x, y))
        throttle = shapeStick(y / radius) * min(1, max(0, throttleScale))
        yaw = shapeStick(x / radius)
    }

    public func sticks(held: Bool, armed: Bool, pan: Double, tilt: Double) -> ControlBuilder.Sticks {
        var output = ControlBuilder.Sticks()
        output.throttle = held ? throttle : 0
        output.yaw = held ? yaw : 0
        output.deadman = held
        output.armed = held && armed
        output.headPan = pan
        output.headTilt = tilt
        return output
    }
}

extension ControlPacket {
    /// Describes requested directions only. This is not a wheel speed reading.
    public var driveDescription: String {
        let direction = throttle > 0 ? "Forward" : throttle < 0 ? "Reverse" : ""
        let steering = yaw > 0 ? "Right" : yaw < 0 ? "Left" : ""
        if direction.isEmpty { return steering.isEmpty ? "Neutral" : "Turn " + steering.lowercased() }
        return steering.isEmpty ? direction : direction + " · " + steering.lowercased()
    }
}
