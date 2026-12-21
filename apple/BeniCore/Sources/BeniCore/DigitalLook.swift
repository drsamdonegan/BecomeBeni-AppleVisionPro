import Foundation
import simd

/// A local 1.25× viewport into a preview frame. Neither mapping commands a motor.
public struct DigitalLook {
    public struct Crop: Equatable, Sendable {
        public let offset: SIMD2<Float>
        public let scale: SIMD2<Float>
        public static let full = Crop(offset: .zero, scale: .init(repeating: 1))
    }

    private var centre: (yaw: Double, pitch: Double)?

    public init() {}

    public static func available(for status: StatusPacket?) -> Bool {
        guard let status, status.linkState == .preview, status.safetyState != .driving else {
            return false
        }
        // A bridge offering a switch to Camera mode also starts in preview.
        return status.cameraMode == .unavailable || status.cameraMode == nil
    }

    /// Pass nil on disable or tracking loss. The next valid pose starts centred.
    public mutating func update(forward: SIMD3<Double>?, flipped: Bool, recenter: Bool = false,
                                measured: Bool = false) -> Crop {
        guard let f = forward,
              (0.99...1.01).contains(f.x * f.x + f.y * f.y + f.z * f.z),
              f.x * f.x + f.z * f.z > 1e-6 else {
            centre = nil
            return .full
        }
        let pose = HeadMapper.angles(forwardX: f.x, y: f.y, z: f.z)
        let origin = recenter ? pose : (centre ?? pose)
        centre = origin

        // The upright BGRA picture has its first row at the top. Looking
        // up must move the sampling window toward a smaller row offset.
        let yaw = HeadMapper.wrap180(pose.yaw - origin.yaw)
        let down = (pose.pitch - origin.pitch) * (flipped ? 1 : -1)
        let scale = Float(0.8)
        if measured {
            return Self.measuredCrop(yaw: yaw, down: down, scale: scale)
        }
        func offset(_ value: Double) -> Float {
            (1 - scale) * Float(max(0, min(1, 0.5 + value / 2)))
        }
        return Crop(offset: [offset(yaw / 15), offset(down / 10)], scale: .init(repeating: scale))
    }

    /// One paired camera, 960×720 on 2026-12-15.
    /// Project just the centre ray. The surrounding image remains a flat crop.
    private static func measuredCrop(yaw: Double, down: Double, scale: Float) -> Crop {
        // Bound the projection just past the usable crop before taking tangents.
        let h = max(-12, min(12, yaw)) * .pi / 180
        let v = max(-10, min(10, down)) * .pi / 180
        let x = tan(h), y = tan(v) / cos(h)
        return crop(at: measuredUV(x: x, y: y), scale: scale)
    }

    private static func measuredUV(x: Double, y: Double) -> SIMD2<Double> {
        let r2 = x * x + y * y
        let radial = 1 + r2 * (-0.002660858588 + 0.010748993825 * r2)
        // OpenCV locates the centre of the first pixel at zero. UVs start
        // at its outer edge. Normalise before the full-frame resize.
        return [(481.517984 + 481.416380 * x * radial + 0.5) / 960,
                (370.170335 + 481.158178 * y * radial + 0.5) / 720]
    }

    private static func crop(at uv: SIMD2<Double>, scale: Float) -> Crop {
        func offset(_ middle: Double) -> Float {
            max(0, min(1 - scale, Float(middle) - scale / 2))
        }
        return Crop(offset: [offset(uv.x), offset(uv.y)], scale: .init(repeating: scale))
    }

    /// Offline replay of stationary chart observations. The facing vector is
    /// relative to the starting view, in headset coordinates. Pan is the signed
    /// optical rotation measured on the chart for this view. No body angle,
    /// commanded pose, or inferred pitch is a valid substitute.
    static func replayCrop(forward: SIMD3<Double>?, observedPanDegrees: Double?) -> Crop? {
        guard let forward, let pan = observedPanDegrees,
              (0.99...1.01).contains(simd_length_squared(forward)),
              (-23.589...18.923).contains(pan) else { return nil }
        // 15 December right-turn axis in OpenCV coordinates. These bounds
        // limit the replay to sampled offsets, not the robot's travel.
        let axis = simd_normalize(SIMD3<Double>(-0.0027462908, 0.9693823735, -0.2455407744))
        let cameraToStart = simd_quatd(angle: pan * .pi / 180, axis: axis)
        let ray = cameraToStart.inverse.act([forward.x, -forward.y, -forward.z])
        guard ray.z > 0, abs(ray.x) < 0.25 * ray.z, abs(ray.y) < 0.25 * ray.z else { return nil }
        let uv = measuredUV(x: ray.x / ray.z, y: ray.y / ray.z)
        // Do not count a clipped ray as successful compensation.
        guard (0.4...0.6).contains(uv.x), (0.4...0.6).contains(uv.y) else { return nil }
        return crop(at: uv, scale: 0.8)
    }
}
