import Foundation
import simd

/// Where the head points, from its forward direction in the room (x right, y up, z back).
enum HeadAngles {
    /// Heading at any elevation short of straight up or down, in radians, right positive.
    static func heading(_ v: SIMD3<Double>?) -> Double? {
        guard let v = unit(v), v.x*v.x + v.z*v.z >= 0.04 else { return nil }
        return atan2(v.x, -v.z)
    }

    /// Elevation in radians, positive looking up, straight up and down included.
    static func elevation(_ v: SIMD3<Double>?) -> Double? {
        unit(v).map { asin(max(-1, min(1, $0.y))) }
    }

    /// Tenths of a degree from the elevation at Begin, positive looking up, clamped to 25°.
    /// No limit on how far the head moves. Beni stops at its own end.
    static func pitch(_ elevation: Double, from zero: Double) -> Int? {
        let degrees = (elevation - zero) * 180 / .pi
        guard degrees.isFinite else { return nil }
        return Int((max(-25, min(25, degrees)) * 10).rounded())
    }

    private static func unit(_ v: SIMD3<Double>?) -> SIMD3<Double>? {
        guard let v, v.x.isFinite, v.y.isFinite, v.z.isFinite,
              (0.99...1.01).contains(v.x*v.x + v.y*v.y + v.z*v.z) else { return nil }
        return v
    }
}

/// Head yaw from the heading at Begin, unwrapped across ±180°, right positive, in tenths
/// clamped to ±90°. A heading that cannot be read (head straight up or down) keeps the last.
struct LookYaw {
    private var last: Double?
    private var total = 0.0

    init(zero: Double? = nil) { last = zero }

    mutating func update(_ heading: Double?) -> Int {
        if let heading, heading.isFinite {
            if let last {
                let d = heading - last
                total += atan2(sin(d), cos(d))
            }
            last = heading
        }
        let degrees = total * 180 / .pi
        return Int((max(-90, min(90, degrees)) * 10).rounded())
    }
}

/// The camera panel: true angular size, pitched by the picture's camera pitch.
enum NodGeometry {
    static let distance: Float = 2.0
    /// Beni's own picture: this many pixels of focal length at 384 x 288.
    static let focal = 213.4

    static func panel(focal: Double = focal, distance: Float = distance) -> SIMD2<Float> {
        let f = Float(max(100, min(400, focal)))
        return [distance * 384 / f, distance * 288 / f]
    }

    static func pitch(_ hundredths: Int) -> Float {
        Float(max(-9000, min(9000, hundredths))) / 100 * .pi / 180
    }

    /// The panel's turn about the vertical for a camera yaw, right positive. RealityKit turns
    /// left for a positive angle about +y, so a right yaw is a negative angle.
    static func yaw(_ hundredths: Int) -> Float {
        -Float(max(-18000, min(18000, hundredths))) / 100 * .pi / 180
    }

    /// Yaw first, then pitch, about the head position: where the picture's camera looked.
    static func orientation(up: Int, yaw: Int) -> simd_quatf {
        simd_quatf(angle: Self.yaw(yaw), axis: [0, 1, 0]) * simd_quatf(angle: pitch(up), axis: [1, 0, 0])
    }

    /// Yaw of the head's forward direction about the vertical, for the panel's anchor.
    static func heading(_ head: simd_float4x4) -> Float {
        let z = head.columns.2
        return atan2(-z.x, z.z)
    }
}
