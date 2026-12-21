import Foundation
import simd

/// Offline geometry for a rectified, centred pinhole preview. Requires the
/// camera's optical pose at exposure, including stabilisation, and a calibrated
/// crop. The current bridge supplies neither, so the viewer stays room-fixed.
/// Both rotations are local-to-world in the same frame, with -Z forward.
public struct FrameProjection {
    private let source: SIMD2<Double>
    private let view: SIMD2<Double>
    private let viewToCamera: simd_quatd

    public init?(sourceDegrees: SIMD2<Double>, viewDegrees: SIMD2<Double>,
                 cameraAtExposure: simd_quatd?, viewerNow: simd_quatd,
                 captureAgeS: Double, maxAgeS: Double) {
        guard let cameraAtExposure, maxAgeS.isFinite, captureAgeS >= 0, captureAgeS <= maxAgeS,
              (0.999...1.001).contains(cameraAtExposure.length),
              (0.999...1.001).contains(viewerNow.length),
              [sourceDegrees.x, sourceDegrees.y, viewDegrees.x, viewDegrees.y]
                .allSatisfy({ $0 > 0 && $0 < 180 }) else { return nil }
        source = [tan(sourceDegrees.x * .pi / 360), tan(sourceDegrees.y * .pi / 360)]
        view = [tan(viewDegrees.x * .pi / 360), tan(viewDegrees.y * .pi / 360)]
        viewToCamera = cameraAtExposure.inverse * viewerNow
        // The source frustum is convex. Reject the entire projection if any
        // corner is missing rather than clamping or stretching edge pixels.
        for u in [0.0, 1.0] {
            for v in [0.0, 1.0] where sourceUV(for: [u, v]) == nil { return nil }
        }
    }

    /// View and source coordinates run from (0,0) top left to (1,1) bottom right.
    public func sourceUV(for uv: SIMD2<Double>) -> SIMD2<Double>? {
        guard (0...1).contains(uv.x), (0...1).contains(uv.y) else { return nil }
        let ray = viewToCamera.act([(2 * uv.x - 1) * view.x, (1 - 2 * uv.y) * view.y, -1])
        guard ray.z < 0 else { return nil }
        let xy = SIMD2<Double>(ray.x, -ray.y) / (-ray.z * source)
        guard abs(xy.x) <= 1 + 1e-12, abs(xy.y) <= 1 + 1e-12 else { return nil }
        return (xy + 1) / 2
    }
}
