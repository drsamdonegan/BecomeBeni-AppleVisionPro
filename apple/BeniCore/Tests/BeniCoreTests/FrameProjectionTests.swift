import Foundation
import simd
import XCTest
@testable import BeniCore

final class FrameProjectionTests: XCTestCase {
    private func frame(yaw: Double = 0, pitch: Double = 0, width: Double = 120,
                       camera: simd_quatd? = simd_quatd(angle: 0, axis: [0, 1, 0]),
                       age: Double = 0.1) -> FrameProjection? {
        let right = simd_quatd(angle: -yaw * .pi / 180, axis: [0, 1, 0])
        let up = simd_quatd(angle: pitch * .pi / 180, axis: [1, 0, 0])
        return FrameProjection(sourceDegrees: [width, 100], viewDegrees: [60, 40],
                               cameraAtExposure: camera, viewerNow: right * up, captureAgeS: age, maxAgeS: 0.2)
    }

    func testMovementAndCameraCatchUp() throws {
        let middle = SIMD2<Double>(0.5, 0.5)
        let turn = try XCTUnwrap(frame(yaw: 24)?.sourceUV(for: middle))
        XCTAssertEqual(turn.x, 0.5 + tan(24 * .pi / 180) / (2 * tan(60 * .pi / 180)), accuracy: 1e-9)
        XCTAssertEqual(turn.y, 0.5, accuracy: 1e-9)
        let up = try XCTUnwrap(frame(pitch: 15)?.sourceUV(for: middle))
        XCTAssertLessThan(up.y, 0.5)
        let measured = simd_quatd(angle: -24 * .pi / 180, axis: [0, 1, 0])
        let centred = try XCTUnwrap(frame(yaw: 24, camera: measured)?.sourceUV(for: middle))
        XCTAssertEqual(centred.x, 0.5, accuracy: 1e-9)
    }

    func testInsufficientCoverageAndUntrustedMeasurementsRejectWholeFrame() {
        XCTAssertNotNil(frame(yaw: 24, width: 108))
        XCTAssertNil(frame(yaw: 24, width: 107))
        XCTAssertNil(frame(pitch: 35))
        XCTAssertNil(frame(yaw: 180))
        XCTAssertNil(frame(width: .nan))
        XCTAssertNil(frame(camera: nil))
        XCTAssertNil(frame(camera: simd_quatd(vector: .zero)))
        XCTAssertNil(frame(age: -0.01))
        XCTAssertNil(frame(age: 0.21))
        XCTAssertNil(frame(age: .nan))
    }
}
