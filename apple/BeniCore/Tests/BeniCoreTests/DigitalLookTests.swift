import Foundation
import XCTest
@testable import BeniCore

final class DigitalLookTests: XCTestCase {
    private func pose(_ yaw: Double, _ pitch: Double = 0) -> SIMD3<Double> {
        let y = yaw * .pi / 180, p = pitch * .pi / 180
        return [sin(y) * cos(p), sin(p), -cos(y) * cos(p)]
    }

    func testOnlyReadOnlyPreviewAllowsDigitalLook() {
        var status = StatusPacket()
        XCTAssertFalse(DigitalLook.available(for: nil))
        for link in [LinkState.disconnected, .connecting, .ready, .aimOnly, .preview] {
            status.linkState = link
            status.cameraMode = nil
            XCTAssertEqual(DigitalLook.available(for: status), link == .preview)
            for mode in CameraModeState.allCases {
                status.cameraMode = mode
                XCTAssertEqual(DigitalLook.available(for: status), link == .preview && mode == .unavailable)
            }
        }
        status.cameraMode = .unavailable
        status.safetyState = .driving
        XCTAssertFalse(DigitalLook.available(for: status))
    }

    func testSmallHeadTurnsPanRelativeToFirstPoseAcrossYawWrap() {
        var look = DigitalLook()
        let centre = look.update(forward: pose(178, -10), flipped: false)
        XCTAssertEqual(centre.scale, [0.8, 0.8])
        XCTAssertEqual(Double(centre.offset.x), 0.1, accuracy: 0.00001)
        XCTAssertEqual(Double(centre.offset.y), 0.1, accuracy: 0.00001)
        let rightUp = look.update(forward: pose(-174.5, -5), flipped: false)
        XCTAssertEqual(Double(rightUp.offset.x), 0.15, accuracy: 0.00001)
        XCTAssertEqual(Double(rightUp.offset.y), 0.05, accuracy: 0.00001)
        let flipped = look.update(forward: pose(-174.5, -5), flipped: true)
        XCTAssertEqual(flipped.offset.x, rightUp.offset.x)
        XCTAssertEqual(Double(flipped.offset.y), 0.15, accuracy: 0.00001)
        XCTAssertEqual(look.update(forward: pose(-174.5, -5), flipped: true, recenter: true), centre)
    }

    func testMeasuredCentresMatchIndependentOpenCVProjection() {
        // cv2.projectPoints with the native 15 Dec paired-camera matrix.
        var look = DigitalLook()
        let samples: [(Double, Double, Double, Double)] = [
            (0, 0, 481.517984, 370.170335), (5, 0, 523.635628, 370.170335),
            (-5, 0, 439.400339, 370.170335), (0, 5, 481.517984, 328.075280),
            (0, -5, 481.517984, 412.265390), (8, 5, 549.172235, 327.663519),
            (-8, -5, 413.863733, 412.677151), (10, -7, 566.396131, 430.154474)
        ]
        for (yaw, pitch, x, y) in samples {
            let crop = look.update(forward: pose(yaw, pitch), flipped: false, measured: true)
            XCTAssertEqual(crop.scale, [0.8, 0.8])
            let uv = crop.offset + crop.scale / 2
            XCTAssertEqual(Double(uv.x) * 960 - 0.5, x, accuracy: 0.001)
            XCTAssertEqual(Double(uv.y) * 720 - 0.5, y, accuracy: 0.001)
        }
    }

    func testReplayUsesTheMeasuredAxisAndKeepsPitchDigital() throws {
        // Native centre pixels from independent OpenCV projection through
        // the full held-left rotation, not the right-axis approximation.
        let rays: [(Double, Double, Double, Double)] = [
            (-27.814, 5, 436.45157, 342.06499), (-27.814, 0, 440.56680, 384.06184),
            (-27.814, -5, 444.69816, 426.20738), (-22.814, 5, 478.31076, 338.05274),
            (-22.814, 0, 482.48512, 379.88341), (-22.814, -5, 486.67421, 421.86169),
            (-17.814, 5, 520.13820, 333.72272), (-17.814, 0, 524.40337, 375.70459),
            (-17.814, -5, 528.68211, 417.83541)
        ]
        for (yaw, pitch, x, y) in rays {
            let crop = try XCTUnwrap(DigitalLook.replayCrop(forward: pose(yaw, pitch),
                                                            observedPanDegrees: -23.589))
            let uv = crop.offset + crop.scale / 2
            XCTAssertEqual(crop.scale, [0.8, 0.8])
            XCTAssertLessThan(hypot(Double(uv.x) * 960 - 0.5 - x, Double(uv.y) * 720 - 0.5 - y), 0.43)
        }
        let right = try XCTUnwrap(DigitalLook.replayCrop(forward: pose(18.325),
                                                         observedPanDegrees: 18.922153))
        let uv = right.offset + right.scale / 2
        XCTAssertEqual(Double(uv.x) * 960 - 0.5, 481.05478, accuracy: 0.001)
        XCTAssertEqual(Double(uv.y) * 720 - 0.5, 375.91262, accuracy: 0.001)
    }

    func testReplayRejectsMissingPoseAndUnreachableCrops() {
        for pan: Double? in [nil, .nan, .infinity, 19, -24] {
            XCTAssertNil(DigitalLook.replayCrop(forward: pose(0), observedPanDegrees: pan))
        }
        for f: SIMD3<Double>? in [nil, .zero, [.nan, 0, -1], [0, 0, 1],
                                  pose(12), pose(-12), pose(0, 10), pose(0, -8)] {
            XCTAssertNil(DigitalLook.replayCrop(forward: f, observedPanDegrees: 0))
        }
        // One frame still facing forward cannot show a 22° turn at 1.25×.
        XCTAssertNil(DigitalLook.replayCrop(forward: pose(-22.814), observedPanDegrees: 0))
        var viewer = DigitalLook()
        for f in [pose(0), pose(5, 5), pose(-5, -5)] {
            let live = viewer.update(forward: f, flipped: false, measured: true)
            XCTAssertEqual(live, DigitalLook.replayCrop(forward: f, observedPanDegrees: 0))
        }
    }

    func testMeasuredToggleWrapFlipResetAndTrackingLoss() {
        var look = DigitalLook()
        let centre = look.update(forward: pose(178, -4), flipped: false, measured: true)
        let turn = look.update(forward: pose(-177, 1), flipped: false, measured: true)
        XCTAssertGreaterThan(turn.offset.x, centre.offset.x)
        XCTAssertLessThan(turn.offset.y, centre.offset.y)
        XCTAssertEqual(look.update(forward: pose(-177, -9), flipped: true, measured: true), turn)
        let original = look.update(forward: pose(-177, 1), flipped: false)
        XCTAssertEqual(original.offset.x, 0.133333, accuracy: 1e-6)
        XCTAssertEqual(original.offset.y, 0.05, accuracy: 1e-6)
        XCTAssertEqual(look.update(forward: pose(-177, 1), flipped: false, measured: true), turn)
        XCTAssertEqual(look.update(forward: nil, flipped: false, measured: true), .full)
        XCTAssertEqual(look.update(forward: pose(110, 8), flipped: false, measured: true), centre)
        XCTAssertEqual(look.update(forward: pose(20), flipped: false, recenter: true, measured: true), centre)
    }

    func testMeasuredCropClipsAtAllFourEdgesForLargeTurns() {
        var look = DigitalLook()
        _ = look.update(forward: pose(0), flipped: false, measured: true)
        for yaw in [-179.0, -12, 12, 179] {
            for pitch in [-89.0, -10, 10, 89] {
                let crop = look.update(forward: pose(yaw, pitch), flipped: false, measured: true)
                XCTAssertEqual(crop.offset.x, yaw < 0 ? 0 : 0.2, accuracy: 1e-6)
                XCTAssertEqual(crop.offset.y, pitch > 0 ? 0 : 0.2, accuracy: 1e-6)
                XCTAssertTrue(crop.offset.x + crop.scale.x <= 1 && crop.offset.y + crop.scale.y <= 1)
            }
        }
    }

    func testPanningNeverSamplesBeyondFrame() {
        var look = DigitalLook()
        _ = look.update(forward: pose(0), flipped: false)
        for yaw in [-160.0, -15, 15, 160] {
            for pitch in [-80.0, -10, 10, 80] {
                let crop = look.update(forward: pose(yaw, pitch), flipped: false)
                let farEdge = crop.offset + crop.scale
                XCTAssertTrue(crop.offset.x >= 0 && crop.offset.y >= 0)
                XCTAssertTrue(farEdge.x <= 1 && farEdge.y <= 1)
                XCTAssertEqual(Double(yaw < 0 ? crop.offset.x : farEdge.x), yaw < 0 ? 0 : 1, accuracy: 1e-6)
                XCTAssertEqual(Double(pitch > 0 ? crop.offset.y : farEdge.y), pitch > 0 ? 0 : 1, accuracy: 1e-6)
                XCTAssertEqual(crop.scale, [0.8, 0.8])
            }
        }
    }

    func testVisibleLabelsMatchPhysicalHeadsetGrid() {
        // Label centres in the same top-origin 1024 × 768 space as Grid.image().
        // A wearer confirmed these directions on Vision Pro with build 9 reversed.
        let labels = ["UP": SIMD2<Float>(512, 39), "DOWN": SIMD2<Float>(512, 729),
                      "LEFT": SIMD2<Float>(51, 384), "RIGHT": SIMD2<Float>(973, 384)]
        var look = DigitalLook()
        func visible(_ yaw: Double, _ pitch: Double, reverse: Bool = false) -> Set<String> {
            let crop = look.update(forward: pose(yaw, pitch), flipped: reverse)
            let size = SIMD2<Float>(1024, 768)
            let start = crop.offset * size
            let end = (crop.offset + crop.scale) * size
            return Set(labels.compactMap { name, p in
                (start.x...end.x).contains(p.x) && (start.y...end.y).contains(p.y) ? name : nil
            })
        }
        XCTAssertEqual(visible(0, 0), [])
        XCTAssertEqual(visible(0, 10), ["UP"])
        XCTAssertEqual(visible(0, -10), ["DOWN"])
        XCTAssertEqual(visible(-15, 0), ["LEFT"])
        XCTAssertEqual(visible(15, 0), ["RIGHT"])
        XCTAssertEqual(visible(15, 10, reverse: true), ["RIGHT", "DOWN"])
    }

    func testLostOrInvalidPoseReturnsFullFrameAndClearsCentre() {
        var look = DigitalLook()
        let centre = look.update(forward: pose(0), flipped: false)
        let invalid: [SIMD3<Double>?] = [nil, .zero, [.nan, 0, 1], [0, 1, 0], [0, 0, 2]]
        for value in invalid {
            _ = look.update(forward: pose(20), flipped: false)
            XCTAssertEqual(look.update(forward: value, flipped: false), .full)
            XCTAssertEqual(look.update(forward: pose(-25), flipped: false), centre)
        }
    }
}
