import BeniCore
import XCTest

final class HandDriveTests: XCTestCase {
    private typealias Point = SIMD3<Double>
    private var drive = HandDrive()
    private var now = 10.0
    private let anchor = UUID()

    // Positions in metres, sampled every 30 ms. The separation changes
    // independently of the midpoint so a pinch alone cannot steer.
    private func frame(_ point: Point = .zero, gap: Double = 0.015,
                       side: HandDrive.Side = .right, id: UUID? = nil,
                       dt: Double = 0.03, age: Double = 0) {
        now += dt
        let offset = Point(0, gap / 2, 0)
        drive.observe(.init(side: side, id: id ?? anchor, time: now - age,
                            thumb: point - offset, index: point + offset), now: now)
    }

    private func stopped(_ phase: HandDrive.Phase, file: StaticString = #filePath, line: UInt = #line) {
        XCTAssertEqual(drive.output.phase, phase, file: file, line: line)
        XCTAssertFalse(drive.output.held, file: file, line: line)
        XCTAssertEqual(drive.output.x, 0, file: file, line: line)
        XCTAssertEqual(drive.output.y, 0, file: file, line: line)
    }

    private func grip(at point: Point = .zero, side: HandDrive.Side = .right, id: UUID? = nil) {
        for _ in 0..<5 { frame(point, gap: 0.05, side: side, id: id) }
        stopped(.ready)
        for _ in 0..<7 { frame(point, side: side, id: id) }
        XCTAssertTrue(drive.output.held)
        XCTAssertEqual(drive.output.x, 0)
        XCTAssertEqual(drive.output.y, 0)
    }

    private func moving() {
        drive.enable(side: .right, forward: [0, 0, -1], now: now)
        grip()
        frame([0.04, 0, -0.04])
        XCTAssertGreaterThan(drive.output.x, 0)
        XCTAssertGreaterThan(drive.output.y, 0)
    }

    func testAlreadyClosedHandShortTapAndMovingPinchCannotStartDrive() {
        frame()
        stopped(.off)
        drive.enable(side: .right, forward: [0, 0, -1], now: now)
        for _ in 0..<12 { frame() }
        stopped(.openFingers)
        for _ in 0..<3 { frame(gap: 0.05) }
        frame()
        stopped(.openFingers)
        for _ in 0..<5 { frame(gap: 0.05) }
        frame(gap: 0.028)
        stopped(.ready)
        for _ in 0..<5 { frame() }
        stopped(.settling)
        frame(gap: 0.05)
        stopped(.openFingers)
        for _ in 0..<5 { frame(gap: 0.05) }
        frame()
        frame([0.03, 0, 0])
        for _ in 0..<10 { frame([0.03, 0, 0]) }
        stopped(.openFingers)
    }

    func testTravelControlsSpeedWithAQuietCentreAndSaturation() {
        drive.enable(side: .right, forward: [0, 0, -1], now: now)
        grip()
        var speeds = [Double]()
        for distance in [0.009, 0.03, 0.055, 0.10, 0.13] {
            frame([0.009, 0, -distance])
            XCTAssertTrue(drive.output.held)
            XCTAssertEqual(drive.output.x, 0)
            speeds.append(DriveInput(x: drive.output.x, y: drive.output.y).throttle)
        }
        XCTAssertEqual(speeds[0], 0)
        XCTAssertGreaterThan(speeds[1], 0)
        XCTAssertLessThan(speeds[1], speeds[2])
        XCTAssertLessThan(speeds[2], speeds[3])
        XCTAssertEqual(speeds[3], 1)
        XCTAssertEqual(speeds[4], 1)
        for z in [-0.08, -0.03, 0.02, 0.07, 0.11] { frame([0, 0, z]) }
        XCTAssertEqual(drive.output.y, -1)
    }

    func testPivotsAndRotatedHorizontalBasisIgnoreHeight() {
        // Facing +X makes +Z the operator's right. The upward angle must
        // neither reduce forward speed nor turn a hand lift into throttle.
        drive.enable(side: .right, forward: [0.6, 0.8, 0], now: now)
        grip()
        frame([0, 0.05, 0])
        XCTAssertEqual(drive.output.y, 0)
        frame([0, 0.05, 0.04])
        frame([0, 0.05, 0.08])
        XCTAssertEqual(drive.output.x, 1)
        XCTAssertEqual(drive.output.y, 0)
        for z in [0.04, 0, -0.04, -0.08] { frame([0, 0.05, z]) }
        XCTAssertEqual(drive.output.x, -1)
        frame([0.055, 0.05, -0.08])
        XCTAssertEqual(drive.output.x, -1)
        XCTAssertEqual(drive.output.y, 0.5, accuracy: 1e-9)
    }

    func testReleaseIsImmediateAndEachGripDefinesItsOwnCentre() {
        moving()
        frame([0.04, 0, -0.04], gap: 0.029)
        XCTAssertTrue(drive.output.held)
        frame([0.04, 0, -0.04], gap: 0.04)
        stopped(.openFingers)
        grip(at: [-0.3, 1, -0.45])
        frame([-0.34, 1, -0.41])
        XCTAssertLessThan(drive.output.x, 0)
        XCTAssertLessThan(drive.output.y, 0)
        drive.pause()
        frame()
        stopped(.off)
    }

    func testOnlySelectedHandCanDriveAndAnchorReplacementRequiresOpening() {
        drive.enable(side: .left, forward: [0, 0, -1], now: now)
        for _ in 0..<5 { frame(gap: 0.05) }
        stopped(.findHand)
        grip(side: .left)
        frame([0.04, 0, 0], side: .left)
        let before = drive.output
        let other = UUID()
        frame(gap: 0.05, side: .right, id: other)
        XCTAssertEqual(drive.output, before)
        for _ in 0..<8 { frame(side: .left, id: other) }
        stopped(.openFingers)
        grip(side: .left, id: other)
        drive.enable(side: .right, forward: [0, 0, -1], now: now)
        stopped(.findHand)
        frame()
        stopped(.openFingers)
    }

    func testOtherHandAndRepeatedPollsCannotRenewAStalePinch() {
        moving()
        for _ in 0..<3 { frame(side: .left) }
        drive.expire(now: now)
        XCTAssertTrue(drive.output.held)
        frame(side: .left)
        stopped(.findHand)
        for _ in 0..<8 { frame() }
        stopped(.openFingers)
        grip()
        // Even without an intervening poll, the next good reading must
        // notice a gap and reject a pinch that was held through it.
        frame(dt: 0.12)
        stopped(.openFingers)
    }

    func testLossAndNonAdvancingTimestampsRequireFreshOpen() {
        moving()
        drive.observe(nil, now: now)
        stopped(.findHand)
        for _ in 0..<8 { frame() }
        stopped(.openFingers)
        grip()
        frame(dt: 0)
        stopped(.findHand)
        moving()
        frame(age: 0.05)
        stopped(.findHand)
        moving()
        frame(age: -0.02)
        stopped(.findHand)
        moving()
        frame(dt: 0.18, age: 0.12)
        stopped(.findHand)
    }

    func testJumpAndExcessiveTotalTravelLatchUntilRelease() {
        moving()
        frame([0.11, 0, -0.04])
        stopped(.outOfRange)
        frame()
        stopped(.outOfRange)
        grip()
        for x in [0.05, 0.10, 0.15, 0.19] { frame([x, 0, 0]) }
        XCTAssertTrue(drive.output.held)
        frame([0.21, 0, 0])
        stopped(.outOfRange)
        grip()
    }

    func testMalformedInputsFailClosed() {
        for point: Point in [[0, 1, 0], [.nan, 0, -1], [0, .infinity, -1], [.greatestFiniteMagnitude, 0, 0]] {
            drive.enable(side: .right, forward: point, now: now)
            stopped(.off)
        }
        for point: Point in [[.nan, 0, 0], [0, .infinity, 0], [0, 0, .greatestFiniteMagnitude]] {
            moving()
            frame(point)
            stopped(.findHand)
        }
        moving()
        frame(gap: 0.25)
        stopped(.findHand)
        moving()
        frame(age: .nan)
        stopped(.findHand)
        moving()
        drive.expire(now: .infinity)
        stopped(.findHand)
    }
}
