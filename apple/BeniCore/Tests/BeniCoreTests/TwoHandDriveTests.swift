import BeniCore
import XCTest

final class TwoHandDriveTests: XCTestCase {
    private typealias Point = SIMD3<Double>
    private var drive = PinchDrive()
    private var now = 10.0
    private let leftID = UUID()
    private var rightID = UUID()
    private var span = Point(0.30, 0, 0)

    private func start(_ mode: PinchDrive.Mode, forward: Point = [0, 0, -1]) {
        drive.select(mode)
        drive.start(hand: .right, forward: forward, now: now)
    }

    // ARKit delivers distinct anchors. Two hands can have the same capture
    // time, and advancing one must never refresh the other.
    private func post(_ side: HandDrive.Side, _ offset: Point, gap: Double = 0.015, age: Double = 0) {
        let origin = Point(0, 1, -0.45) + span * (side == .left ? -0.5 : 0.5)
        drive.observe(.init(side: side, id: side == .left ? leftID : rightID,
                            time: now - age, point: origin + offset, gap: gap), now: now)
    }

    private func frames(_ count: Int, _ left: Point = .zero, _ right: Point = .zero,
                        leftGap: Double = 0.015, rightGap: Double = 0.015) {
        for _ in 0..<count {
            now += 0.03
            post(.left, left, gap: leftGap)
            post(.right, right, gap: rightGap)
        }
    }

    private func stopped(file: StaticString = #filePath, line: UInt = #line) {
        XCTAssertFalse(drive.output.held, file: file, line: line)
        XCTAssertEqual(drive.output.x, 0, file: file, line: line)
        XCTAssertEqual(drive.output.y, 0, file: file, line: line)
    }

    // No opening step. The hands can already be pinching when tracking starts.
    private func pinch(_ left: Point = .zero, _ right: Point = .zero) {
        frames(8, left, right)
        XCTAssertTrue(drive.output.held)
        XCTAssertEqual(drive.output.x, 0, accuracy: 0.001)
        XCTAssertEqual(drive.output.y, 0, accuracy: 0.001)
    }

    private func moving() {
        start(.sticks)
        pinch()
        frames(8, [0, 0, -0.05], [0.04, 0, 0])
        XCTAssertGreaterThan(drive.output.x, 0)
        XCTAssertGreaterThan(drive.output.y, 0)
    }

    func testEitherHandCanPinchFirstAndBothDefineNeutralTogether() {
        for first in [HandDrive.Side.left, .right] {
            start(.wheel)
            frames(14, leftGap: first == .left ? 0.015 : 0.055,
                   rightGap: first == .right ? 0.015 : 0.055)
            stopped()
            XCTAssertEqual(drive.output.leftPinched, first == .left)
            XCTAssertEqual(drive.output.rightPinched, first == .right)
            // Movement before the second pinch must not count as a turn.
            frames(2, [0, 0.025, -0.03], [0, -0.02, -0.03])
            stopped()
            pinch([0, 0.025, -0.03], [0, -0.02, -0.03])
        }
    }

    func testBriefSecondPinchDoesNotStartAndGentleContinuousPinchStaysEngaged() {
        start(.tank)
        frames(2)
        stopped()
        frames(8, rightGap: 0.055)
        stopped()
        pinch()
        for i in 0..<30 {
            let gap = [0.002, 0.03, 0.021, 0.009, 0.027][i % 5]
            frames(1, [0, 0, -0.045], [0, 0, -0.045], leftGap: gap, rightGap: 0.03)
            XCTAssertTrue(drive.output.held)
            XCTAssertEqual(drive.output.x, 0, accuracy: 0.001)
        }
        XCTAssertGreaterThan(drive.output.y, 0)
        now += 0.03
        post(.left, [0, 0, -0.045], gap: 0.045)
        stopped()
    }

    func testWheelMeasuresRotationRelativeToPinchAndSoftensTurnsAtSpeed() {
        start(.wheel)
        // The driver starts with one elbow higher than the other.
        pinch([0, 0.02, 0], [0, -0.02, 0])
        frames(8, [0, 0.07, 0], [0, -0.07, 0])
        let pivot = drive.output.x
        XCTAssertGreaterThan(pivot, 0)
        XCTAssertEqual(drive.output.y, 0)
        for z in [-0.05, -0.10] {
            frames(8, [0, 0.07, z], [0, -0.07, z])
        }
        XCTAssertGreaterThan(drive.output.y, 0.9)
        XCTAssertGreaterThan(drive.output.x, 0)
        XCTAssertLessThan(drive.output.x, pivot)
        for z in [-0.05, 0, 0.05, 0.10] {
            frames(8, [0, 0.02, z], [0, -0.02, z])
        }
        XCTAssertEqual(drive.output.x, 0, accuracy: 0.001)
        XCTAssertLessThan(drive.output.y, -0.9)
        frames(8, [0, -0.03, 0.10], [0, 0.03, 0.10])
        XCTAssertLessThan(drive.output.x, 0)
    }

    func testTankMatchesLeversForStraightTravelAndOpposesThemToPivot() {
        start(.tank)
        pinch()
        for z in [-0.05, -0.10] { frames(8, [0, 0, z], [0, 0, z]) }
        XCTAssertGreaterThan(drive.output.y, 0.9)
        XCTAssertEqual(drive.output.x, 0, accuracy: 0.001)
        frames(8, [0, 0, -0.10], [0, 0, -0.05])
        XCTAssertGreaterThan(drive.output.y, 0)
        XCTAssertGreaterThan(drive.output.x, 0)
        for z in [0, 0.05, 0.10] { frames(8, [0, 0, -0.10], [0, 0, z]) }
        XCTAssertEqual(drive.output.y, 0, accuracy: 0.01)
        XCTAssertGreaterThan(drive.output.x, 0.9)
        for z in [-0.05, 0, 0.05, 0.10] { frames(8, [0, 0, z], [0, 0, -z]) }
        XCTAssertEqual(drive.output.y, 0, accuracy: 0.01)
        XCTAssertLessThan(drive.output.x, -0.9)
        for z in [-0.05, 0, 0.05, 0.10] { frames(8, [0, 0, 0.10], [0, 0, z]) }
        XCTAssertLessThan(drive.output.y, -0.9)
        XCTAssertEqual(drive.output.x, 0, accuracy: 0.01)
    }

    func testTankWaitsForBothLeverSamplesButStopsOnFirstRelease() {
        start(.tank)
        pinch()
        now += 0.03
        post(.right, [0, 0, -0.05])
        XCTAssertEqual(drive.output.x, 0)
        XCTAssertEqual(drive.output.y, 0)
        now += 0.005
        post(.left, [0, 0, -0.05])
        XCTAssertEqual(drive.output.x, 0, accuracy: 0.001)
        XCTAssertGreaterThan(drive.output.y, 0)
        now += 0.025
        post(.right, [0, 0, -0.05], gap: 0.055)
        stopped()
    }

    func testSticksOnlyReadLeftDepthAndRightLateralTravelInStartingFrame() {
        // Looking along +X, the operator's right points along +Z.
        span = [0, 0, 0.30]
        start(.sticks, forward: [0.8, 0.6, 0])
        pinch()
        frames(8, [0, 0.02, 0.04], [0.04, -0.02, 0])
        XCTAssertTrue(drive.output.held)
        XCTAssertEqual(drive.output.x, 0)
        XCTAssertEqual(drive.output.y, 0)
        frames(8, [0.05, 0, 0.04], [0.04, 0, 0])
        XCTAssertGreaterThan(drive.output.y, 0)
        XCTAssertEqual(drive.output.x, 0)
        frames(8, [0, 0, 0.04], [0.04, 0, -0.05])
        XCTAssertEqual(drive.output.y, 0, accuracy: 0.01)
        XCTAssertLessThan(drive.output.x, 0)
        frames(8, .zero, .zero)
        frames(8, [-0.05, 0, 0], [0, 0, 0.04])
        XCTAssertLessThan(drive.output.y, 0)
        XCTAssertGreaterThan(drive.output.x, 0)
    }

    func testEitherHandStopsImmediatelyAndOnlyThatHandNeedsToRepinch() {
        for side in [HandDrive.Side.left, .right] {
            moving()
            now += 0.03
            post(side, .zero, gap: 0.055)
            stopped()
            frames(8, [0, 0, -0.05], [0.04, 0, 0], leftGap: side == .left ? 0.055 : 0.015,
                   rightGap: side == .right ? 0.055 : 0.015)
            stopped()
            pinch([0, 0, -0.05], [0.04, 0, 0])
            frames(8, .zero, .zero)
            XCTAssertLessThan(drive.output.x, 0)
            XCTAssertLessThan(drive.output.y, 0)
        }
    }

    func testModeSwitchAndPauseClearInputEvenWhilePinching() {
        moving()
        drive.select(.tank)
        stopped()
        frames(10)
        stopped()
        drive.start(hand: .right, forward: [0, 0, -1], now: now)
        pinch()
        frames(8, [0, 0, -0.05], [0, 0, -0.05])
        XCTAssertGreaterThan(drive.output.y, 0)
        drive.pause()
        frames(10)
        stopped()
        XCTAssertFalse(drive.output.enabled)
    }

    func testOneHandCannotRenewTheOtherAndSilenceExpiresBoth() {
        moving()
        for _ in 0..<4 {
            now += 0.03
            post(.right, [0.04, 0, 0])
        }
        stopped()
        moving()
        now += 0.11
        drive.expire(now: now)
        stopped()
    }

    func testLossAnchorChangeOrJumpClearsBothAxesAndNeverReplaysPreviousMotion() {
        moving()
        drive.lost(.left)
        stopped()
        pinch([0, 0, -0.05], [0.04, 0, 0])
        moving()
        rightID = UUID()
        frames(1, [0, 0, -0.05], [0.04, 0, 0])
        stopped()
        moving()
        frames(1, [0, 0, 0.06], [0.04, 0, 0])
        stopped()
        for _ in 0..<8 {
            frames(1, [0, 0, 0.06], [0.04, 0, 0])
            XCTAssertEqual(drive.output.x, 0, accuracy: 0.001)
            XCTAssertEqual(drive.output.y, 0, accuracy: 0.001)
        }
    }

    func testInvalidSamplesAndNonAdvancingCaptureTimesFailClosed() {
        moving()
        post(.left, [0, 0, -0.05])
        stopped()
        for age in [0.04, 0.12, -0.02, .nan] {
            moving()
            now += 0.03
            post(.left, [0, 0, -0.05], age: age)
            stopped()
        }
        moving()
        now += 0.03
        post(.right, [.infinity, 0, 0])
        stopped()
        for gap in [Double.nan, -.infinity, -0.01] {
            moving()
            now += 0.03
            post(.left, .zero, gap: gap)
            stopped()
        }
        start(.wheel, forward: [0, 1, 0])
        XCTAssertFalse(drive.output.enabled)
    }
}
