import BeniCore
import XCTest

final class LiveTankTests: XCTestCase {
    private var drive = LiveTankDrive()
    private var now = 10.0
    private let leftID = UUID(), rightID = UUID()

    private func start() {
        drive.start(forward: [0, 0, -1], now: now)
    }

    // Positive travel is forward. The two anchors can arrive at different times.
    private func post(_ side: HandDrive.Side, _ travel: Double = 0, gap: Double = 0.015,
                      age: Double = 0, id: UUID? = nil, reportedSide: HandDrive.Side? = nil) {
        let left = side == .left
        let point = SIMD3<Double>(left ? -0.15 : 0.15, 1, -0.45 - travel)
        let sample = PinchDrive.Sample(side: reportedSide ?? side, id: id ?? (left ? leftID : rightID),
                                      time: now - age, point: point, gap: gap)
        drive.observe(side, sample, now: now)
    }

    private func frames(_ count: Int, _ left: Double = 0, _ right: Double = 0,
                        leftGap: Double = 0.015, rightGap: Double = 0.015) {
        for _ in 0..<count {
            now += 0.025
            post(.left, left, gap: leftGap)
            post(.right, right, gap: rightGap)
        }
    }

    private func stopped(file: StaticString = #filePath, line: UInt = #line) {
        let out = drive.output
        XCTAssertFalse(out.held, file: file, line: line)
        XCTAssertEqual(out.x, 0, file: file, line: line)
        XCTAssertEqual(out.y, 0, file: file, line: line)
        XCTAssertEqual(out.request(scale: 1), DriveInput(), file: file, line: line)
    }

    private func engage() {
        start()
        frames(1, leftGap: 0.040, rightGap: 0.040)
        frames(10)
        XCTAssertTrue(drive.output.held)
        XCTAssertEqual(drive.output.request(scale: 1), DriveInput())
    }

    private func moving() {
        engage()
        frames(8, 0.05, 0.05)
        XCTAssertGreaterThan(drive.output.request(scale: 1).throttle, 0)
    }

    private func latchedStop(file: StaticString = #filePath, line: UInt = #line) {
        stopped(file: file, line: line)
        XCTAssertFalse(drive.output.enabled, file: file, line: line)
        // Even a valid release and pinch after a fault requires a new Start.
        frames(1, leftGap: 0.05, rightGap: 0.05)
        frames(10)
        frames(6, 0.04, 0.04)
        stopped(file: file, line: line)
        XCTAssertFalse(drive.output.enabled, file: file, line: line)
    }

    func testEachHandMustReleaseOnceAfterStartButTheyCanPinchInEitherOrder() {
        for first in HandDrive.Side.allCases {
            start()
            frames(10)
            stopped()
            // One released sample suffices. The two hands need not open together.
            frames(1, leftGap: first == .left ? 0.045 : 0.015, rightGap: first == .right ? 0.045 : 0.015)
            frames(10)
            stopped()
            frames(1, leftGap: first == .right ? 0.045 : 0.015, rightGap: first == .left ? 0.045 : 0.015)
            frames(2)
            stopped()
            frames(8)
            XCTAssertTrue(drive.output.held)
            XCTAssertEqual(drive.output.request(scale: 1), DriveInput())
            drive.pause()
        }
    }

    func testBothLeversDriveReverseArcAndPivot() {
        engage()
        frames(8, 0.06, 0.06)
        XCTAssertGreaterThan(drive.output.left, 0)
        XCTAssertGreaterThan(drive.output.right, 0)
        XCTAssertGreaterThan(drive.output.request(scale: 1).throttle, 0)
        XCTAssertEqual(drive.output.x, 0, accuracy: 0.001)
        frames(8, 0.06, 0)
        XCTAssertGreaterThan(drive.output.y, 0)
        XCTAssertGreaterThan(drive.output.x, 0)
        frames(8, 0.06, -0.06)
        XCTAssertGreaterThan(drive.output.request(scale: 1).yaw, 0)
        XCTAssertEqual(drive.output.y, 0, accuracy: 0.001)
        frames(8)
        frames(8, -0.06, 0.06)
        XCTAssertLessThan(drive.output.request(scale: 1).yaw, 0)
        XCTAssertEqual(drive.output.y, 0, accuracy: 0.001)
        frames(8)
        frames(8, -0.06, -0.06)
        XCTAssertLessThan(drive.output.request(scale: 1).throttle, 0)
        XCTAssertEqual(drive.output.x, 0, accuracy: 0.001)
    }

    func testEitherReleaseStopsBeforeTheNextPairAndOnlyThatHandMustRepinch() {
        for side in HandDrive.Side.allCases {
            moving()
            now += 0.01
            post(side, 0.05, gap: 0.05)
            stopped()
            XCTAssertTrue(drive.output.enabled)
            frames(10, 0.05, 0.05)
            XCTAssertTrue(drive.output.held)
            XCTAssertEqual(drive.output.request(scale: 1), DriveInput())
            frames(8)
            XCTAssertLessThan(drive.output.y, 0)
            drive.pause()
        }
    }

    func testPauseAndTrackingLossRequireStartAndFreshRelease() {
        moving()
        drive.pause()
        latchedStop()
        moving()
        drive.observe(.right, nil, now: now)
        latchedStop()
        start()
        frames(12)
        stopped()
        frames(1, leftGap: 0.05, rightGap: 0.05)
        frames(10)
        XCTAssertTrue(drive.output.held)
    }

    func testAnchorReplacementOrMisroutedHandDisarms() {
        moving()
        now += 0.02
        post(.left, 0.05, id: UUID())
        latchedStop()
        moving()
        now += 0.02
        post(.right, 0.05, reportedSide: .left)
        latchedStop()
    }

    func testMalformedOrOutOfOrderSamplesDisarm() {
        moving()
        post(.right, 0.05) // repeated timestamp
        latchedStop()
        for age in [0.04, -0.01, 0.12, .nan] {
            moving()
            now += 0.02
            post(.left, 0.05, age: age)
            latchedStop()
        }
        moving()
        now += 0.02
        post(.left, .infinity)
        latchedStop()
        moving()
        now += 0.02
        post(.right, 0.05, gap: .nan)
        latchedStop()
    }

    func testSingleJumpAndCumulativeTravelBeyondLimitDisarm() {
        moving()
        now += 0.025
        post(.left, 0.14)
        latchedStop()

        engage()
        for step in 1...4 {
            frames(3, 0.06 * Double(step), 0)
            XCTAssertTrue(drive.output.held)
        }
        frames(1, 0.26, 0)
        latchedStop()
    }

    func testSkewedPairCannotStartMotionEvenWhenBothSamplesAreRecent() {
        engage()
        now += 0.01
        post(.left, 0.06)
        now += 0.06
        post(.right, 0.06)
        XCTAssertEqual(drive.output.request(scale: 1), DriveInput())
        XCTAssertEqual(drive.output.x, 0)
        XCTAssertEqual(drive.output.y, 0)
    }

    func testOneHandCannotRenewMotionDuringSilenceFromTheOther() {
        moving()
        for _ in 0..<5 {
            now += 0.025
            post(.right, 0.05)
            drive.expire(now: now)
        }
        latchedStop()
    }

    func testExpiryUsesOldestSampleOfAppliedPairEvenAfterUnpairedUpdate() {
        moving()
        now += 0.015
        post(.left, 0.05)
        let oldest = now
        now += 0.04
        post(.right, 0.05)
        XCTAssertGreaterThan(drive.output.y, 0)
        now += 0.03
        post(.left, 0.05)
        // At this instant the latest individual readings are 31 and 61 ms
        // old, but the last applied command used a 101 ms old left sample.
        now = oldest + 0.101
        drive.expire(now: now)
        latchedStop()
    }
}
