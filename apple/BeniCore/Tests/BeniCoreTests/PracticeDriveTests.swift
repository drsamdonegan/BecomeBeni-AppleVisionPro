import BeniCore
import XCTest

final class PracticeDriveTests: XCTestCase {
    private typealias Point = SIMD3<Double>
    private var drive = PinchDrive()
    private let left = UUID(), right = UUID()
    private var now = 1.0

    private func start(_ mode: PinchDrive.Mode, hand: HandDrive.Side = .left) {
        drive.select(mode)
        drive.start(hand: hand, forward: [0, 0, -1], now: now)
    }

    private func frames(_ count: Int, _ l: Point = .zero, _ r: Point = .zero,
                        leftGap: Double = 0.015, rightGap: Double = 0.015) {
        for _ in 0..<count {
            now += 0.02
            drive.observe(.init(side: .left, id: left, time: now, point: Point(-0.15, 1, -0.4) + l,
                                gap: leftGap), now: now)
            drive.observe(.init(side: .right, id: right, time: now, point: Point(0.15, 1, -0.4) + r,
                                gap: rightGap), now: now)
        }
    }

    private var request: DriveInput { drive.output.request(scale: 1) }

    func testEveryStyleStartsFromDirectPinchAndResetsOnChange() {
        XCTAssertEqual(drive.mode, .tank)
        for mode in PinchDrive.Mode.allCases + [.wheel] {
            drive.select(mode)
            XCTAssertFalse(drive.output.enabled)
            frames(12)
            XCTAssertEqual(request, DriveInput())
            drive.start(hand: .left, forward: [0, 0, -1], now: now)
            frames(10)
            XCTAssertTrue(drive.output.held)
            XCTAssertEqual(request, DriveInput())
            frames(4, [0, 0, -0.05], [0, 0, -0.05])
            XCTAssertGreaterThan(request.throttle, 0)
            XCTAssertEqual(request.yaw, 0)
            frames(1, leftGap: 0.045)
            XCTAssertFalse(drive.output.held)
            XCTAssertEqual(request, DriveInput())
        }
    }

    func testSticksCanHoldFullThrottleAndSteeringAndOnlyScaleThrottle() {
        start(.sticks)
        frames(10)
        frames(4, [0, 0, -0.055], [0.04, 0, 0])
        frames(6, [0, 0, -0.11], [0.09, 0, 0])
        let move = drive.output.request(scale: 0.6)
        XCTAssertEqual(move.throttle, 0.6)
        XCTAssertEqual(move.yaw, 1)
        drive.lost(.right)
        XCTAssertFalse(drive.output.rightTracked)
        XCTAssertTrue(drive.output.leftTracked)
        XCTAssertEqual(request, DriveInput())
    }

    func testSoloUsesOnlySelectedHandAndAcceptsFullContact() {
        for hand in HandDrive.Side.allCases {
            start(.pinch, hand: hand)
            frames(12, leftGap: hand == .left ? 0.05 : 0, rightGap: hand == .right ? 0.05 : 0)
            XCTAssertFalse(drive.output.held)
            frames(10, leftGap: 0, rightGap: 0)
            frames(4, [0, 0, 0.05], [0, 0, -0.05])
            drive.lost(hand == .left ? .right : .left)
            XCTAssertTrue(drive.output.held)
            XCTAssertTrue(hand == .left ? request.throttle < 0 : request.throttle > 0)
            drive.expire(now: now + 0.12)
            XCTAssertEqual(request, DriveInput())
        }
    }

    func testSystemPinchBridgesUncertainFingertipsAndEndsImmediately() {
        start(.wheel)
        // No ARKit contact is inferred for either hand at these separations.
        frames(10, leftGap: 0.033, rightGap: 0.033)
        XCTAssertFalse(drive.output.held)
        drive.systemPinch(.left, active: true, now: now)
        frames(10, leftGap: 0.033, rightGap: 0.033)
        XCTAssertFalse(drive.output.held)
        drive.systemPinch(.right, active: true, now: now)
        frames(10, leftGap: 0.033, rightGap: 0.033)
        frames(5, [0, 0, -0.05], [0, 0, -0.05], leftGap: 0.042, rightGap: 0.042)
        XCTAssertGreaterThan(request.throttle, 0)
        drive.systemPinch(.left, active: false, now: now)
        XCTAssertEqual(request, DriveInput())
        XCTAssertTrue(drive.output.rightPinched)
        XCTAssertFalse(drive.output.leftPinched)
        frames(4) // Delayed estimates of the last closed pose cannot undo a release.
        XCTAssertFalse(drive.output.leftPinched)
        drive.systemPinch(.left, active: true, now: now)
        frames(10)
        XCTAssertTrue(drive.output.held)
        XCTAssertEqual(request, DriveInput())
    }

    func testSystemPinchCannotBypassTrackingExpiryAndPause() {
        start(.pinch)
        drive.systemPinch(.left, active: true, now: now)
        XCTAssertFalse(drive.output.held)
        frames(10, leftGap: 0.033)
        XCTAssertTrue(drive.output.held)
        now += 0.11
        drive.expire(now: now)
        XCTAssertFalse(drive.output.held)
        frames(12, leftGap: 0.033)
        XCTAssertFalse(drive.output.held)
        drive.pause()
        drive.systemPinch(.left, active: true, now: now)
        frames(10)
        XCTAssertFalse(drive.output.enabled)
    }

    func testTinyPalmWobbleAndTipNoiseDoNotMoveMap() {
        for mode in PinchDrive.Mode.allCases {
            start(mode)
            frames(10)
            for i in 0..<50 {
                let d = i.isMultiple(of: 2) ? 0.004 : -0.004
                frames(1, [d, d, d], [-d, -d, -d], leftGap: 0.03 + d, rightGap: 0.028 - d)
                XCTAssertTrue(drive.output.held)
                XCTAssertEqual(request, DriveInput())
            }
        }
    }
}
