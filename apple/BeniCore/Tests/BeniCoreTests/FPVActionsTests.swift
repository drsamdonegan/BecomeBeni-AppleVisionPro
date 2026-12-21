import XCTest
@testable import BeniCore

final class FPVActionsTests: XCTestCase {
    private let pose = "l-15:42"

    private func cockpit(open: Bool = true) -> FPVActions {
        let actions = FPVActions()
        actions.receive(["actions", "1", "drive"], now: 0)
        actions.tick(now: 0, live: true, picture: true, driving: false)
        if open {
            actions.show()
            actions.receive(["actions", "20", "ready"], now: 0.5)
            actions.tick(now: 0.5, live: true, picture: true, driving: false)
        }
        return actions
    }

    func testEveryMoveNeedsConfirmationAndOnlyOnePoseCarriesIt() {
        for action in FPVAction.allCases where action != .horn {
            let a = cockpit()
            XCTAssertTrue(a.ready)
            a.choose(action, now: 0.55)
            XCTAssertEqual(a.answer(index: 21, pose: pose, now: 0.56), "l0:0 moves")
            a.confirm(now: 0.7)
            XCTAssertEqual(a.answer(index: 22, pose: pose, now: 0.71), "l0:0 " + action.rawValue)
            XCTAssertEqual(a.answer(index: 23, pose: pose, now: 0.72), "l0:0 moves")
            a.receive(["action", "21", action.rawValue, "requested"], now: 0.73)
            XCTAssertTrue(a.waiting)
            a.receive(["action", "22", action.rawValue, "requested"], now: 0.74)
            XCTAssertEqual(a.message, action.title + " requested")
            XCTAssertFalse(a.ready)
            a.close()
            XCTAssertTrue(a.busy)
        }
    }

    func testCancelExpiryAndMissedChallengeNeverSendLater() {
        let a = cockpit()
        a.choose(.jump, now: 0.5)
        a.cancel()
        a.confirm(now: 0.6)
        XCTAssertEqual(a.answer(index: 21, pose: pose, now: 0.61), "l0:0 moves")
        a.choose(.left, now: 0.65)
        a.receive(["actions", "40", "ready"], now: 4.7)
        a.confirm(now: 4.7)
        XCTAssertEqual(a.answer(index: 41, pose: pose, now: 4.71), "l0:0 moves")
        a.choose(.right, now: 4.8)
        a.confirm(now: 4.9)
        a.tick(now: 5.1, live: true, picture: true, driving: false)
        XCTAssertEqual(a.answer(index: 42, pose: pose, now: 5.11), "l0:0 moves")
    }

    func testLostVideoOrTrackingAndDriveCancelBeforeSending() {
        for (live, picture, driving) in [(false, true, false), (true, false, false), (true, true, true)] {
            let a = cockpit()
            a.choose(.back, now: 0.6)
            a.confirm(now: 0.7)
            a.tick(now: 0.71, live: live, picture: picture, driving: driving)
            XCTAssertEqual(a.answer(index: 21, pose: pose, now: 0.72), "lhold")
            a.tick(now: 2, live: true, picture: true, driving: false)
            XCTAssertFalse(a.ready)
            XCTAssertEqual(a.answer(index: 22, pose: pose, now: 2.01), "l0:0 moves")
            a.receive(["actions", "22", "ready"], now: 2.02)
            a.tick(now: 2.03, live: true, picture: true, driving: false)
            XCTAssertTrue(a.ready)
            XCTAssertNil(a.selected)
        }
    }

    func testRejoinAndOutOfOrderStatusCannotArm() {
        let a = cockpit()
        a.choose(.forward, now: 0.6)
        a.receive(["actions", "24", "settle"], now: 0.7)
        a.receive(["actions", "23", "ready"], now: 0.71)
        XCTAssertNil(a.selected)
        XCTAssertFalse(a.ready)
        a.receive(["actions", "25", "ready"], now: 0.75)
        a.choose(.jump, now: 0.8)
        a.confirm(now: 0.9)
        a.reset()
        a.tick(now: 0.93, live: true, picture: true, driving: false)
        a.show()
        XCTAssertFalse(a.open)
        XCTAssertNil(a.answer(index: 1, pose: pose, now: 0.94))
    }

    func testHornKeepsLookAndDoesNotRetryAfterLostReply() {
        let a = cockpit(open: false)
        a.horn(now: 0.1)
        XCTAssertEqual(a.answer(index: 2, pose: pose, now: 0.11), pose + " horn")
        a.horn(now: 0.2)
        XCTAssertNil(a.answer(index: 3, pose: pose, now: 0.21))
        a.tick(now: 1.2, live: true, picture: true, driving: false)
        XCTAssertTrue(a.message.contains("No reply"))
        XCTAssertNil(a.answer(index: 4, pose: pose, now: 1.21))
    }
}
