import XCTest
@testable import BeniCore

/// Fast: Beni's sport gear in bits 54-55, believed only from Beni's own status, full at 80% of the reach.
final class BeniSportTests: XCTestCase {
    private let tools = BeniPilotTests()

    /// A Beni that reports the gear it was sent, and `speed` in cm/s.
    private struct Robot {
        var takesSport = true, foldsOnSport = false, speed: Int32 = 0, roll: Int32 = 0
        var words: [UInt64] = []
        var gear: UInt32 { words.last.map { UInt32($0 >> 54 & 3) } ?? 0 }
    }

    private func throttle(_ w: UInt64) -> Int { Int(w & 0x7FF) - 1000 }
    private func turn(_ w: UInt64) -> Int { Int(w >> 11 & 0x7FF) - 1000 }
    private func gear(_ w: UInt64) -> Int { Int(w >> 54 & 3) }

    private func drive(_ pilot: inout BeniPilot, _ robot: inout Robot, _ from: Double, _ seconds: Double,
                       push: (left: Int, right: Int)? = nil) -> (end: Double, words: [UInt64]) {
        let first = robot.words.count
        for i in 0..<Int((seconds * 100).rounded()) {
            let now = from + Double(i) * 0.01
            if i % 5 == 0 {
                var s = tools.good(now, state: robot.foldsOnSport && robot.gear == 2 ? 0 : 3)
                s.speedGear = robot.takesSport ? robot.gear : 0
                s.velocity = robot.speed
                s.rollTenths = robot.roll
                pilot.observe(s)
            }
            pilot.pose(at: now, pitchTenths: 0, yawTenths: 0, push: push, now: now)
            if let b = pilot.tick(now, pictureAt: now, held: false) {
                robot.words.append(b.enumerated().reduce(UInt64(0)) { $0 | UInt64($1.element) << (8 * UInt64($1.offset)) })
            }
        }
        return (from + seconds, Array(robot.words[first...]))
    }

    func testThePushBuildsSlowlyAndIsFullAtEightyPercent() {
        XCTAssertEqual(BeniSport.counts(0.80, curve: 2), 1000)
        XCTAssertEqual(BeniSport.counts(1, curve: 2), 1000)
        XCTAssertLessThan(BeniSport.counts(0.79, curve: 2), 1000)
        XCTAssertEqual(BeniSport.counts(0.40, curve: 2), 160, "half of the way there is an eighth of the speed")
        XCTAssertEqual(BeniSport.counts(0, curve: 2), 0)
        let all = (0...100).map { BeniSport.counts(Double($0) / 100, curve: 2) }
        XCTAssertEqual(all, all.sorted())
    }

    func testBeniIsAskedAtRestAndAPushThenDrivesInSport() {
        var pilot = BeniPilot(), robot = Robot()
        pilot.begin()
        var r = drive(&pilot, &robot, 0, 8)
        XCTAssertEqual(pilot.sportCheck, .confirmed)
        XCTAssertTrue(robot.words.contains { gear($0) == 2 })
        XCTAssertTrue(robot.words.allSatisfy { throttle($0) == 0 })
        XCTAssertEqual(gear(robot.words.last!), 0, "back in the everyday gear at rest")
        // 80% of 25 cm, past the 8 mm dead band
        r = drive(&pilot, &robot, r.end, 2, push: (202, 202))
        XCTAssertEqual(throttle(r.words.last!), 1000)
        XCTAssertEqual(gear(r.words.last!), 2)
        XCTAssertEqual(r.words.last! >> 56 & 3, 1, "avoidance as chosen, never jumping by itself")
        XCTAssertTrue(r.words.allSatisfy { throttle($0) == 0 || gear($0) == 2 })
        XCTAssertLessThan(throttle(r.words[15]), 400, "0.3 s in")
        r = drive(&pilot, &robot, r.end, 1)
        XCTAssertTrue(r.words.allSatisfy { throttle($0) == 0 })
        // backward is as before: everyday gear, full at the whole reach
        r = drive(&pilot, &robot, r.end, 1, push: (-250, -250))
        XCTAssertEqual(throttle(r.words.last!), -1000)
        XCTAssertEqual(gear(r.words.last!), 0)
        XCTAssertTrue(robot.words.allSatisfy { $0 & (1 << 58 | 1 << 62) == 0 })
    }

    func testBeniBrakesInSportBeforeTheGearChanges() {
        var pilot = BeniPilot(), robot = Robot()
        pilot.begin()
        var r = drive(&pilot, &robot, 0, 8)
        robot.speed = 600
        r = drive(&pilot, &robot, r.end, 2, push: (250, 250))
        r = drive(&pilot, &robot, r.end, 1, push: (-250, -250))
        XCTAssertTrue(r.words.dropFirst().allSatisfy { throttle($0) == 0 && gear($0) == 2 })
        robot.speed = 20
        r = drive(&pilot, &robot, r.end, 1, push: (-250, -250))
        XCTAssertEqual(throttle(r.words.last!), -1000)
        XCTAssertEqual(gear(r.words.last!), 0)
    }

    func testAnUnansweredGearIsAskedOnceAndFastFallsBack() {
        var pilot = BeniPilot(), robot = Robot()
        robot.takesSport = false
        pilot.begin()
        var r = drive(&pilot, &robot, 0, 9)
        XCTAssertEqual(pilot.fastOff, "refused")
        r = drive(&pilot, &robot, r.end, 1, push: (250, 250))
        XCTAssertEqual(throttle(r.words.last!), 1000)
        XCTAssertTrue(r.words.allSatisfy { gear($0) == 0 })
    }

    func testABeniThatSitsDownWhenAskedIsNeverAskedAgain() {
        var pilot = BeniPilot(), robot = Robot()
        robot.takesSport = false
        robot.foldsOnSport = true
        pilot.begin()
        var r = drive(&pilot, &robot, 0, 9)
        XCTAssertEqual(pilot.fastOff, "refused")
        XCTAssertTrue(robot.words.allSatisfy { throttle($0) == 0 })
        pilot.linkLost()
        let asked = robot.words.count
        r = drive(&pilot, &robot, r.end, 12)
        XCTAssertGreaterThan(robot.words.count, asked)
        XCTAssertTrue(robot.words[asked...].allSatisfy { gear($0) == 0 })
    }

    func testALeanFaultInSportTurnsFastOffForTheRun() {
        var pilot = BeniPilot(), robot = Robot()
        pilot.begin()
        var r = drive(&pilot, &robot, 0, 8)
        r = drive(&pilot, &robot, r.end, 1, push: (250, 250))
        XCTAssertEqual(gear(r.words.last!), 2)
        robot.roll = 600
        r = drive(&pilot, &robot, r.end, 4, push: (250, 250))
        XCTAssertEqual(pilot.fastOff, "fault")
        robot.roll = 0
        r = drive(&pilot, &robot, r.end, 9)
        XCTAssertEqual(pilot.state, .running)
        r = drive(&pilot, &robot, r.end, 1, push: (250, 250))
        XCTAssertEqual(gear(r.words.last!), 0)
    }

    func testTurningIsGentlerAtSpeed() {
        XCTAssertEqual(BeniSport.turn(500, at: 1000), 200)
        XCTAssertEqual(BeniSport.turn(-500, at: 0), -500)
    }

    func testTheGearIsReadFromTheManualState() {
        var s = BeniStatus()
        func mode(_ state: [UInt8]) -> [UInt8] { Protobuf.bytes(2, Protobuf.u32(1, 1) + Protobuf.bytes(7, state)) }
        var state = [UInt8](repeating: 0, count: 14)
        state[3] = 2
        XCTAssertTrue(s.update(topic: BeniStatus.modeTopic, plain: mode(state), at: 1))
        XCTAssertEqual(s.speedGear, 2)
        XCTAssertTrue(s.update(topic: BeniStatus.modeTopic, plain: mode([2]), at: 2))
        XCTAssertNil(s.speedGear)
    }
}
