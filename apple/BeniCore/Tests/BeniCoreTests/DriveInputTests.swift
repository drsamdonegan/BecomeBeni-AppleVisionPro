import BeniCore
import XCTest

final class DriveInputTests: XCTestCase {
    func testAllDirectionsWhileLookingAndOnRelease() {
        var builder = ControlBuilder()
        for x in [-1.0, 0, 1] {
            for y in [-1.0, 0, 1] {
                let input = DriveInput(x: x, y: y)
                var expected: ControlPacket?
                for pan in [-1.0, 0, 1] {
                    for tilt in [-1.0, 0, 1] {
                        let sticks = input.sticks(held: true, armed: false, pan: pan, tilt: tilt)
                        let packet = builder.next(sticks: sticks, permission: .drive,
                                                  requestKeyframe: false, nowUs: 20_000)
                        if expected == nil { expected = packet }
                        XCTAssertEqual(packet.throttle, expected?.throttle)
                        XCTAssertEqual(packet.yaw, expected?.yaw)
                        XCTAssertEqual(packet.yaw.signum(), Int16(x))
                        XCTAssertEqual(packet.throttle.signum(), Int16(y))
                        XCTAssertEqual(packet.headPan, Int16(pan * 1000))
                        XCTAssertEqual(packet.headTilt, Int16(tilt * 1000))
                        let idle = input.sticks(held: false, armed: true, pan: pan, tilt: tilt)
                        let release = builder.next(sticks: idle, permission: .drive,
                                                   requestKeyframe: false, nowUs: 40_000)
                        XCTAssertEqual(release.yaw, 0)
                        XCTAssertEqual(release.throttle, 0)
                        XCTAssertFalse(release.flags.contains(.armed))
                        XCTAssertEqual(release.headPan, packet.headPan)
                        XCTAssertEqual(release.headTilt, packet.headTilt)
                    }
                }
            }
        }
    }

    func testRadialLimitDeadzoneAndThrottleScaling() {
        XCTAssertEqual(DriveInput(x: -0.08, y: 0.07), DriveInput())
        XCTAssertEqual(DriveInput(x: .nan, y: 1), DriveInput())
        XCTAssertEqual(DriveInput(x: 1, y: .infinity), DriveInput())
        XCTAssertEqual(DriveInput(x: 0, y: -1, throttleScale: 0.3).throttle, -0.3)
        XCTAssertEqual(DriveInput(x: 1, y: 1), DriveInput(x: 10, y: 10))
        let diagonal = DriveInput(x: -1, y: 1)
        XCTAssertLessThan(diagonal.throttle, 1)
        XCTAssertEqual(diagonal.throttle, -diagonal.yaw)
    }

    func testDirectionIsInputNotInferredFromHead() {
        var builder = ControlBuilder()
        let input = DriveInput(x: 0.3, y: -0.7)
        let sticks = input.sticks(held: true, armed: false, pan: -1, tilt: 1)
        let moving = builder.next(sticks: sticks, permission: .drive, requestKeyframe: false, nowUs: 20_000)
        XCTAssertEqual(moving.driveDescription, "Reverse · right")
        let stop = builder.next(sticks: sticks, permission: .inhibited, requestKeyframe: false, nowUs: 40_000)
        XCTAssertEqual(stop.driveDescription, "Neutral")
        XCTAssertTrue(stop.flags.contains(.inhibitHead))
    }
}
