import XCTest
@testable import BeniCore

final class FPVRecordingTests: XCTestCase {
    func testCameraConfirmsBothTransitionsAndProvidesTheClock() {
        let r = FPVRecording()
        XCTAssertNil(r.request(now: 1))
        r.receive(["record", "1", "ready", "0"], now: 1)
        XCTAssertEqual(r.request(now: 1.05), "record 1 start")
        XCTAssertFalse(r.recording)
        XCTAssertNil(r.request(now: 1.1))
        r.receive(["record", "2", "starting", "0"], now: 1.25)
        XCTAssertFalse(r.recording)
        XCTAssertNil(r.request(now: 1.9))
        r.receive(["record", "3", "recording", "79"], now: 2)
        XCTAssertTrue(r.recording)
        XCTAssertEqual(r.duration, "01:19")
        r.receive(["record", "4", "recording", "3612"], now: 3)
        XCTAssertEqual(r.duration, "1:00:12")
        XCTAssertEqual(r.request(now: 3.1), "record 4 stop")
        r.receive(["record", "5", "stopping", "3612"], now: 3.3)
        XCTAssertTrue(r.recording)
        XCTAssertNil(r.request(now: 4))
        r.receive(["record", "6", "ready", "0"], now: 4.1)
        XCTAssertFalse(r.recording)
        XCTAssertTrue(r.enabled)
    }

    func testNoAutomaticRetryOrAccidentalOppositeCommand() {
        let r = FPVRecording()
        r.receive(["record", "1", "ready", "0"], now: 0)
        XCTAssertNotNil(r.request(now: 0.01))
        r.receive(["record", "2", "recording", "0"], now: 0.02)
        XCTAssertNil(r.request(now: 0.15))
        r.receive(["record", "3", "recording", "1"], now: 1)
        XCTAssertEqual(r.request(now: 1.2), "record 3 stop")
        r.receive(["record", "4", "recording", "2"], now: 2)
        XCTAssertNil(r.request(now: 2.1))
        r.receive(["record", "5", "recording", "3"], now: 2.5)
        XCTAssertTrue(r.hint?.contains("No recording confirmation") == true)
        XCTAssertEqual(r.request(now: 2.6), "record 5 stop")
    }

    func testMalformedStaleAndOutOfOrderReportsNeverEnableStart() {
        let r = FPVRecording()
        r.receive(["record", "10", "missing", "0"], now: 0)
        for f in [["9", "ready", "0"], ["12", "ready", "-1"], ["13", "ready", "65536"],
                  ["bad", "recording", "0"], ["15", "invalid", "0"]] {
            r.receive(["record"] + f, now: 0.2)
            XCTAssertNil(r.request(now: 0.3))
        }
        r.receive(["record", "11", "ready", "0"], now: 0.4)
        XCTAssertTrue(r.enabled)
        XCTAssertNil(r.request(now: 1.5))
        r.receive(["record", "11", "ready", "0"], now: 1.6)
        XCTAssertFalse(r.enabled)
        r.reset(newSession: true)
        r.receive(["record", "1", "recording", "11"], now: 2)
        XCTAssertEqual(r.request(now: 2.1), "record 1 stop")
    }

    func testStorageAndFirmwareErrorsHaveSpecificDisabledStates() {
        let r = FPVRecording()
        for (n, state) in ["missing", "internal", "unmounted", "storage", "full", "usb", "busy",
                           "unsupported", "other", "failed", "unknown"].enumerated() {
            r.receive(["record", String(n + 1), state, "0"], now: 1)
            XCTAssertEqual(r.state.rawValue, state)
            XCTAssertNotNil(r.hint)
            XCTAssertNil(r.request(now: 1.1))
        }
    }
}
