import XCTest
#if canImport(CoreVideo)
import CoreVideo
#endif
@testable import BeniCore

/// The headset's control loop against runs recorded from the Mac's own code
/// (bridge/tools/beni_pilot_vectors.py): same status, head and hands in, same drive words out.
final class BeniPilotTests: XCTestCase {
    static let vectors: [String: Any] = {
        let text = beniPilotVectorsJSON.replacingOccurrences(of: "\n", with: "")
        return (try? JSONSerialization.jsonObject(with: Data(text.utf8))) as? [String: Any] ?? [:]
    }()

    static let topics = ["robot": BeniStatus.robotTopic, "mode": BeniStatus.modeTopic, "power": BeniStatus.powerTopic]
    static let every = ["robot": 5, "mode": 5, "power": 100]

    /// Beni's recorded broadcasts: each kind repeats its latest bytes until the next change.
    struct Broadcasts {
        var changes: [Int: [(String, [UInt8])]] = [:]
        var latest: [String: [UInt8]] = [:]
        var status = BeniStatus()

        init(_ run: [String: Any]) {
            for case let row as [Any] in run["status"] as? [Any] ?? [] {
                guard let i = row[0] as? Int, let name = row[1] as? String,
                      let bytes = hexBytes(row[2] as? String ?? "") else { continue }
                changes[i, default: []].append((name, bytes))
            }
        }

        mutating func step(_ i: Int, _ pilot: inout BeniPilot) {
            for (name, bytes) in changes[i] ?? [] { latest[name] = bytes }
            for name in ["robot", "mode", "power"] where i % (BeniPilotTests.every[name] ?? 1) == 0 {
                guard let bytes = latest[name], let topic = BeniPilotTests.topics[name] else { continue }
                XCTAssertTrue(status.update(topic: topic, plain: bytes, at: Double(i) * 0.01))
                pilot.observe(status)
            }
        }
    }

    func expected(_ run: [String: Any]) -> [Int: UInt64?] {
        var out: [Int: UInt64?] = [:]
        for case let row as [Any] in run["words"] as? [Any] ?? [] {
            guard let i = row[0] as? Int else { continue }
            let bytes = (row[1] as? String).flatMap { hexBytes($0) }
            out[i] = .some(bytes.map { b in b.enumerated().reduce(UInt64(0)) { $0 | UInt64($1.element) << (8 * UInt64($1.offset)) } })
        }
        return out
    }

    func check(_ word: UInt64?, _ want: UInt64?, _ name: String, _ i: Int) -> Bool {
        if word == want { return true }
        func text(_ w: UInt64?) -> String {
            guard let w else { return "nothing" }
            func f(_ shift: UInt64, _ bits: UInt64) -> Int { Int((w >> shift) & ((1 << bits) - 1)) }
            return "throttle \(f(0, 11) - 1000) turn \(f(11, 11) - 1000) pan \(f(22, 11) - 1000) tilt \(f(33, 6) - 31) top \(w >> 56)"
        }
        XCTFail("\(name) step \(i): sent \(text(word)), the Mac sends \(text(want))")
        return false
    }

    func testMixAndFoldedWordMatchTheMac() {
        XCTAssertEqual(BeniWord.bytes(BeniWord.folded), hexBytes(Self.vectors["folded"] as? String ?? "") ?? [])
        let rows = Self.vectors["mix"] as? [[Double]] ?? []
        XCTAssertGreaterThan(rows.count, 200)
        for r in rows {
            let a = BeniDrive.mix(r[0], r[1], travel: r[2], curve: r[3])
            XCTAssertEqual(a.throttle, r[4], accuracy: 1e-8)
            XCTAssertEqual(a.turn, r[5], accuracy: 1e-8)
        }
    }

    func testLookingAndDrivingSendTheMacsWords() {
        let runs = Self.vectors["runs"] as? [[String: Any]] ?? []
        XCTAssertEqual(runs.count, 10)
        for run in runs {
            let name = run["name"] as? String ?? "?"
            var beni = Broadcasts(run), pilot = BeniPilot(), want: UInt64?
            let words = expected(run)
            var pictures: [Int: BeniShift?] = [:]
            for case let p as [Any] in run["pictures"] as? [Any] ?? [] {
                guard let i = p[0] as? Int, let q = p[2] as? Double else { continue }
                pictures[i] = .some((p[1] as? Double).map { BeniShift(dx: $0, quality: q) })
            }
            let yaws = Dictionary(uniqueKeysWithValues: (run["yaw"] as? [[Double]] ?? []).map { (Int($0[0]), $0[1]) })
            var doubts: [String] = [], wasPaused = false
            var poses: [Int: [Int]] = [:]
            for p in run["poses"] as? [[Int]] ?? [] { poses[p[0]] = p }
            let models = Dictionary(uniqueKeysWithValues: (run["pan_model"] as? [[Double]] ?? []).map { (Int($0[0]), $0[1]) })
            var pictureAt: Double?
            pilot.fast = false                  // recorded at the Normal top speed
            pilot.begin()
            for i in 0..<(run["steps"] as? Int ?? 0) {
                let now = Double(i) * 0.01
                beni.step(i, &pilot)
                if let shift = pictures[i] { pictureAt = now; pilot.picture(now, shift: shift) }
                if let p = poses[i] {
                    pilot.pose(at: now, pitchTenths: p[1], yawTenths: p[2], push: p.count == 5 ? (p[3], p[4]) : nil, now: now)
                }
                _ = pilot.tick(now, pictureAt: pictureAt, held: false)
                if let next = words[i] { want = next }
                guard check(pilot.word, want, name, i) else { break }
                if let m = models[i], let pan = pilot.follow?.pan { XCTAssertEqual(pan.model(now), m, accuracy: 1e-5) }
                if let y = yaws[i], let look = pilot.follow?.look { XCTAssertEqual(look.yaw.value, y, accuracy: 1e-4) }
                if pilot.lookPaused(now) && !wasPaused { doubts.append(pilot.follow?.look.pauseReason ?? "") }
                wasPaused = pilot.lookPaused(now)
            }
            let expectedDoubts = run["doubts"] as? [String] ?? []
            XCTAssertEqual(doubts.count, expectedDoubts.count, name)
            for (a, b) in zip(doubts, expectedDoubts) { XCTAssertEqual(a.prefix(13), b.prefix(13), name) }
            if let reason = run["reason"] as? String { XCTAssertEqual(pilot.follow?.reason, reason) }
        }
    }

    func testStandAndSitSendTheMacsWords() {
        let runs = Self.vectors["postures"] as? [[String: Any]] ?? []
        XCTAssertEqual(runs.count, 5)
        for run in runs {
            let name = run["name"] as? String ?? "?"
            var beni = Broadcasts(run), pilot = BeniPilot(), want: UInt64?
            let words = expected(run), stop = run["stop_step"] as? Int
            var last: BeniPosture?
            for i in 0..<(run["steps"] as? Int ?? 0) {
                let now = Double(i) * 0.01
                beni.step(i, &pilot)
                if i == 0 { if run["goal"] as? String == "sit" { pilot.sit(now) } else { pilot.stand(now) } }
                if i == stop { pilot.finish(now); last = pilot.posture }
                _ = pilot.tick(now, pictureAt: nil, held: false)
                last = pilot.posture ?? last
                if let next = words[i] { want = next }
                guard check(pilot.word, want, name, i) else { break }
            }
            XCTAssertEqual(last?.phase, .done, name)
            XCTAssertEqual(last?.complete, run["complete"] as? Bool, name)
        }
    }

    // ---- behaviour the recordings do not cover -------------------------------------------

    func good(_ now: Double, state: UInt32 = 3, locked: UInt32 = 0) -> BeniStatus {
        var s = BeniStatus()
        s.robotState = state; s.velocity = 0; s.pitchTenths = 0; s.rollTenths = 0; s.bodyFlags = 0
        s.mode = 1; s.subMode = 0; s.locked = locked; s.paused = 0; s.egoActive = 0; s.manualSteering = 0
        s.battery = 80; s.powerBits = 1; s.powerFlags = 0
        s.robotAt = now; s.modeAt = now; s.powerAt = now
        return s
    }

    func throttle(_ word: UInt64?) -> Int { word.map { Int($0 & 0x7FF) - 1000 } ?? 0 }

    /// Runs a pilot at 100 steps a second with good status and pictures, level head and `push`.
    func run(_ pilot: inout BeniPilot, from: Double, seconds: Double, push: (left: Int, right: Int)? = nil,
             held: Bool = false, look: Bool = true, status: ((Double) -> BeniStatus)? = nil) -> (end: Double, sent: Int) {
        var sent = 0, now = from
        for i in 0..<Int((seconds * 100).rounded()) {
            now = from + Double(i) * 0.01
            if i % 5 == 0 { pilot.observe(status?(now) ?? good(now)) }
            if look { pilot.pose(at: now, pitchTenths: 0, yawTenths: 0, push: push, now: now) }
            if let bytes = pilot.tick(now, pictureAt: now, held: held) {
                sent += 1
                XCTAssertEqual(bytes.count, 8)
                XCTAssertEqual(bytes[6] & 0xFC, 0, "jump, flip and the sport gear (bits 50-55) stay zero")
                XCTAssertEqual(bytes[7] & 0x04, 0, "emergency stop (bit 58) stays zero")
            }
        }
        return (now + 0.01, sent)
    }

    func testNothingIsSentUntilBeginAndThenFiftyWordsASecond() {
        var pilot = BeniPilot()
        pilot.fast = false                      // Fast: BeniSportTests
        var r = run(&pilot, from: 0, seconds: 5)
        XCTAssertEqual(r.sent, 0)
        XCTAssertEqual(pilot.state, .looking)
        pilot.begin()
        r = run(&pilot, from: r.end, seconds: 5)
        XCTAssertEqual(pilot.state, .running)
        r = run(&pilot, from: r.end, seconds: 2)
        XCTAssertEqual(Double(r.sent), 100, accuracy: 1)
    }

    func testAPinchHeldFromBeforeNeverDrivesUntilTheHandsLetGo() {
        var pilot = BeniPilot()
        pilot.fast = false                      // Fast: BeniSportTests
        pilot.begin()
        var r = run(&pilot, from: 0, seconds: 7, push: (250, 250))
        XCTAssertEqual(pilot.state, .running)
        XCTAssertEqual(throttle(pilot.word), 0)
        r = run(&pilot, from: r.end, seconds: 0.1)
        r = run(&pilot, from: r.end, seconds: 1, push: (250, 250))
        XCTAssertEqual(throttle(pilot.word), 1000)
        pilot.letGo()
        _ = pilot.tick(r.end, pictureAt: r.end, held: false)
        XCTAssertEqual(throttle(pilot.word), 0)
    }

    func testWheelsStopWhenTheHeadsetGoesQuietOrPacketsAreMissing() {
        var pilot = BeniPilot()
        pilot.fast = false                      // Fast: BeniSportTests
        pilot.begin()
        var r = run(&pilot, from: 0, seconds: 6)
        r = run(&pilot, from: r.end, seconds: 1, push: (250, 250))
        XCTAssertEqual(throttle(pilot.word), 1000)
        r = run(&pilot, from: r.end, seconds: 0.17, look: false)
        XCTAssertEqual(throttle(pilot.word), 0)
        r = run(&pilot, from: r.end, seconds: 1, push: (250, 250))
        XCTAssertEqual(throttle(pilot.word), 1000)
        r = run(&pilot, from: r.end, seconds: 0.1, push: (250, 250), held: true)
        XCTAssertEqual(throttle(pilot.word), 0)
    }

    func testAFoldedBeniWaitsForStandAndAFinishedRunGoesQuiet() {
        var pilot = BeniPilot()
        pilot.fast = false                      // Fast: BeniSportTests
        pilot.begin()
        var r = run(&pilot, from: 0, seconds: 5, status: { self.good($0, state: 0, locked: 1) })
        XCTAssertEqual(r.sent, 0)
        XCTAssertEqual(pilot.state, .sitting)
        r = run(&pilot, from: r.end, seconds: 6)
        XCTAssertEqual(pilot.state, .running)
        pilot.finish(r.end)
        XCTAssertFalse(pilot.quiet)
        r = run(&pilot, from: r.end, seconds: 3)
        XCTAssertTrue(pilot.quiet)
        XCTAssertNil(pilot.word)
    }

    func testAFaultPausesAndTheRunComesBackByItself() {
        var pilot = BeniPilot()
        pilot.fast = false                      // Fast: BeniSportTests
        pilot.begin()
        var r = run(&pilot, from: 0, seconds: 6)
        r = run(&pilot, from: r.end, seconds: 0.5, push: (250, 250), status: {
            var s = self.good($0); s.rollTenths = 300; return s
        })
        XCTAssertEqual(pilot.state, .paused)
        XCTAssertEqual(throttle(pilot.word), 0)
        XCTAssertTrue(pilot.detail.contains("Roll changed"))
        r = run(&pilot, from: r.end, seconds: 12, push: (250, 250))
        XCTAssertEqual(pilot.state, .running)
        XCTAssertEqual(throttle(pilot.word), 0, "the pinch held through the pause does not drive")
        pilot.linkLost()
        XCTAssertNil(pilot.tick(r.end, pictureAt: r.end, held: false))
        r = run(&pilot, from: r.end, seconds: 6)
        XCTAssertEqual(pilot.state, .running)
    }

    func testThePictureIsPlacedAgainstBenisLevelPose() {
        var pilot = BeniPilot()
        pilot.fast = false                      // Fast: BeniSportTests
        pilot.begin()
        var r = run(&pilot, from: 0, seconds: 6, status: { var s = self.good($0); s.pitchTenths = -10; return s })
        XCTAssertEqual(pilot.camera(at: r.end).up, 0)
        r = run(&pilot, from: r.end, seconds: 1, status: { var s = self.good($0); s.pitchTenths = -60; return s })
        XCTAssertEqual(pilot.camera(at: r.end).up, 500)       // pitch down is positive: Beni looks up 5 degrees
    }

    func testWithoutAGoodPictureTheHeadPanDoesNotRunAway() {
        var pilot = BeniPilot()
        pilot.fast = false                      // Fast: BeniSportTests
        pilot.begin()
        var now = 0.0
        for i in 0..<1200 {                                    // the head looks 4 degrees right, in the dark
            now = Double(i) * 0.01
            if i % 5 == 0 { pilot.observe(good(now)) }
            if i % 2 == 0 { pilot.picture(now, shift: BeniShift(dx: 0, quality: 0.05)) }
            pilot.pose(at: now, pitchTenths: 0, yawTenths: 40, push: nil, now: now)
            _ = pilot.tick(now, pictureAt: now, held: false)
        }
        XCTAssertEqual(pilot.state, .running)
        let word = pilot.word ?? 0
        XCTAssertEqual(Int((word >> 22) & 0x7FF) - 1000, BeniPan.counts(4))
        XCTAssertEqual(Int((word >> 11) & 0x7FF) - 1000, 0, "the body never turns without a picture")
    }

    #if canImport(Accelerate) && canImport(CoreVideo)
    func testPictureShiftsMatchTheMac() throws {
        let set = try XCTUnwrap(Self.vectors["shifts"] as? [String: Any])
        let grid = try XCTUnwrap(set["grid"] as? [[Double]])
        let rows = try XCTUnwrap(set["pictures"] as? [[Double]])
        let meter = try XCTUnwrap(BeniShiftMeter())
        for row in rows {
            var luma = [Float]()
            luma.reserveCapacity(384 * 288)
            for v in 0..<288 {
                for u in 0..<384 {
                    let x = (Double(u) - row[0] + 64) / 8, y = (Double(v) - row[1] + 40) / 8
                    let x0 = Int(x.rounded(.down)), y0 = Int(y.rounded(.down))
                    let fx = x - Double(x0), fy = y - Double(y0)
                    let top = grid[y0][x0] * (1 - fx) + grid[y0][x0 + 1] * fx
                    let bottom = grid[y0 + 1][x0] * (1 - fx) + grid[y0 + 1][x0 + 1] * fx
                    luma.append(Float(top * (1 - fy) + bottom * fy))
                }
            }
            let shift = meter.measure(luma: luma)
            guard row.count == 6 else { XCTAssertNil(shift); continue }
            let got = try XCTUnwrap(shift)
            XCTAssertEqual(got.dx, row[2], accuracy: 0.05)
            XCTAssertEqual(got.dy, row[3], accuracy: 0.05)
            XCTAssertEqual(got.expand, row[4], accuracy: 0.05)
            XCTAssertEqual(got.quality, row[5], accuracy: 0.02)
        }
    }

    func testAWholePictureIsScaledAndMeasured() throws {
        let meter = try XCTUnwrap(BeniShiftMeter())
        func picture(_ right: Int) throws -> CVPixelBuffer {
            var made: CVPixelBuffer?
            CVPixelBufferCreate(nil, 1536, 1152, kCVPixelFormatType_32BGRA, nil, &made)
            let buffer = try XCTUnwrap(made)
            CVPixelBufferLockBaseAddress(buffer, [])
            defer { CVPixelBufferUnlockBaseAddress(buffer, []) }
            let base = try XCTUnwrap(CVPixelBufferGetBaseAddress(buffer)).assumingMemoryBound(to: UInt8.self)
            let stride = CVPixelBufferGetBytesPerRow(buffer)
            for y in 0..<1152 {
                for x in 0..<1536 {
                    let cell = UInt32(truncatingIfNeeded: ((x - right + 4096) / 24) &* 7919 &+ (y / 24) &* 104_729)
                    let v = UInt8(truncatingIfNeeded: (cell &* 2_654_435_761) >> 24)
                    for c in 0..<4 { base[y * stride + x * 4 + c] = v }
                }
            }
            return buffer
        }
        XCTAssertNil(meter.measure(try picture(0)))
        let shift = try XCTUnwrap(meter.measure(try picture(40)))       // 40 of 1536 is 10 of 384
        XCTAssertEqual(shift.dx, 10, accuracy: 0.2)
        XCTAssertEqual(shift.dy, 0, accuracy: 0.2)
        XCTAssertGreaterThan(shift.quality, 0.3)
    }
    #endif
}
