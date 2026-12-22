import XCTest
@testable import BeniCore

/// Jump, flips, dance, gears and the Fast top speed against the Mac's whole FPV loop
/// (bridge/tools/beni_pilot_vectors.py, "cockpit"): same presses in, same heartbeats out.
final class BeniMovesTests: XCTestCase {
    private var tools: BeniPilotTests { BeniPilotTests() }
    private static let stuntBits: UInt64 = 0xF << 50
    private static let neverBits: UInt64 = 3 << 54 | 1 << 58 | 1 << 62

    private func bytesWord(_ b: [UInt8]) -> UInt64 {
        b.enumerated().reduce(UInt64(0)) { $0 | UInt64($1.element) << (8 * UInt64($1.offset)) }
    }

    func testMovesGearsAndFastSendTheMacsWords() {
        let runs = BeniPilotTests.vectors["cockpit"] as? [[String: Any]] ?? []
        XCTAssertEqual(runs.compactMap { $0["name"] as? String }, ["moves", "dance", "normal", "fast"])
        for run in runs {
            let name = run["name"] as? String ?? "?"
            var beni = BeniPilotTests.Broadcasts(run), pilot = BeniPilot(), want: UInt64?
            let words = tools.expected(run)
            var poses: [Int: [Any]] = [:], script: [Any] = [], said: [String] = [], stunts: [UInt64: Int] = [:]
            for case let row as [Any] in run["poses"] as? [Any] ?? [] { poses[row[0] as? Int ?? -1] = row }
            var pictures: [Int: BeniShift?] = [:], pictureAt: Double?
            for case let p as [Any] in run["pictures"] as? [Any] ?? [] {
                guard let i = p[0] as? Int, let q = p[2] as? Double else { continue }
                pictures[i] = .some((p[1] as? Double).map { BeniShift(dx: $0, quality: q) })
            }
            pilot.fast = run["speed"] as? String == "fast"
            pilot.begin()
            for i in 0..<(run["steps"] as? Int ?? 0) {
                let now = Double(i) * 0.01
                beni.step(i, &pilot)
                if let shift = pictures[i] { pictureAt = now; pilot.picture(now, shift: shift) }
                if let p = poses[i] { script = Array(p[1] as? [Any] ?? Array(p.dropFirst())) }
                let push = (script[2] as? [Int]).map { (left: $0[0], right: $0[1]) }, press = script[3] as? String
                var ask: BeniMoves.Ask?
                if let press, press.hasPrefix("gear") { pilot.choose(gear: Int(press.suffix(1))!, now) }
                else if let press { ask = .init(index: UInt64(i), action: FPVAction(rawValue: press)) }
                pilot.pose(at: now, pitchTenths: script[0] as? Int ?? 0, yawTenths: script[1] as? Int ?? 0,
                           push: push, ask: ask, now: now)
                let sent = pilot.tick(now, pictureAt: pictureAt, held: false).map(bytesWord)
                if let next = words[i] { want = next }
                if let sent {
                    guard tools.check(sent, want, name, i) else { return }
                    XCTAssertEqual(sent & Self.neverBits, 0)
                    if sent & Self.stuntBits != 0 {
                        stunts[sent & Self.stuntBits, default: 0] += 1
                        XCTAssertEqual(sent & ~Self.stuntBits, BeniWord.standing(tilt: BeniWord.level, gear: Int(sent >> 56)))
                        XCTAssertNotEqual(Int(sent >> 56), BeniWord.sport)
                    }
                }
                for event in pilot.takeEvents() {
                    switch event {
                    case .status(let s): if said.last?.hasSuffix(" status \(s.rawValue)") != true { said.append("\(i) status \(s.rawValue)") }
                    case .reply(let n, let action, let why):
                        XCTAssertEqual(n, UInt64(i))
                        said.append("\(i) \(action.rawValue) \(why?.rawValue ?? "requested")")
                    case .horn: said.append("\(i) horn requested")
                    case .note: break
                    }
                }
            }
            let macSaid = (run["said"] as? [[Any]] ?? []).map { "\($0[0]) \($0[1]) \($0[2])" }
            XCTAssertEqual(said, macSaid, name)
            let samples = (pilot.follow?.samples.got ?? [:]).map { [Double($0.key.gear), Double($0.key.counts), Double($0.value.count), ($0.value.reduce(0, +) * 1000).rounded() / 1000] }
                .sorted { ($0[0], $0[1]) < ($1[0], $1[1]) }
            XCTAssertEqual(samples, run["samples"] as? [[Double]] ?? [], name)
            if name == "moves" {
                XCTAssertEqual(stunts, [1 << 50: 10, 1 << 51: 9, 2 << 51: 9, 3 << 51: 9, 4 << 51: 9], "one press, one stunt")
            }
        }
    }

    func testTheFastMapMatchesTheMac() {
        let rows = BeniPilotTests.vectors["speed"] as? [[Any]] ?? []
        XCTAssertEqual(rows.count, 6)
        for row in rows {
            let measured = row[1] as? Int == 1
            let map = BeniSpeedMap(sport: measured ? BeniSpeedMap.startingSport : nil, curve: row[0] as? Double ?? 0)
            let want = (row[2] as? [[Int]] ?? []).map { $0[1] }
            XCTAssertEqual((0...40).map { map.counts(Double($0) / 40) }, want)
        }
    }

    // ---- behaviour around the recordings --------------------------------------------------

    /// A pilot following, with the Moves panel open and a move allowed.
    private func ready(_ fast: Bool = false) -> (BeniPilot, Double) {
        var pilot = BeniPilot()
        pilot.fast = fast
        pilot.begin()
        let r = tools.run(&pilot, from: 0, seconds: 7)
        return step(&pilot, r.end, 1)
    }

    private func step(_ pilot: inout BeniPilot, _ from: Double, _ seconds: Double, action: FPVAction? = nil,
                      status: ((Double) -> BeniStatus)? = nil, sent: ((UInt64) -> Void)? = nil) -> (BeniPilot, Double) {
        for i in 0..<Int((seconds * 100).rounded()) {
            let now = from + Double(i) * 0.01
            if i % 5 == 0 { pilot.observe(status?(now) ?? tools.good(now)) }
            pilot.pose(at: now, pitchTenths: 0, yawTenths: 0, push: nil,
                       ask: .init(index: UInt64(now * 100), action: i == 0 ? action : nil), now: now)
            if let bytes = pilot.tick(now, pictureAt: now, held: false) { sent?(bytesWord(bytes)) }
        }
        return (pilot, from + seconds)
    }

    private func replies(_ pilot: inout BeniPilot) -> [String] {
        pilot.takeEvents().compactMap {
            if case .reply(_, let a, let why) = $0 { return "\(a.rawValue) \(why?.rawValue ?? "requested")" }
            return nil
        }
    }

    func testNoMoveWhileChargingOrInAuto() {
        for change in [{ (s: inout BeniStatus) in s.powerBits = 3 }, { (s: inout BeniStatus) in s.egoActive = 1 }] {
            var (pilot, now) = ready()
            var stunts = 0
            let status = { [tools] (t: Double) -> BeniStatus in var s = tools.good(t); change(&s); return s }
            (pilot, now) = step(&pilot, now, 0.2, status: status)
            _ = pilot.takeEvents()
            (pilot, now) = step(&pilot, now, 0.3, action: .jump, status: status) { if $0 & Self.stuntBits != 0 { stunts += 1 } }
            XCTAssertEqual(stunts, 0)
            XCTAssertEqual(replies(&pilot).count, 1)
        }
    }

    func testAFaultInTheMiddleOfAStuntEndsItsBitsAtOnce() {
        var (pilot, now) = ready()
        var stunts = 0
        (pilot, now) = step(&pilot, now, 0.05, action: .forward) { if $0 & Self.stuntBits != 0 { stunts += 1 } }
        XCTAssertGreaterThan(stunts, 0)
        XCTAssertLessThan(stunts, 9)
        let before = stunts
        (pilot, now) = step(&pilot, now, 1, status: { [tools] t in var s = tools.good(t); s.bodyFlags = 4; return s }) {
            if $0 & Self.stuntBits != 0 { stunts += 1 }
        }
        XCTAssertEqual(stunts, before)
        XCTAssertNotNil(pilot.follow?.reason ?? (pilot.lastStop.isEmpty ? nil : pilot.lastStop))
    }

    func testTheCooldownOutlivesAReconnect() {
        var (pilot, now) = ready()
        (pilot, now) = step(&pilot, now, 0.3, action: .dance)
        XCTAssertEqual(replies(&pilot), ["dance requested"])
        let until = pilot.follow!.moves.motionUntil
        pilot.linkLost()
        let r = tools.run(&pilot, from: now, seconds: 7)
        XCTAssertEqual(pilot.follow?.moves.motionUntil ?? 0, until, accuracy: 1e-9)
        XCTAssertGreaterThan(r.end, until)
    }

    func testGearsAreRefusedWhileMovingAndSportIsNeverTheEverydayGear() {
        var pilot = BeniPilot()
        pilot.fast = false
        pilot.begin()
        var r = tools.run(&pilot, from: 0, seconds: 7)
        XCTAssertFalse(pilot.choose(gear: BeniWord.sport, r.end))
        r = tools.run(&pilot, from: r.end, seconds: 0.5, push: (250, 250))
        XCTAssertFalse(pilot.choose(gear: BeniWord.soft, r.end))
        r = tools.run(&pilot, from: r.end, seconds: 0.5)
        XCTAssertTrue(pilot.choose(gear: BeniWord.soft, r.end))
        r = tools.run(&pilot, from: r.end, seconds: 0.5)
        XCTAssertEqual(pilot.word.map { Int($0 >> 56) }, BeniWord.soft)
    }

    func testALeanFaultInSportTurnsFastOffForTheRun() {
        var pilot = BeniPilot()
        pilot.begin()
        var r = tools.run(&pilot, from: 0, seconds: 7)
        r = tools.run(&pilot, from: r.end, seconds: 1, push: (250, 250))
        XCTAssertEqual(pilot.word.map { Int($0 >> 56) }, BeniWord.sport)
        r = tools.run(&pilot, from: r.end, seconds: 4, push: (250, 250),
                      status: { [tools] t in var s = tools.good(t); s.rollTenths = 600; return s })
        XCTAssertEqual(pilot.fastOff, "fault")
        r = tools.run(&pilot, from: r.end, seconds: 9)
        XCTAssertEqual(pilot.state, .running)
        _ = tools.run(&pilot, from: r.end, seconds: 1, push: (250, 250))
        XCTAssertEqual(pilot.word.map { Int($0 >> 56) }, BeniWord.standard)
    }

    func testMeasurementsAreKeptAndDecideFast() throws {
        func filled(_ sport: Double, _ n: Int = 20) -> BeniSpeedSamples {
            var s = BeniSpeedSamples()
            var t = 0.0
            for (gear, factor) in [(1, 1.0), (2, sport)] {
                for counts in [400, 600, 800, 1000] {
                    s.command(t, counts, 0, gear)
                    for k in 0..<n { s.row(t + 0.7 + Double(k) * 0.05, BeniSpeedMap.speed(BeniSpeedMap.standardTable, at: Double(counts)) * factor) }
                    t += 5
                }
            }
            return s
        }
        var store = BeniSpeedStore()
        XCTAssertFalse(store.tables(cap: nil).ignored)
        store.add(filled(1.6), cap: 1.5)
        XCTAssertFalse(store.tables(cap: 1.5).ignored)
        XCTAssertEqual(store.tables(cap: 1.5).sport.count, 4)
        XCTAssertEqual(store.tables(cap: 2).sport, BeniSpeedMap.startingSport, "another top-speed setting starts again")
        let back = try JSONDecoder().decode(BeniSpeedStore.self, from: JSONEncoder().encode(store))
        XCTAssertEqual(back, store)
        var same = BeniSpeedStore()
        same.add(filled(1.0), cap: nil)
        XCTAssertFalse(same.tables(cap: nil).ignored, "not judged before Beni's own setting was read")
        same.add(filled(1.0), cap: 1.5)
        XCTAssertTrue(same.tables(cap: 1.5).ignored)
        var pilot = BeniPilot()
        pilot.speeds = same
        XCTAssertEqual(pilot.fastOff, "no_faster")
    }
}
