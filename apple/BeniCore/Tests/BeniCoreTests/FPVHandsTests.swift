import XCTest
import simd
@testable import BeniCore

final class FPVHandsTests: XCTestCase {
    let forward = SIMD3<Float>(0, 0, -1)

    /// Both hands tracked at a gap, at (x, 1, z) metres.
    func feed(_ h: inout FPVHands, _ now: Double, gapL: Float?, gapR: Float?,
              zL: Float = 0, zR: Float = 0) {
        if let gapL { h.reading(.left, position: [-0.2, 1, zL], gap: gapL, now: now) }
        if let gapR { h.reading(.right, position: [0.2, 1, zR], gap: gapR, now: now) }
    }

    func testContactNeedsBothHandsAfterLiveAndPushesAlongTheHeadAxis() {
        var h = FPVHands()
        feed(&h, 0, gapL: 0.01, gapR: 0.01)
        XCTAssertNil(h.tick(0, forward: forward))
        XCTAssertFalse(h.engaged, "holds before FPV went live never drive")
        h.goLive(1)
        feed(&h, 1.1, gapL: 0.01, gapR: 0.01)
        XCTAssertNil(h.tick(1.1, forward: forward), "still the old holds")
        feed(&h, 1.2, gapL: 0.08, gapR: 0.08)
        for t in stride(from: 1.2, through: 1.35, by: 0.01) { _ = h.tick(t, forward: forward) }
        XCTAssertEqual(h.heldCount, 0)
        feed(&h, 1.4, gapL: 0.01, gapR: 0.015)
        XCTAssertEqual(h.tick(1.4, forward: forward), .engaged)
        feed(&h, 1.5, gapL: 0.01, gapR: 0.01, zL: -0.15, zR: 0.10)    // left pushed away, right back
        _ = h.tick(1.5, forward: forward)
        XCTAssertEqual(h.mm, [150, -100])
        XCTAssertTrue(h.engaged)
        XCTAssertEqual(h.mm, [150, -100])
    }

    func testContactHysteresisAndTheHundredMillisecondOff() {
        var h = FPVHands()
        h.goLive(0)
        feed(&h, 0.1, gapL: 0.01, gapR: 0.01)
        XCTAssertEqual(h.tick(0.1, forward: forward), .engaged)
        feed(&h, 0.2, gapL: 0.020, gapR: 0.01)                 // between the thresholds: still on
        _ = h.tick(0.2, forward: forward)
        XCTAssertTrue(h.hand(.left).contact)
        feed(&h, 0.3, gapL: 0.023, gapR: 0.01)
        _ = h.tick(0.3, forward: forward)
        XCTAssertTrue(h.hand(.left).contact, "under 100 ms past 22 mm")
        feed(&h, 0.41, gapL: 0.023, gapR: 0.01)
        _ = h.tick(0.41, forward: forward)
        XCTAssertFalse(h.hand(.left).contact)
    }

    func testAShortDropResumesWithTheSameOriginsAndALongOneReleases() {
        var h = FPVHands()
        h.goLive(0)
        feed(&h, 0.1, gapL: 0.01, gapR: 0.01)
        _ = h.tick(0.1, forward: forward)
        feed(&h, 0.2, gapL: 0.01, gapR: 0.01, zL: -0.2, zR: -0.2)
        _ = h.tick(0.2, forward: forward)
        XCTAssertEqual(h.mm, [200, 200])
        // The left hand opens for 200 ms (contact off after 100 ms of 45 mm).
        feed(&h, 0.21, gapL: 0.06, gapR: 0.01, zL: -0.2, zR: -0.2)
        _ = h.tick(0.21, forward: forward)
        feed(&h, 0.32, gapL: 0.06, gapR: 0.01, zL: -0.2, zR: -0.2)
        XCTAssertNil(h.tick(0.32, forward: forward))
        XCTAssertEqual(h.mm, [200, 200], "the last values for 150 ms")
        feed(&h, 0.55, gapL: 0.06, gapR: 0.01, zL: -0.2, zR: -0.2)
        _ = h.tick(0.55, forward: forward)
        XCTAssertTrue(h.engaged && h.mm[0] < 200 && h.mm[0] > 0, "ramping")
        feed(&h, 0.56, gapL: 0.01, gapR: 0.01, zL: -0.25, zR: -0.2)
        XCTAssertNil(h.tick(0.56, forward: forward))
        XCTAssertEqual(h.mm, [250, 200], "same origins")
        // Now a long drop: released at 300 ms with its cause.
        feed(&h, 0.6, gapL: 0.08, gapR: 0.01)
        var released: FPVHands.Event?
        var t = 0.6
        while t < 1.2, released == nil {
            feed(&h, t, gapL: 0.08, gapR: 0.01)
            released = h.tick(t, forward: forward)
            t += 0.01
        }
        guard case .released(let drop)? = released else { return XCTFail("no release") }
        XCTAssertEqual(drop.side, .left)
        XCTAssertEqual(drop.source, "contact")
        XCTAssertEqual(drop.gapMM, 80)
        XCTAssertFalse(h.engaged)
        XCTAssertFalse(h.engaged)
    }

    func testTheSystemPinchCountsOnlyNearAPinchWhenTracked() {
        var h = FPVHands()
        h.goLive(0)
        feed(&h, 0.1, gapL: 0.07, gapR: 0.05)
        h.system(.left, true)
        h.system(.right, true)
        _ = h.tick(0.1, forward: forward)
        XCTAssertFalse(h.hand(.left).held, "70 mm apart: the system pinch alone does not count")
        XCTAssertTrue(h.hand(.right).held, "50 mm: it counts")
        // Untracked hands: the system pinch counts alone after the 300 ms stale time.
        var g = FPVHands()
        g.goLive(0)
        g.system(.left, true)
        g.system(.right, true)
        XCTAssertNil(g.tick(0.1, forward: forward), "no position yet: no engage")
        XCTAssertEqual(g.heldCount, 2)
    }

    func testStaleTrackingReleasesContactAfter300ms() {
        var h = FPVHands()
        h.goLive(0)
        feed(&h, 0.1, gapL: 0.01, gapR: 0.01)
        _ = h.tick(0.1, forward: forward)
        _ = h.tick(0.35, forward: forward)
        XCTAssertTrue(h.engaged && h.hand(.left).contact, "kept for 300 ms")
        var released: FPVHands.Event?
        var t = 0.41
        while t < 1.0, released == nil { released = h.tick(t, forward: forward); t += 0.01 }
        guard case .released(let drop)? = released else { return XCTFail("no release") }
        XCTAssertEqual(drop.source, "tracking")
    }

    func testNoLevelHeadNoEngage() {
        var h = FPVHands()
        h.goLive(0)
        feed(&h, 0.1, gapL: 0.01, gapR: 0.01)
        XCTAssertNil(h.tick(0.1, forward: [0, -1, 0]))
        XCTAssertEqual(h.tick(0.2, forward: forward), .engaged)
    }

    func testGoIdleReleasesAndNeedsFreshHolds() {
        var h = FPVHands()
        h.goLive(0)
        feed(&h, 0.1, gapL: 0.01, gapR: 0.01)
        _ = h.tick(0.1, forward: forward)
        guard case .released? = h.goIdle() else { return XCTFail() }
        h.goLive(0.5)
        feed(&h, 0.6, gapL: 0.01, gapR: 0.01)
        XCTAssertNil(h.tick(0.6, forward: forward), "holds from before the pause never drive")
    }

    func testGapAndPalm() {
        let g = FPVHands.gap(thumb: [0, 0, 0], index: [[0.03, 0, 0], [0.01, 0, 0], [0.05, 0, 0]])
        XCTAssertEqual(g!, 0.01, accuracy: 1e-6)
        XCTAssertNil(FPVHands.palm(wrist: [0, 0, 0], knuckle: [0.3, 0, 0]))
        XCTAssertEqual(FPVHands.palm(wrist: [0, 0, 0], knuckle: [0.1, 0, 0]), [0.05, 0, 0])
    }

    func testPinchEventsCountBeganEndedCancelledAndPoseNil() {
        var e = PinchEvents()
        XCTAssertEqual(e.update([.init(id: 1, hand: 0, phase: 0, hasPose: false),
                                 .init(id: 2, hand: 2, phase: 0, hasPose: true)]), [0, 2])
        XCTAssertEqual(e.update([.init(id: 1, hand: 0, phase: 1, hasPose: false),
                                 .init(id: 2, hand: 2, phase: 0, hasPose: true)]), [2])
        XCTAssertEqual(e.update([]), [])                               // the gesture was cancelled
        XCTAssertEqual(e.counts[0], [1, 1, 0])
        XCTAssertEqual(e.counts[2], [1, 0, 1])
        XCTAssertEqual(e.poseNil, 1)
    }

    func testReportLines() {
        var h = FPVHands()
        h.goLive(0)
        feed(&h, 0.1, gapL: 0.012, gapR: 0.08)
        _ = h.tick(0.1, forward: forward)
        let line = FPVHandReport.line(h, PinchEvents(), now: 0.1)
        XCTAssertTrue(line.hasPrefix("hdiag L1:12:1:0:1 R1:80:0:0:0 E0:0:0,0:0:0,0:0:0 P0 B0 D0 G0"), line)
        XCTAssertLessThan(line.utf8.count, 150)
        let d = FPVHands.Drop(side: .right, source: "system", gapMM: 61, trackingAgeMS: 12, at: 0)
        XCTAssertEqual(FPVHandReport.drop(d), "hdrop R system 61 12")
    }

    /// The home practice run (21 December, build 30): one reading a second per hand, gap in mm and
    /// whether Apple's pinch was on. Lines 35 to 45 were a real two-hand pinch; from line 46 the
    /// hands were relaxed (22 to 37 mm, no system pinch) and the old thresholds kept them held.
    func testThePracticeRunsRelaxedHandsReleaseAndItsRealPinchHolds() {
        let rows: [(Float, Bool, Float, Bool)] = [
            (56, false, 53, false),
            (19, true, 24, true), (7, true, 16, true), (10, true, 9, true), (11, true, 10, true),
            (11, true, 11, true), (10, true, 11, true), (8, true, 11, true), (7, true, 9, true),
            (7, true, 12, true), (11, true, 4, true), (9, true, 14, true),
            (31, false, 58, false), (26, false, 37, false), (25, false, 37, false),
            (23, false, 28, false), (23, false, 29, false), (24, false, 22, false),
            (24, false, 22, false), (24, false, 22, false),
        ]
        var h = FPVHands()
        h.goLive(0)
        var heldAt: [Bool] = []
        for (i, row) in rows.enumerated() {
            for step in 0..<90 {                       // 90 readings a second, as the headset
                let t = Double(i) + Double(step) / 90
                h.reading(.left, position: [-0.2, 1, 0], gap: row.0 / 1000, now: t)
                h.reading(.right, position: [0.2, 1, 0], gap: row.2 / 1000, now: t)
                h.system(.left, row.1)
                h.system(.right, row.3)
                _ = h.tick(t, forward: forward)
            }
            heldAt.append(h.engaged)
        }
        XCTAssertFalse(heldAt[0])
        XCTAssertTrue(heldAt[1...11].allSatisfy { $0 }, "the real pinch drives: \(heldAt)")
        XCTAssertTrue(heldAt[12...].allSatisfy { !$0 }, "relaxed hands do not drive: \(heldAt)")
        XCTAssertEqual(h.engagements, 1)
    }
}
