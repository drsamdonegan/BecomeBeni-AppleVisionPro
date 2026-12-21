import XCTest
@testable import BeniCore

final class TalkGainTests: XCTestCase {
    private func frame(_ amp: Float, _ n: Int = 960, phase: Int = 0) -> [Float] {
        (0..<n).map { amp * sin(Float($0 + phase) * 2 * .pi * 220 / 48000) }
    }

    func testQuietSpeechIsBroughtNearFullScaleWithoutClipping() {
        var g = TalkGain()
        var out: [Float] = []
        for k in 0..<150 {                               // 3 s of speech peaking at -24 dBFS
            var f = frame(0.063, phase: k * 960)
            f.withUnsafeMutableBufferPointer { g.process($0.baseAddress!, count: $0.count) }
            out = f
        }
        let peak = out.map(abs).max()!
        XCTAssertGreaterThan(peak, 0.35)                  // was 0.063
        XCTAssertLessThan(peak, 0.708)
        XCTAssertEqual(g.gain, 8, accuracy: 0.5)
    }

    func testLoudSpeechIsNeverClipped() {
        var g = TalkGain()
        for k in 0..<50 {
            var f = frame(1.0, phase: k * 960)
            f.withUnsafeMutableBufferPointer { g.process($0.baseAddress!, count: $0.count) }
            XCTAssertLessThan(f.map(abs).max()!, 0.708)
        }
        XCTAssertLessThan(g.gain, 1.2)
    }

    func testSilenceDoesNotPumpTheGainUp() {
        var g = TalkGain()
        for k in 0..<200 {
            var f = frame(0.005, phase: k * 960)
            f.withUnsafeMutableBufferPointer { g.process($0.baseAddress!, count: $0.count) }
        }
        XCTAssertEqual(g.gain, 2, accuracy: 0.001)
    }

    func testLimiterIsUnityBelowTheKnee() {
        XCTAssertEqual(TalkGain.limit(0.3, at: 0.89), 0.3)
        XCTAssertLessThan(TalkGain.limit(50, at: 0.89), 0.89)
        XCTAssertEqual(TalkGain.limit(-50, at: 0.89), -TalkGain.limit(50, at: 0.89))
    }
}
