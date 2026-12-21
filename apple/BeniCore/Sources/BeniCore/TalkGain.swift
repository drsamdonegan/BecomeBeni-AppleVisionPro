import Foundation

/// Make the wearer's voice loud on Beni's speaker: a slow automatic gain that brings speech
/// peaks near `target`, at most `maxGain`, then a soft limiter so nothing clips. Silence and
/// room noise (peaks under `floor`) never raise the gain. Pure arithmetic: it cannot fail.
public struct TalkGain: Sendable {
    public var target: Float = 0.708         // -3 dBFS: room for Opus overshoot (build 39)
    public var maxGain: Float = 8            // +18 dB
    public var floor: Float = 0.02           // under -34 dBFS: treat as no speech
    public private(set) var gain: Float = 2  // starts at +6 dB
    private var envelope: Float = 0

    public init() {}

    /// Processes one frame in place (mono, -1...1).
    public mutating func process(_ x: UnsafeMutablePointer<Float>, count: Int) {
        guard count > 0 else { return }
        var peak: Float = 0
        for i in 0..<count { peak = max(peak, abs(x[i])) }
        // a peak follower: fast attack, slow (about 1.5 s) release at 20 ms frames
        envelope = peak > envelope ? peak : envelope * 0.987
        if envelope >= floor {
            let want = min(maxGain, max(1, target / envelope))
            // down quickly, up slowly
            gain += (want - gain) * (want < gain ? 0.5 : 0.05)
        }
        let g = gain
        for i in 0..<count { x[i] = TalkGain.limit(x[i] * g, at: target) }
    }

    /// Unity below `knee`, then a smooth curve that never exceeds `ceiling`.
    public static func limit(_ v: Float, at ceiling: Float) -> Float {
        let knee = ceiling * 0.7
        let a = abs(v)
        guard a > knee else { return v }
        let room = ceiling - knee
        let over = (a - knee) / room
        let shaped = knee + room * (over / (1 + over))       // approaches the ceiling, never reaches it
        return v < 0 ? -shaped : shaped
    }
}
