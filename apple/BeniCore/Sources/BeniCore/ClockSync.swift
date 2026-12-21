import Foundation

/// Estimates the offset between the headset clock and the bridge clock from
/// status packets that echo our own send time. Uses the sample with the
/// smallest round trip in a sliding window, which is the least delayed one.
public struct ClockSync: Sendable {
    private struct Sample { let rttUs: Int64; let offsetUs: Int64 }
    private var samples: [Sample] = []
    private let window: Int

    public init(window: Int = 50) {
        self.window = max(1, window)
    }

    /// - Parameters:
    ///   - echoTSendUs: headset time carried by the control packet the bridge echoed
    ///   - bridgeTimeUs: bridge clock when the status was sent
    ///   - rxUs: headset time when the status arrived
    public mutating func addSample(echoTSendUs: UInt64, bridgeTimeUs: UInt64, rxUs: UInt64) {
        guard echoTSendUs != 0, rxUs >= echoTSendUs else { return }
        let rtt = Int64(rxUs - echoTSendUs)
        let mid = Int64(echoTSendUs) + rtt / 2
        samples.append(Sample(rttUs: rtt, offsetUs: Int64(bitPattern: bridgeTimeUs) &- mid))
        if samples.count > window { samples.removeFirst(samples.count - window) }
    }

    private var best: Sample? { samples.min { $0.rttUs < $1.rttUs } }

    /// bridge clock minus headset clock, microseconds.
    public var offsetUs: Int64? { best?.offsetUs }

    /// Upper bound on network round trip plus the bridge's hold time.
    public var bestRoundTripUs: Int64? { best?.rttUs }

    /// Converts a bridge timestamp to headset time.
    public func toLocalUs(bridgeUs: UInt64) -> UInt64? {
        guard let off = offsetUs else { return nil }
        let v = Int64(bitPattern: bridgeUs) &- off
        return v < 0 ? nil : UInt64(v)
    }

    /// Converts a headset timestamp to bridge time.
    public func toBridgeUs(localUs: UInt64) -> UInt64? {
        guard let off = offsetUs else { return nil }
        let v = Int64(bitPattern: localUs) &+ off
        return v < 0 ? nil : UInt64(v)
    }
}

/// Finds the moment the picture brightens after a test flash and reports the
/// delay from the flash time the bridge announced.
public struct FlashDetector: Sendable {
    public private(set) var results: [Double] = []   // milliseconds
    private var baseline: Double?
    private var pendingFlashUs: UInt64 = 0
    private var lastHandledFlashUs: UInt64 = 0
    public var threshold: Double

    /// `threshold` is the jump in mean brightness (0...1) that counts as a flash.
    public init(threshold: Double = 0.25) {
        self.threshold = threshold
    }

    /// Call when a status packet carries a flash time.
    public mutating func noteFlash(bridgeUs: UInt64) {
        guard bridgeUs != 0, bridgeUs != lastHandledFlashUs, bridgeUs != pendingFlashUs else { return }
        pendingFlashUs = bridgeUs
    }

    /// Call per displayed frame with its mean brightness and the time it was
    /// shown, in bridge clock. Returns a latency in milliseconds on detection.
    public mutating func addFrame(meanLuma: Double, shownBridgeUs: UInt64) -> Double? {
        defer {
            // Track the dark level slowly; never learn from a bright frame.
            if let b = baseline {
                if meanLuma < b + threshold / 2 { baseline = b * 0.9 + meanLuma * 0.1 }
            } else {
                baseline = meanLuma
            }
        }
        guard pendingFlashUs != 0, let b = baseline else { return nil }
        if shownBridgeUs > pendingFlashUs + 2_000_000 {
            lastHandledFlashUs = pendingFlashUs   // missed it: give up on this flash
            pendingFlashUs = 0
            return nil
        }
        guard meanLuma - b >= threshold, shownBridgeUs >= pendingFlashUs else { return nil }
        let ms = Double(shownBridgeUs - pendingFlashUs) / 1000
        lastHandledFlashUs = pendingFlashUs
        pendingFlashUs = 0
        results.append(ms)
        return ms
    }

    public var medianMs: Double? {
        guard !results.isEmpty else { return nil }
        let s = results.sorted()
        return s.count % 2 == 1 ? s[s.count / 2] : (s[s.count / 2 - 1] + s[s.count / 2]) / 2
    }

    public mutating func reset() {
        results = []
        pendingFlashUs = 0
    }
}
