import Foundation

/// The standalone viewer sends only a neutral keepalive and optional IDR request.
/// Do not negotiate motion capabilities, transmit poses or request camera modes.
public struct PreviewSession: Sendable {
    public private(set) var seq: UInt32 = 0
    private var firstSent: UInt64?
    private var lastEcho: UInt64?
    private var lastPicture: UInt64?
    private var clock = ClockSync()
    private var allowed = false
    private var ages: [Double] = []
    public private(set) var uploads = 0
    public var bestRoundTripUs: Int64? { clock.bestRoundTripUs }

    public init() {}

    public mutating func heartbeat(at now: UInt64, needsKeyframe: Bool) -> Data {
        if firstSent == nil { firstSent = now }
        seq &+= 1
        let flags: ControlFlags = needsKeyframe ? [.inhibitHead, .requestKeyframe] : [.inhibitHead]
        return ControlPacket(seq: seq, tSendUs: now, flags: flags).encode()
    }

    public mutating func note(_ status: StatusPacket, at now: UInt64) {
        let echo = status.echoTSendUs
        guard let firstSent, echo >= firstSent, echo > (lastEcho ?? 0),
              echo <= now, now - echo <= 220_000 else { return }
        lastEcho = echo
        allowed = DigitalLook.available(for: status) && status.speedCapPct == 0
        if !allowed { lastPicture = nil }
        clock.addSample(echoTSendUs: echo, bridgeTimeUs: status.bridgeTimeUs, rxUs: now)
    }

    public func connected(at now: UInt64) -> Bool {
        guard let lastEcho else { return false }
        return now >= lastEcho && now - lastEcho <= 220_000
    }

    public func acceptsVideo(at now: UInt64) -> Bool { allowed && connected(at: now) }

    public func live(at now: UInt64) -> Bool {
        guard let lastPicture else { return false }
        return acceptsVideo(at: now) && now >= lastPicture && now - lastPicture <= 200_000
    }

    /// This estimate starts at bridge receipt, before Mac transcoding. Neither
    /// camera exposure nor physical display scanout is included.
    public func origin(bridgeUs: UInt64, received: UInt64) -> UInt64? {
        guard acceptsVideo(at: received), let local = clock.toLocalUs(bridgeUs: bridgeUs),
              local <= received, received - local <= 200_000 else { return nil }
        return local
    }

    @discardableResult
    public mutating func uploaded(origin: UInt64, at now: UInt64) -> Bool {
        guard acceptsVideo(at: now), now >= origin, now - origin <= 200_000,
              origin > (lastPicture ?? 0) else { return false }
        lastPicture = origin
        uploads += 1
        ages.append(Double(now - origin) / 1000)
        if ages.count > 120 { ages.removeFirst() }
        return true
    }

    public var medianUploadMs: Double? {
        guard !ages.isEmpty else { return nil }
        let sorted = ages.sorted()
        return (sorted[(ages.count - 1) / 2] + sorted[ages.count / 2]) / 2
    }
}
