import Foundation

/// Fast: a forward push in Beni's sport gear. Backward, spins and rest stay in the everyday gear.
///
/// The push builds slowly and is full at 80% of the set reach, so top speed is reachable without
/// arriving suddenly. Mondo lists 24.9 km/h; the everyday gear gave about 1 m/s at full stick on the
/// one Beni measured. Not yet confirmed on a real Beni.
public enum BeniSport {
    public static let fullAt = 0.80            // of the reach
    static let start = 40.0                    // counts: a quicker gear needs fewer to move, so no lurch
    static let extraCurve = 1.0                // gentler than the everyday curve
    static let riseSeconds = 0.8
    static let answerTime = 1.5                // s for Beni to report the gear
    static let slow: Int32 = 50, brakeTime = 3.0    // cm/s and s: braked enough to leave the gear

    /// Whether Beni took the gear: asked at rest, and believed only from Beni's own status.
    public enum Check: Equatable, Sendable { case unknown, asking(since: Double), confirmed, refused }

    /// 0...1 of full speed for a push of 0...1 of the reach.
    public static func share(_ reach: Double, curve: Double) -> Double {
        pow(max(0, min(1, reach / fullAt)), curve + extraCurve)
    }

    static func counts(_ reach: Double, curve: Double) -> Int {
        guard reach > 0 else { return 0 }
        let full = Double(BeniWord.driveFull)
        return Int((start + share(reach, curve: curve) * (full - start)).rounded(.toNearestOrEven))
    }

    /// Less turn the faster Beni goes, down to 40% at full speed.
    static func turn(_ turn: Int, at throttle: Int) -> Int {
        let share = Double(throttle) / Double(BeniWord.driveFull)
        return Int((Double(turn) * (1 - 0.6 * share)).rounded(.toNearestOrEven))
    }
}

/// Beni's speed against the steady command it was given 0.4 s before, by gear.
public struct BeniSpeedSamples: Sendable {
    static let lag = 0.4, steady = 0.25, band = 50

    public struct Bucket: Hashable, Sendable { public let gear: Int, counts: Int }
    public private(set) var got: [Bucket: [Double]] = [:]
    private var commands: [(at: Double, throttle: Int, turn: Int, gear: Int)] = []

    public init() {}

    mutating func command(_ now: Double, _ throttle: Int, _ turn: Int, _ gear: Int) {
        if let last = commands.last, last.throttle == throttle, last.turn == turn, last.gear == gear { return }
        commands.append((now, throttle, turn, gear))
        if commands.count > 2000 { commands.removeFirst(500) }
    }

    /// A sample when every command over the 0.25 s before then stayed within 50 counts of the one
    /// at that moment, in one gear, going straight (real hands are never exactly still).
    mutating func row(_ t: Double, _ speed: Double) {
        let at = t - Self.lag
        guard let first = commands.first, first.at <= at - Self.steady,
              let i = commands.lastIndex(where: { $0.at <= at }), commands[i].throttle > 0 else { return }
        let was = commands[i], j = commands.lastIndex { $0.at <= at - Self.steady } ?? 0
        guard commands[j...i].allSatisfy({ $0.gear == was.gear && abs($0.throttle - was.throttle) <= Self.band
            && abs($0.turn) < 100 && $0.throttle > 0 }) else { return }
        let bucket = min(1000, max(100, Int((Double(was.throttle) / 100).rounded(.toNearestOrEven)) * 100))
        got[Bucket(gear: was.gear, counts: bucket), default: []].append(speed)
    }
}

/// What the headset has measured, kept between runs. Samples are filed under Beni's own top-speed
/// setting when it was read ("" when not).
public struct BeniSpeedStore: Codable, Equatable, Sendable {
    static let enough = 15, kept = 300

    var samples: [String: [String: [Double]]] = [:]    // setting -> "gear:counts" -> cm/s
    var lastCap: Double?

    public init() {}

    private static func key(_ cap: Double?) -> String { cap.map { String(format: "%g", $0) } ?? "" }

    public mutating func add(_ new: BeniSpeedSamples, cap: Double?) {
        if let cap { lastCap = cap }
        for (bucket, speeds) in new.got {
            let name = "\(bucket.gear):\(bucket.counts)"
            let all = (samples[Self.key(cap)]?[name] ?? []) + speeds.map { ($0 * 10).rounded() / 10 }
            samples[Self.key(cap), default: [:]][name] = Array(all.suffix(Self.kept))
        }
    }

    private func table(_ gear: Int) -> [(counts: Int, speed: Double)] {
        (samples[Self.key(lastCap)] ?? [:]).compactMap { name, speeds in
            let parts = name.split(separator: ":").compactMap { Int($0) }
            guard parts.count == 2, parts[0] == gear, speeds.count >= Self.enough else { return nil }
            return (parts[1], median(speeds))
        }.sorted { $0.counts < $1.counts }
    }

    /// One line for the run log.
    public var summary: String {
        [1, 2].map { gear in
            "gear \(gear) cm/s " + table(gear).map { "\($0.counts):\(Int($0.speed.rounded()))" }.joined(separator: " ")
        }.joined(separator: "; ")
    }
}
