import Foundation

// Fast top speed on the headset: a port of the Mac's fpv_speed (SpeedMap, Samples, the store).
//
// A forward push in Fast drives in Beni's Sport gear; backward, spins and rest stay in the base
// gear. The first 70% of the push gives about the speed Standard gives at the same hand position,
// the last 30% ramps to full. Every run measures Sport and the next one uses what was measured.

public struct BeniSpeedPoint: Equatable, Sendable {
    public let counts: Double, speed: Double           // drive counts, cm/s
    public init(_ counts: Double, _ speed: Double) { self.counts = counts; self.speed = speed }
}

/// Forward hand position 0...1 (before the curve) to Sport counts.
public struct BeniSpeedMap: Sendable {
    static let knee = 0.70, assumedFactor = 2.0

    /// Standard gear, measured on this Beni on 21 December 2026.
    public static let standardTable = points([(0, 0), (200, 3), (300, 11), (400, 25), (500, 38), (600, 52),
                                              (700, 64), (800, 80), (900, 83), (1000, 96)])
    /// Sport gear, measured on this Beni through the Mac on 21 December 2026: the headset's
    /// starting table, until it has measured its own.
    public static let startingSport = points([(200, 8), (300, 9), (400, 20), (500, 38), (600, 46), (700, 59),
                                              (800, 80), (900, 85), (1000, 102)])

    static func points(_ rows: [(Double, Double)]) -> [BeniSpeedPoint] { rows.map { BeniSpeedPoint($0.0, $0.1) } }

    let standard: [BeniSpeedPoint], sport: [BeniSpeedPoint]
    let start: Double, curve: Double, full: Double
    private var kneeCounts = 0.0

    /// `sport` nil: assumed to be twice Standard.
    public init(standard: [BeniSpeedPoint] = standardTable, sport: [BeniSpeedPoint]? = startingSport,
                start: Double = 200, curve: Double = 2, full: Double = 1000) {
        self.standard = Self.monotone(standard)
        self.sport = Self.monotone(sport ?? self.standard.map { BeniSpeedPoint($0.counts, $0.speed * Self.assumedFactor) })
        self.start = start
        self.curve = curve
        self.full = full
        kneeCounts = today(Self.knee)
    }

    /// Sorted by counts, speeds never falling: noise in a measured table cannot fold the map.
    static func monotone(_ table: [BeniSpeedPoint]) -> [BeniSpeedPoint] {
        var out: [BeniSpeedPoint] = [], top = 0.0
        for p in table.sorted(by: { ($0.counts, $0.speed) < ($1.counts, $1.speed) }) {
            top = max(top, p.speed)
            out.append(BeniSpeedPoint(p.counts, top))
        }
        if out.first.map({ $0.counts > 0 }) ?? true { out.insert(BeniSpeedPoint(0, 0), at: 0) }
        return out
    }

    static func speed(_ table: [BeniSpeedPoint], at counts: Double) -> Double {
        guard let i = table.firstIndex(where: { $0.counts > counts }) else { return table[table.count - 1].speed }
        guard i > 0 else { return table[0].speed }
        let a = table[i - 1], b = table[i]
        return a.speed + (b.speed - a.speed) * (counts - a.counts) / (b.counts - a.counts)
    }

    /// The fewest counts that give at least this speed (the table's top if none).
    static func counts(_ table: [BeniSpeedPoint], for speed: Double) -> Double {
        for (a, b) in zip(table, table.dropFirst()) where b.speed >= speed {
            return b.speed == a.speed ? b.counts
                : a.counts + (b.counts - a.counts) * max(0, speed - a.speed) / (b.speed - a.speed)
        }
        return table[table.count - 1].counts
    }

    private func today(_ p: Double) -> Double {
        let want = Self.speed(standard, at: start + pow(p, curve) * (full - start))
        return max(start, min(full, Self.counts(sport, for: want)))
    }

    public func counts(_ position: Double) -> Int {
        let p = max(0, min(1, position))
        guard p > 0 else { return 0 }
        let c = p <= Self.knee ? today(p) : kneeCounts + (full - kneeCounts) * (p - Self.knee) / (1 - Self.knee)
        return Int(c.rounded(.toNearestOrEven))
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
    static let enough = 15, measuredBuckets = 3, ignoredRatio = 1.15, kept = 300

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

    private func table(_ gear: Int, _ cap: Double?) -> [BeniSpeedPoint] {
        (samples[Self.key(cap ?? lastCap)] ?? [:]).compactMap { name, speeds in
            let parts = name.split(separator: ":").compactMap { Int($0) }
            guard parts.count == 2, parts[0] == gear, speeds.count >= Self.enough else { return nil }
            return BeniSpeedPoint(Double(parts[1]), median(speeds))
        }.sorted { $0.counts < $1.counts }
    }

    /// The tables for the next run, and whether Beni measured no faster in Sport. That verdict needs
    /// Beni's own top-speed setting to have been read, as on the Mac: samples without it may be stale.
    public func tables(cap: Double?) -> (standard: [BeniSpeedPoint], sport: [BeniSpeedPoint], ignored: Bool) {
        let mine = table(1, cap), fast = table(2, cap)
        let standard = BeniSpeedMap.monotone(mine.count >= Self.measuredBuckets ? mine : BeniSpeedMap.standardTable)
        let sport = fast.count >= Self.measuredBuckets ? fast : BeniSpeedMap.startingSport
        guard cap ?? lastCap != nil else { return (standard, sport, false) }
        if let full = fast.first(where: { $0.counts == 1000 }),
           full.speed < Self.ignoredRatio * BeniSpeedMap.speed(standard, at: 1000) { return (standard, sport, true) }
        guard fast.count >= Self.measuredBuckets else { return (standard, sport, false) }
        let ratios = fast.compactMap { p -> Double? in
            let s = BeniSpeedMap.speed(standard, at: p.counts)
            return s > 5 ? p.speed / s : nil
        }
        return (standard, sport, !ratios.isEmpty && median(ratios) < Self.ignoredRatio)
    }

    /// One line for the run log.
    public var summary: String {
        [1, 2].map { gear in
            "gear \(gear) cm/s " + table(gear, nil).map { "\(Int($0.counts)):\(Int($0.speed.rounded()))" }.joined(separator: " ")
        }.joined(separator: "; ")
    }
}
