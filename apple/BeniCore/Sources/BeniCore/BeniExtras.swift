import Foundation

// Beni's horn, SD recording and own top-speed setting over the headset's owner session: ports of
// the Mac's fpv_horn, fpv_recording and fpv_params. None of them can write a heartbeat, and
// nothing here throws into the drive loop.

/// What these need from the session with Beni (BeniLinkSession; a stand-in in the tests).
public protocol BeniRequests: AnyObject {
    var isReady: Bool { get }
    func request(_ path: String, data: [UInt8], topic: String?) throws -> UInt32
    func putPlain(topic: String, plain: [UInt8]) throws
    func take(_ seq: UInt32) -> (topic: String, plain: [UInt8])?
    var nextPacket: UInt16 { get }
    /// A sent packet Beni has not acknowledged yet.
    func isWaiting(_ sn: UInt16) -> Bool
}

/// Beni's built-in trumpet: one request, never repeated. The reply is only logged.
public struct BeniHorn {
    static let path = "/cmd/speaker/play", topic = "app/cmd/speaker/play_cmd", reply = "device/cmd/speaker/play_rsp"
    static let data: [UInt8] = [0x08, 0x00]
    private var waiting: UInt32?

    public init() {}

    public mutating func play(_ link: BeniRequests) -> Bool {
        if let waiting { _ = link.take(waiting) }
        waiting = nil
        guard link.isReady, let seq = try? link.request(Self.path, data: Self.data, topic: Self.topic) else { return false }
        waiting = seq
        return true
    }

    /// A line for the run log when Beni has answered.
    public mutating func answer(_ link: BeniRequests) -> String? {
        guard let seq = waiting, let got = link.take(seq) else { return nil }
        waiting = nil
        let code = got.topic == Self.reply ? (try? Protobuf.parseMessage(got.plain))?.data[1]?.uint : nil
        return "horn reply \(code.map(String.init) ?? "unreadable")"
    }
}

/// Recording to Beni's SD card. One per session. Beni's camera reports what is recording; a sent
/// request alone never counts, and nothing is ever retried or stopped by itself.
public final class BeniRecorder {
    public static let cameraTopic = "device/status/camera/status"
    public static let storageTopic = "device/status/storage/status"
    static let replyTopic = "device/cmd/camera/record_rsp"
    static let path = "/cmd/camera/record", triggerTopic = "app/cmd/camera/unified_cmd"
    static let timeout = 80.0, fresh = 5.0

    public typealias State = FPVRecording.State

    private struct Pending {
        let start: Bool, version: UInt64, seq: UInt32, identity: UInt64
        var sent: Double
        var admitted = false
    }

    private typealias Fields = [Int: Protobuf.Value]
    private var samples: [String: (at: Double, data: Fields?)] = [:]
    private var pending: Pending?
    private var identity: UInt64 = 0
    private var error: (state: State, until: Double)?
    private var toCard = false
    private let clockMs: () -> UInt64

    public init(clockMs: @escaping () -> UInt64 = { UInt64(Date().timeIntervalSince1970 * 1000) }) {
        self.clockMs = clockMs
    }

    /// Camera and storage broadcasts; anything else is left alone.
    public func observe(topic: String, plain: [UInt8], at now: Double) {
        guard topic == Self.cameraTopic || topic == Self.storageTopic else { return }
        samples[topic] = (now, (try? Protobuf.parseMessage(plain))?.data)
    }

    private func sample(_ topic: String, _ now: Double) -> Fields? {
        guard let s = samples[topic], (0...Self.fresh).contains(now - s.at) else { return nil }
        return s.data
    }

    private static func cameraState(_ camera: Fields?) -> UInt64? { camera?[26]?.uint ?? camera?[1]?.uint }

    private static func storage(_ d: Fields?) -> State {
        guard let d else { return .unknown }
        if d[12]?.uint ?? 0 != 0 { return .usb }
        guard let card = d[6]?.uint else { return .unknown }
        if card != 1 { return card == 0 ? .missing : card == 2 ? .unmounted : .storage }
        guard let kind = d[5]?.uint else { return .unknown }
        if kind != 1 { return kind == 0 ? .internalStorage : .storage }
        if d[10]?.uint ?? 0 != 0 { return .full }
        if let total = d[4]?.uint, let used = d[3]?.uint {
            let free = (Int64(clamping: total) - Int64(clamping: used)) * 1024         // KiB, against decimal MB
            if free <= 0 || free < Int64(clamping: d[13]?.uint ?? 0) * 1_000_000 { return .full }
        }
        return .ready
    }

    private func current(_ now: Double) -> (State, Int) {
        guard let camera = sample(Self.cameraTopic, now) else { return (.unknown, 0) }
        guard let version = camera[27]?.uint, version == 1 || version == 2 else { return (.unsupported, 0) }
        let state = Self.cameraState(camera), card = sample(Self.storageTopic, now)
        if state == 1 {
            // An SD recording can still be stopped if the card reports an error.
            if let kind = card?[5]?.uint { toCard = kind == 1 }
            return (toCard ? .recording : .other, Int(min(65535, camera[19]?.uint ?? 0)))
        }
        toCard = false
        if state != 0 { return (state == 2 ? .busy : .unknown, 0) }
        return (Self.storage(card), 0)
    }

    private func clear(_ link: BeniRequests) {
        if let pending { _ = link.take(pending.seq) }
        pending = nil
    }

    /// The person left FPV: an admission that has not triggered anything never will.
    public func interrupt(_ link: BeniRequests) {
        if let p = pending, p.version == 1, !p.admitted { clear(link) }
    }

    private func fail(_ now: Double, _ state: State = .failed, _ link: BeniRequests) {
        clear(link)
        error = (state, now + 2)
    }

    /// Sends one request, only from a confirmed state. True means sent, not recorded.
    @discardableResult
    public func request(start: Bool, _ now: Double, _ link: BeniRequests) -> Bool {
        guard pending == nil, link.isReady, update(now, link).0 == (start ? .ready : .recording),
              let version = sample(Self.cameraTopic, now)?[27]?.uint else { return false }
        identity = max(identity + 1, clockMs())
        do {
            let seq = try link.request(Self.path, data: Protobuf.u32(1, start ? 1 : 2) + Protobuf.u32(2, identity), topic: nil)
            pending = Pending(start: start, version: version, seq: seq, identity: identity, sent: now)
            return true
        } catch {
            fail(now, .failed, link)
            return false
        }
    }

    /// The older camera's trigger: Beni drops it with a header or with any of the 16 fields missing.
    static func trigger(start: Bool) -> [UInt8] {
        let set: [Int: UInt64] = [1: 2, 2: start ? 2 : 0, 3: 10, 14: 9]
        return Protobuf.bytes(2, (1...16).flatMap { Protobuf.u32($0, set[$0] ?? 0) })
    }

    private static let errors: [UInt64: State] = [2: .busy, 3: .busy, 4: .storage, 10: .full, 12: .usb]

    private func progress(_ now: Double, _ state: State, _ link: BeniRequests) {
        guard let req = pending else { return }
        if now - req.sent >= Self.timeout { return fail(now, .unknown, link) }
        // The camera broadcasts what it does, also when its reply lags.
        let camera = sample(Self.cameraTopic, now)
        if Self.cameraState(camera) == (req.start ? 1 : 0), let at = samples[Self.cameraTopic]?.at, at > req.sent {
            return clear(link)
        }
        guard !req.admitted, let got = link.take(req.seq), got.topic == Self.replyTopic else { return }
        guard let reply = try? Protobuf.parseMessage(got.plain) else { return fail(now, .failed, link) }
        guard reply.seq == req.seq, reply.data[2]?.uint == req.identity, reply.data[1]?.uint == (req.start ? 1 : 2),
              let code = reply.data[3]?.uint else { return }
        if code != 0 { return fail(now, Self.errors[code] ?? .failed, link) }
        if req.version == 2 {
            // Never a second command, and the reply does not say which medium records: wait for the
            // camera and storage broadcasts.
            guard reply.data[4]?.uint == (req.start ? 2 : 0) else { return fail(now, .failed, link) }
            pending?.admitted = true
            return
        }
        // A version 1 reply only admits the request. Check again, then send its one trigger.
        guard let camera, camera[27]?.uint == 1 else { return fail(now, .unknown, link) }
        guard state == (req.start ? .ready : .recording) else { return clear(link) }
        pending?.admitted = true
        pending?.sent = now
        do { try link.putPlain(topic: Self.triggerTopic, plain: Self.trigger(start: req.start)) }
        catch { fail(now, .failed, link) }
    }

    /// What the Record button shows, and Beni's own recording clock.
    public func update(_ now: Double, _ link: BeniRequests) -> (State, Int) {
        guard link.isReady else {
            clear(link)
            samples = [:]
            toCard = false
            return (.unknown, 0)
        }
        let (state, seconds) = current(now)
        progress(now, state, link)
        if let pending { return (pending.start ? .starting : .stopping, seconds) }
        if let e = error {
            if now < e.until { return (e.state, seconds) }
            error = nil
        }
        return (state, seconds)
    }
}

/// Beni's own top-speed setting, 0 to 8 m/s in Mondo's SDK guide (4.1.2). Read once a run. Raised to
/// 8 only when the person asks: Beni keeps it, in every app. Set at rest, once, and read back. A
/// failure, refusal or silence changes nothing more.
public struct BeniTopSpeed {
    public static let ceiling: Float = 8.0
    static let timeout = 2.0
    static let query = "/cmd/parameter/query", update = "/cmd/parameter/update"
    static let names: [(id: UInt64, name: String)] = [(1, "max_speed"), (2, "max_yaw_rate"), (3, "acceleration")]

    enum Stage { case query, decide, set, verify, readback, done }
    private(set) var stage = Stage.query
    /// max_speed in force once read, m/s.
    public private(set) var cap: Double?
    private var pending: [(seq: UInt32, path: String, id: UInt64, sent: Double)] = []
    private var before: Float?, read: Float?, setCode: UInt64?
    private var lines: [String] = []

    public init() {}
    public var isDone: Bool { stage == .done }

    public mutating func takeLines() -> [String] {
        defer { lines = [] }
        return lines
    }

    // With the guide's two reserved bytes. Beni never answered the queries that left them out.
    static func queryData(_ id: UInt64) -> [UInt8] {
        Protobuf.u32(1, 1) + Protobuf.u32(2, id) + Protobuf.bytes(3, [0, 0])
    }
    static var updateData: [UInt8] {
        Protobuf.u32(1, 1) + Protobuf.u32(2, 1) + Protobuf.f32(3, ceiling) + Protobuf.bytes(4, [0, 0])
    }

    /// The person asked for Beni's maximum: set it at the next rest.
    public mutating func raise() {
        guard stage == .done, let cap, Float(cap) < Self.ceiling else { return }
        before = Float(cap)
        setCode = nil
        stage = .set
    }

    private mutating func finish(_ why: String) {
        stage = .done
        lines.append("top speed setting: \(why)")
    }

    private mutating func send(_ path: String, _ id: UInt64, _ data: [UInt8], _ now: Double, _ link: BeniRequests) {
        guard let seq = try? link.request(path, data: data, topic: nil) else { return finish("could not ask, nothing more sent") }
        pending.append((seq, path, id, now))
    }

    public mutating func step(_ now: Double, atRest: Bool, _ link: BeniRequests) {
        guard stage != .done, link.isReady else { return }
        for p in pending {
            let got = link.take(p.seq)
            if got == nil && now - p.sent <= Self.timeout { continue }
            pending.removeAll { $0.seq == p.seq }
            let data = got.flatMap { try? Protobuf.parseMessage($0.plain) }?.data
            let code = data?[p.path == Self.query ? 3 : 1]?.uint
            if p.path == Self.update { setCode = code; continue }
            let value = code == 0 ? data?[5]?.float : nil
            if p.id == 1 { read = value.flatMap { $0.isFinite ? $0 : nil } }
            lines.append("\(Self.names.first { $0.id == p.id }?.name ?? "?") \(value.map { "\($0)" } ?? "unreadable")"
                         + " (code \(code.map(String.init) ?? "none"))")
        }
        guard pending.isEmpty else { return }
        switch stage {
        case .query:
            stage = .decide
            for n in Self.names where stage != .done { send(Self.query, n.id, Self.queryData(n.id), now, link) }
        case .decide:
            before = read
            cap = read.map(Double.init)
            guard let before else { return finish("max_speed unreadable, nothing set") }
            finish("\(before) m/s")
        case .set where atRest:
            stage = .verify
            send(Self.update, 1, Self.updateData, now, link)
        case .verify:
            guard setCode == 0 else { return finish("refused or unanswered (code \(setCode.map(String.init) ?? "none"))") }
            read = nil
            stage = .readback
            send(Self.query, 1, Self.queryData(1), now, link)
        case .readback:
            cap = read.map(Double.init) ?? cap
            finish("max_speed \(before ?? 0) to \(read.map { "\($0)" } ?? "unread") m/s")
        case .set, .done: break
        }
    }
}
