import CryptoKit
import Foundation

/// The app side of one owner session with Beni: UCP connect, zenoh open, the secure HELLO /
/// confirm, then sealed business messages. A pure state machine with no sockets or timers of its
/// own: the caller sends datagrams with `send`, feeds received ones to `receive`, calls `tick`
/// about every 10-20 ms, and supplies the clock and random bytes (so tests replay it exactly).
///
/// Port of AppCore in the pinned transport. Requests are only the ones the caller makes; this
/// type never moves Beni by itself. `sendHeartbeat` is the drive path and is not used until the
/// direct-mode drive stage.
public final class BeniLinkSession: BeniRequests {
    public enum State: String { case sync, opening = "init", open, hello, confirm, ready, closed }

    public static let securityTopicApp = "app/security/session"
    public static let securityTopicDevice = "device/security/session"

    public private(set) var state: State = .sync
    public let ucp: UcpEndpoint
    public private(set) var deviceReady = false
    public private(set) var responses: [UInt32: (topic: String, plain: [UInt8])] = [:]
    public private(set) var log: [String] = []

    /// Every decrypted business message (status, data and replies), as (topic, protobuf bytes).
    public var onPlain: ((String, [UInt8]) -> Void)?

    private let identity: BeniOwnerIdentity
    private let appPub: [UInt8]
    private let clock: () -> Double
    private let random: (Int) -> [UInt8]
    private let gen: UInt32
    private let mz = MZU.Parser(), mzHB = MZU.Parser()
    private var keymap: [UInt64: String] = [:]
    private let zid: [UInt8]
    private var txSN: UInt32
    private let leaseMs: UInt64 = 10_000
    private var lastKeepalive: Double = 0
    private var lastControl: Double = 0
    private var channel: BeniSecureChannel?
    private var reqID: UInt32 = 0
    private var appNonce: [UInt8] = []
    private var helloMessage: [UInt8] = []
    private var seq: UInt32

    public init(identity: BeniOwnerIdentity, send: @escaping ([UInt8]) -> Void, clock: @escaping () -> Double,
                random: @escaping (Int) -> [UInt8] = BeniLinkSession.systemRandom, gen: UInt32 = 1) {
        self.identity = identity
        self.appPub = identity.publicKey
        self.clock = clock
        self.random = random
        self.gen = gen
        self.ucp = UcpEndpoint(send: send, clock: clock)
        zid = random(16)
        txSN = readU32be(random(4), 0) & 0x0FFF_FFFF
        seq = UInt32(readU16be(random(2), 0)) | 1
        ucp.onStream = { [unowned self] in self.onStream($0, parser: self.mz) }
        ucp.onHB = { [unowned self] body in
            if body.first == 0xA7 { self.onStream(body, parser: self.mzHB) }
        }
    }

    public static func systemRandom(_ n: Int) -> [UInt8] {
        var g = SystemRandomNumberGenerator()
        return (0..<n).map { _ in UInt8.random(in: 0...255, using: &g) }
    }

    public var isReady: Bool { state == .ready && ucp.connected }

    private func note(_ s: String) {
        if log.count < 500 { log.append(s) }
    }

    // MARK: lower layers

    public func start() {
        ucp.clientSync()
        lastControl = clock()
    }

    public func receive(_ d: [UInt8]) {
        let was = ucp.connected
        ucp.receive(d)
        if !was && ucp.connected {
            note("UCP connected")
            ucp.write(MZU.ctl(MZU.open, gen: gen))
            zsend(Zenoh.initSyn(zid: zid, wai: Zenoh.waiClient, batch: 1457))
            state = .opening
        }
    }

    private func zsend(_ batch: [UInt8]) { ucp.write(MZU.data(gen: gen, batch: batch)) }

    private func onStream(_ data: [UInt8], parser: MZU.Parser) {
        for item in parser.feed(data) {
            if item.type == MZU.dataType {
                if item.value != gen & 0xFFFF { note("drop a7 for another generation"); continue }
                onBatch(item.batch ?? [])
            } else if item.type == MZU.ready && item.value == gen {
                deviceReady = true
            } else if item.type == MZU.close && item.value == gen {
                note("device closed the session")
                state = .closed
            }
        }
    }

    private func onBatch(_ batch: [UInt8]) {
        let messages: [Zenoh.Message]
        do {
            messages = try Zenoh.parseBatch(batch, keymap: &keymap)
        } catch {
            note("zenoh batch parse error")
            return
        }
        for m in messages {
            switch m {
            case let .initAck(cookie) where state == .opening:
                zsend(Zenoh.openSyn(leaseMs: leaseMs, isn: UInt64(txSN), cookie: cookie))
                state = .open
            case .openAck where state == .open:
                zframe(Zenoh.declareSubscriber(id: 1, key: "device/**"))
                ucp.write(MZU.ctl(MZU.ready, gen: gen))
                state = .hello
                hello(resend: false)
            case let .put(key, _, payload):
                do {
                    try onSample(topic: key, payload: payload)
                } catch {
                    note("sample on \(key) dropped: \(error)")
                }
            case let .close(reason):
                note("zenoh close \(reason)")
                state = .closed
            default:
                break
            }
        }
    }

    private func zframe(_ msgs: [UInt8]) {
        zsend(Zenoh.frame(sn: txSN, msgs))
        txSN &+= 1
    }

    private func put(_ topic: String, _ payload: [UInt8]) { zframe(Zenoh.put(key: topic, payload: payload)) }

    // MARK: secure session

    private func newRequestID(_ prev: UInt32) -> UInt32 {
        while true {
            let r = readU32be(random(4), 0)
            if r != 0 && r != prev { return r }
        }
    }

    private func hello(resend: Bool) {
        if !resend {
            reqID = newRequestID(reqID)
            appNonce = random(32)
            helloMessage = BeniEnvelope.control((try? BeniSecure.controlEncode(
                type: BeniSecure.helloApp, pairID: identity.pairID, reqID: reqID, payload: appNonce)) ?? [])
        }
        put(Self.securityTopicApp, helloMessage)
        lastControl = clock()
        note(resend ? "HELLO resent" : "HELLO")
    }

    private func confirm() {
        guard let channel else { return }
        guard let msg = try? BeniSecure.controlEncode(type: BeniSecure.confirmApp, pairID: identity.pairID,
                                                      reqID: reqID, payload: channel.th),
              let record = try? channel.seal(msg, aadSuffix: BeniEnvelope.aadSuffix(Self.securityTopicApp)) else { return }
        put(Self.securityTopicApp, BeniEnvelope.sealed(record))
        lastControl = clock()
    }

    private func onSample(topic: String, payload: [UInt8]) throws {
        let envelope = try BeniEnvelope.parse(payload)
        if topic == Self.securityTopicDevice {
            switch envelope {
            case let .control(body):
                let c = try BeniSecure.controlDecode(body)
                guard c.pairID == identity.pairID, c.reqID == reqID else { return }
                if c.type == BeniSecure.helloDevice && state == .hello {
                    let devNonce = Array(c.payload[0..<32]), sid = Array(c.payload[32...])
                    let keys = try BeniSecure.derive(ch: BeniSecure.chZenoh, privateKey: identity.privateKey,
                                                     pairID: identity.pairID, reqID: reqID, appPub: appPub,
                                                     devPub: identity.devicePublicKey, appNonce: appNonce,
                                                     devNonce: devNonce, sessionID: sid, peerPub: identity.devicePublicKey)
                    channel = BeniSecureChannel(ch: BeniSecure.chZenoh, role: 0, pairID: identity.pairID, reqID: reqID,
                                                sessionID: sid, th: keys.th, kApp: keys.kApp, kDev: keys.kDev)
                    note("keys derived, sending sealed confirm")
                    state = .confirm
                    confirm()
                } else if c.type == BeniSecure.error {
                    note("security error \(readU16be(c.payload, 0))")
                } else if c.type == BeniSecure.status {
                    note("security status \(c.payload.first ?? 0) (pairing not approved?)")
                }
            case let .sealed(record):
                guard let channel else { return }
                let msg = try channel.open(record, aadSuffix: BeniEnvelope.aadSuffix(Self.securityTopicDevice))
                let c = try BeniSecure.controlDecode(msg)
                if c.type == BeniSecure.confirmDevice && c.payload == channel.th && c.reqID == reqID {
                    state = .ready
                    note("secure session ready")
                }
            }
            return
        }
        guard case let .sealed(record) = envelope, let channel else {
            note("drop sample on \(topic)")
            return
        }
        let plain = try channel.open(record, aadSuffix: BeniEnvelope.aadSuffix(topic))
        onPlain?(topic, plain)
        guard topic.contains("/cmd/") else { return }
        if let reply = try? Protobuf.parseMessage(plain) {
            responses[reply.seq] = (topic, plain)
            if responses.count > 100, let oldest = responses.keys.min() { responses[oldest] = nil }
        }
    }

    // MARK: business

    /// The reply to one request, once. Late replies nobody took are dropped, oldest first.
    public func take(_ seq: UInt32) -> (topic: String, plain: [UInt8])? { responses.removeValue(forKey: seq) }

    public func isWaiting(_ sn: UInt16) -> Bool { ucp.unacked.contains { $0.sn == sn } }
    public var nextPacket: UInt16 { ucp.sndNxt }

    /// A sealed request. `topic` defaults to app<path>_req; some commands use another key.
    @discardableResult
    public func request(_ path: String, data: [UInt8], topic: String? = nil) throws -> UInt32 {
        guard state == .ready, let channel else { throw BeniLinkError.malformed("session not ready") }
        seq = seq &+ 1
        if seq == 0 { seq = 1 }
        let key = topic ?? "app" + path + "_req"
        let plain = Protobuf.wrapRequest(seq: seq, data: data)
        put(key, BeniEnvelope.sealed(try channel.seal(plain, aadSuffix: BeniEnvelope.aadSuffix(key))))
        return seq
    }

    /// One-way sealed publication of an already wrapped message (e.g. talk-back audio).
    public func putPlain(topic: String, plain: [UInt8]) throws {
        guard state == .ready, let channel else { throw BeniLinkError.malformed("session not ready") }
        put(topic, BeniEnvelope.sealed(try channel.seal(plain, aadSuffix: BeniEnvelope.aadSuffix(topic))))
    }

    /// One acknowledgement carrying the 8-byte RC heartbeat, exactly as the app sends it. Never
    /// retransmitted or repeated by the session.
    public func sendHeartbeat(_ word: [UInt8]) {
        precondition(word.count == 8, "heartbeat must be 8 bytes")
        ucp.hbPayload = { word }
        defer { ucp.hbPayload = nil }
        ucp.ack()
    }

    public func tick() {
        let now = clock()
        ucp.tick()
        if state == .sync && now - lastControl > 0.3 { start() }
        if (state == .hello || state == .confirm) && now - lastControl > 2.0 {
            if state == .hello { hello(resend: true) } else { confirm() }
        }
        if (state == .hello || state == .confirm || state == .ready)
            && now - lastKeepalive > Double(leaseMs) / 4000 {
            zsend(Zenoh.keepalive())
            lastKeepalive = now
        }
    }

    /// Close politely: MZU close and zenoh close if connected, then "ucp:leav". Beni accepts one
    /// owner session; leaving lets Pilot (or the Mac) take it at once.
    public func close() {
        if ucp.connected {
            ucp.write(MZU.ctl(MZU.close, gen: gen))
            zsend(Zenoh.close())
        }
        ucp.send(UCP.leave)
    }
}
