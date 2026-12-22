import Foundation

// The headset's own link to Beni, without the Mac ("BecomeBeni without the Mac", stage 1).
//
// A line-by-line port of the pinned community transport the Mac bridge uses
// (JameZUK/Beni-is-Alive a1f89a0, app/gateway/beni/transport/core.py and secure_session.py, MIT).
// Layers, bottom up: UDP 9007 -> "ucp:sync"/"ucp:ack" -> UCP segments (a KCP-like reliable stream)
// -> MZU framing -> zenoh 1.x (client) -> the MD-TS secure session -> protobuf business messages.
// BeniLinkTests replays sessions recorded from the Python (bridge/tools/beni_link_vectors.py) and
// requires the same bytes out. That proves parity with the Mac, not with Beni: only a live session can.

public enum BeniLinkError: Error, Equatable {
    case malformed(String)
    case crypto(String)
    case replay
}

// MARK: - Bytes

@inline(__always) func u16le(_ v: UInt16) -> [UInt8] { [UInt8(v & 0xFF), UInt8(v >> 8)] }
@inline(__always) func u16be(_ v: UInt16) -> [UInt8] { [UInt8(v >> 8), UInt8(v & 0xFF)] }
@inline(__always) func u32le(_ v: UInt32) -> [UInt8] { (0..<4).map { UInt8((v >> (8 * UInt32($0))) & 0xFF) } }
@inline(__always) func u32be(_ v: UInt32) -> [UInt8] { (0..<4).reversed().map { UInt8((v >> (8 * UInt32($0))) & 0xFF) } }
@inline(__always) func u64be(_ v: UInt64) -> [UInt8] { (0..<8).reversed().map { UInt8((v >> (8 * UInt64($0))) & 0xFF) } }

func readU16le(_ b: [UInt8], _ i: Int) -> UInt16 { UInt16(b[i]) | UInt16(b[i + 1]) << 8 }
func readU32le(_ b: [UInt8], _ i: Int) -> UInt32 { (0..<4).reduce(0) { $0 | UInt32(b[i + $1]) << (8 * UInt32($1)) } }
func readU16be(_ b: [UInt8], _ i: Int) -> UInt16 { UInt16(b[i]) << 8 | UInt16(b[i + 1]) }
func readU32be(_ b: [UInt8], _ i: Int) -> UInt32 { (0..<4).reduce(0) { $0 << 8 | UInt32(b[i + $1]) } }
func readU64be(_ b: [UInt8], _ i: Int) -> UInt64 { (0..<8).reduce(0) { $0 << 8 | UInt64(b[i + $1]) } }

/// zenoh / protobuf variable-length integer.
public func zint(_ value: UInt64) -> [UInt8] {
    var n = value
    var out: [UInt8] = []
    while true {
        let b = UInt8(n & 0x7F)
        n >>= 7
        if n != 0 { out.append(b | 0x80) } else { out.append(b); return out }
    }
}

func zbytes(_ b: [UInt8]) -> [UInt8] { zint(UInt64(b.count)) + b }

struct ByteReader {
    let b: [UInt8]
    var p: Int

    init(_ b: [UInt8], at p: Int = 0) { self.b = b; self.p = p }

    var more: Bool { p < b.count }

    mutating func u8() throws -> UInt8 {
        guard p < b.count else { throw BeniLinkError.malformed("short") }
        defer { p += 1 }
        return b[p]
    }

    mutating func zint() throws -> UInt64 {
        var v: UInt64 = 0
        var s: UInt64 = 0
        while true {
            let c = try u8()
            if s < 64 { v |= UInt64(c & 0x7F) << s }
            s += 7
            if c & 0x80 == 0 { return v }
        }
    }

    mutating func raw(_ n: Int) throws -> [UInt8] {
        guard n >= 0, p + n <= b.count else { throw BeniLinkError.malformed("short") }
        defer { p += n }
        return Array(b[p..<(p + n)])
    }

    mutating func zbytes() throws -> [UInt8] { try raw(Int(try zint())) }

    /// A zenoh extension chain. Beni's InitAck sets the Z flag yet ends with no extension bytes,
    /// so the end of the buffer is an empty chain.
    mutating func exts() throws {
        while true {
            if !more { return }
            let h = try u8()
            let enc = (h >> 5) & 3
            if enc == 1 { _ = try zint() } else if enc == 2 { _ = try zbytes() }
            if h & 0x80 == 0 { return }
        }
    }
}

// MARK: - UCP

public enum UCP {
    public static let sync = Array("ucp:sync".utf8)
    public static let ack = Array("ucp:ack".utf8)
    public static let leave = Array("ucp:leav".utf8)
    public static let signature: UInt8 = 0x51
    public static let fRel: UInt8 = 0x01
    public static let fConst: UInt8 = 0x02
    public static let fMore: UInt8 = 0x02          // on media substreams: more segments of this message follow
    public static let fHB: UInt8 = 0x10
    public static let subMsg = 0, subVideo = 1, subAudio = 2, subDDS = 3
    public static let flagsDDSRel: UInt8 = 0x0F    // reliable zenoh
    public static let flagsHB: UInt8 = 0x12        // heartbeat + BAK trailer, the app's acknowledgement
    public static let mss = 1460
    public static let rto = 0.5

    public struct Segment: Equatable {
        public let flags: UInt8
        public let una: UInt16
        public let sn: UInt16
        public let body: [UInt8]
        public let bakBase: UInt16?
        public let bakHeld: [UInt16]
    }

    public static func segment(_ payload: [UInt8], flags: UInt8, sn: UInt16, una: UInt16, ts: UInt32) -> [UInt8] {
        [signature, flags] + u16le(una) + u16le(sn) + u16le(UInt16(12 + payload.count)) + u32le(ts) + payload
    }

    public static func parse(_ d: [UInt8]) -> [Segment] {
        var out: [Segment] = []
        var i = 0
        while i + 12 <= d.count {
            let sig = d[i], flags = d[i + 1]
            let una = readU16le(d, i + 2), sn = readU16le(d, i + 4), ln = Int(readU16le(d, i + 6))
            if sig != signature || ln < 12 || i + ln > d.count { break }
            var body = Array(d[(i + 12)..<(i + ln)])
            var base: UInt16?
            var held: [UInt16] = []
            if flags & fHB != 0, ln > 23, body[body.count - 11] == 5 {
                let b = readU16le(body, body.count - 10)
                let w1 = readU32le(body, body.count - 8), w2 = readU32le(body, body.count - 4)
                for bit in 0..<32 where (w1 >> UInt32(bit)) & 1 == 1 { held.append(b &+ 1 &+ UInt16(bit)) }
                for bit in 0..<32 where (w2 >> UInt32(bit)) & 1 == 1 { held.append(b &+ 33 &+ UInt16(bit)) }
                base = b
                body.removeLast(11)
            }
            out.append(Segment(flags: flags, una: una, sn: sn, body: body, bakBase: base, bakHeld: held))
            i += ln
        }
        return out
    }

    @inline(__always) static func lessThan(_ a: UInt16, _ b: UInt16) -> Bool { (a &- b) > 0x8000 }
}

/// The client side of UCP: a reliable, ordered stream over datagrams, with Beni's acknowledgement
/// style (an hb segment with a BAK trailer, about 50 a second). Video and audio ride the same
/// sequence space on their own substreams and go to `onMedia`.
public final class UcpEndpoint {
    public typealias Media = (_ substream: Int, _ body: [UInt8], _ flags: UInt8) -> Void

    let send: ([UInt8]) -> Void
    let clock: () -> Double
    var onStream: ([UInt8]) -> Void = { _ in }
    var onHB: (([UInt8]) -> Void)?
    public var onMedia: Media?
    /// Set only for one synchronous ack: the 8-byte RC heartbeat the app sends as that ack's body.
    var hbPayload: (() -> [UInt8])?
    public var keepalive = 0.1

    public private(set) var connected = false
    public private(set) var sndNxt: UInt16 = 0
    public private(set) var rcvNxt: UInt16 = 0
    private(set) var unacked: [(sn: UInt16, payload: [UInt8], lastTx: Double)] = []   // insertion order
    private(set) var rxHold: [UInt16: (Int, [UInt8], UInt8)] = [:]
    var needAck = false
    public private(set) var lastRx: Double
    var lastAck: Double = 0
    public private(set) var stats: [String: Int] = [:]

    init(send: @escaping ([UInt8]) -> Void, clock: @escaping () -> Double) {
        self.send = send
        self.clock = clock
        self.lastRx = clock()
    }

    public var heldCount: Int { rxHold.count }
    public var unackedCount: Int { unacked.count }

    private func bump(_ key: String, _ n: Int = 1) { stats[key, default: 0] += n }

    private func ts() -> UInt32 { UInt32(truncatingIfNeeded: Int64(clock() * 1e6)) }

    func clientSync() { send(UCP.sync) }

    func receive(_ d: [UInt8]) {
        lastRx = clock()
        if d == UCP.leave {
            bump("leave_rx")
            connected = false
            return
        }
        if !connected {
            if d.count >= 7, Array(d[0..<4]) == Array("ucp:".utf8), Array(d[3..<7]) == Array(":ack".utf8) {
                connected = true
                sndNxt = 0
                rcvNxt = 0
            }
            return
        }
        bump("dgrams")
        for seg in UCP.parse(d) {
            bump("segs")
            unacked.removeAll { UCP.lessThan($0.sn, seg.una) }
            if seg.bakBase != nil {
                bump("bak_rx")
                let held = Set(seg.bakHeld)
                unacked.removeAll { held.contains($0.sn) }
            }
            if seg.flags & UCP.fHB != 0 {
                bump("hb")
                if !seg.body.isEmpty { onHB?(seg.body) }
                continue
            }
            let sub = Int((seg.flags >> 2) & 3)
            if seg.flags & UCP.fRel == 0 {
                bump("unrel")
                if !seg.body.isEmpty && sub == UCP.subDDS {
                    onStream(seg.body)
                } else if !seg.body.isEmpty {
                    onMedia?(sub, seg.body, seg.flags)
                }
                continue
            }
            if seg.sn == rcvNxt {
                bump("in_order")
                deliver(sub, seg.body, seg.flags)
                rcvNxt &+= 1
                while let held = rxHold.removeValue(forKey: rcvNxt) {
                    deliver(held.0, held.1, held.2)
                    rcvNxt &+= 1
                }
            } else if UCP.lessThan(rcvNxt, seg.sn) {
                bump("held")
                rxHold[seg.sn] = (sub, seg.body, seg.flags)
            } else {
                bump("dup")
            }
            needAck = true
        }
    }

    private func deliver(_ sub: Int, _ body: [UInt8], _ flags: UInt8) {
        guard !body.isEmpty else { return }
        if sub == UCP.subDDS { onStream(body) } else { onMedia?(sub, body, flags) }
    }

    /// Reliable and ordered, split at the MSS (the far side's MZU parser is a stream parser).
    func write(_ data: [UInt8]) {
        var i = 0
        while i < data.count {
            let chunk = Array(data[i..<min(i + UCP.mss, data.count)])
            let sn = sndNxt
            sndNxt &+= 1
            unacked.append((sn, chunk, clock()))
            send(UCP.segment(chunk, flags: UCP.flagsDDSRel, sn: sn, una: rcvNxt, ts: ts()))
            i += UCP.mss
        }
        needAck = false
    }

    func ack() {
        let body = hbPayload?() ?? []
        if !body.isEmpty { bump("rc_hb_tx") }
        send(UCP.segment((body.isEmpty ? [0xAE] : body) + bakTrailer(), flags: UCP.flagsHB, sn: 0, una: rcvNxt, ts: ts()))
        needAck = false
        lastAck = clock()
        bump("acks_tx")
    }

    func bakTrailer() -> [UInt8] {
        var w1: UInt32 = 0, w2: UInt32 = 0
        for s in rxHold.keys {
            let d = Int(s &- rcvNxt)
            if 1...32 ~= d { w1 |= 1 << UInt32(d - 1) } else if 33...64 ~= d { w2 |= 1 << UInt32(d - 33) }
        }
        return [5] + u16le(rcvNxt) + u32le(w1) + u32le(w2)
    }

    func tick() {
        let now = clock()
        for i in unacked.indices where now - unacked[i].lastTx >= UCP.rto {
            unacked[i].lastTx = now
            bump("rexmit_tx")
            send(UCP.segment(unacked[i].payload, flags: UCP.flagsDDSRel, sn: unacked[i].sn, una: rcvNxt, ts: ts()))
        }
        let since = now - lastAck
        if (needAck && since >= 0.02) || (connected && since >= keepalive) {
            ack()
        }
    }
}

// MARK: - MZU (zenoh over UCP)

enum MZU {
    static let open = 1, ready = 2, close = 3, dataType = 4
    static let magic: [Int: UInt8] = [1: 0xA4, 2: 0xA5, 3: 0xA6, 4: 0xA7]

    static func ctl(_ type: Int, gen: UInt32) -> [UInt8] { [magic[type]!] + u32be(gen) }

    static func data(gen: UInt32, batch: [UInt8]) -> [UInt8] {
        [0xA7] + u16be(UInt16(gen & 0xFFFF)) + u16le(UInt16(batch.count)) + batch
    }

    struct Item: Equatable {
        let type: Int
        let value: UInt32
        let batch: [UInt8]?
    }

    /// The byte-stream parser. A bad record clears the buffer and loses this feed's items, as the
    /// app (and the Python) does.
    final class Parser {
        private var buf: [UInt8] = []
        private(set) var errors = 0

        func feed(_ data: [UInt8]) -> [Item] {
            buf += data
            var out: [Item] = []
            while !buf.isEmpty {
                let m = buf[0]
                if m == 0xA4 || m == 0xA5 || m == 0xA6 {
                    if buf.count < 5 { break }
                    out.append(Item(type: Int(m) - 0xA3, value: readU32be(buf, 1), batch: nil))
                    buf.removeFirst(5)
                } else if m == 0xA7 {
                    if buf.count < 5 { break }
                    let gen16 = readU16be(buf, 1), ln = Int(readU16le(buf, 3))
                    if ln == 0xFFFF { buf.removeAll(); errors += 1; return [] }
                    if buf.count < 5 + ln { break }
                    out.append(Item(type: dataType, value: UInt32(gen16), batch: Array(buf[5..<(5 + ln)])))
                    buf.removeFirst(5 + ln)
                } else {
                    buf.removeAll(); errors += 1; return []
                }
            }
            return out
        }
    }
}

// MARK: - zenoh 1.x (only what Beni's session needs)

enum Zenoh {
    static let proto: UInt8 = 0x09
    static let tInit: UInt8 = 0x01, tOpen: UInt8 = 0x02, tClose: UInt8 = 0x03, tKeepalive: UInt8 = 0x04, tFrame: UInt8 = 0x05
    static let nPush: UInt8 = 0x1D, nDeclare: UInt8 = 0x1E
    static let dKeyexpr: UInt8 = 0x00, dSubscriber: UInt8 = 0x02
    static let pbPut: UInt8 = 0x01
    static let encProtobuf: UInt64 = 13
    static let fA: UInt8 = 0x20, fS: UInt8 = 0x40, fZ: UInt8 = 0x80
    static let waiClient: UInt8 = 2

    static func initSyn(zid: [UInt8], wai: UInt8, batch: UInt16) -> [UInt8] {
        [tInit | fS, proto, UInt8((zid.count - 1) << 4) | wai] + zid + [0x0A] + u16le(batch)
    }

    static func openSyn(leaseMs: UInt64, isn: UInt64, cookie: [UInt8]) -> [UInt8] {
        [tOpen] + zint(leaseMs) + zint(isn) + zbytes(cookie)
    }

    static func keepalive() -> [UInt8] { [tKeepalive] }
    static func close(reason: UInt8 = 0) -> [UInt8] { [tClose | fA, reason] }
    static func frame(sn: UInt32, _ msgs: [UInt8]) -> [UInt8] { [tFrame | fA] + zint(UInt64(sn)) + msgs }

    static func declareSubscriber(id: UInt64, key: String) -> [UInt8] {
        [nDeclare, dSubscriber | fA] + zint(id) + zint(0) + zbytes(Array(key.utf8))
    }

    static func put(key: String, payload: [UInt8]) -> [UInt8] {
        [nPush | fA] + zint(0) + zbytes(Array(key.utf8)) + [pbPut | 0x40] + zint(encProtobuf << 1) + zbytes(payload)
    }

    enum Message: Equatable {
        case initAck(cookie: [UInt8])
        case initSyn
        case openAck(leaseMs: UInt64)
        case openSyn
        case keepalive
        case close(UInt8)
        case frame
        case put(key: String, encoding: UInt64, payload: [UInt8])
        case declareSubscriber(String)
        case other(UInt8)
    }

    static func parseBatch(_ batch: [UInt8], keymap: inout [UInt64: String]) throws -> [Message] {
        var r = ByteReader(batch)
        var out: [Message] = []
        while r.more {
            let h = try r.u8(), mid = h & 0x1F
            if mid == tInit {
                _ = try r.u8()
                let cb = try r.u8()
                _ = try r.raw(Int(cb >> 4) + 1)
                if h & fS != 0 { _ = try r.u8(); _ = try r.raw(2) }
                var cookie: [UInt8] = []
                if h & fA != 0 { cookie = try r.zbytes() }
                if h & fZ != 0 { try r.exts() }
                out.append(h & fA != 0 ? .initAck(cookie: cookie) : .initSyn)
            } else if mid == tOpen {
                let lease = try r.zint()
                _ = try r.zint()
                if h & fA == 0 { _ = try r.zbytes() }
                if h & fZ != 0 { try r.exts() }
                out.append(h & fA != 0 ? .openAck(leaseMs: lease * (h & fS != 0 ? 1000 : 1)) : .openSyn)
            } else if mid == tKeepalive {
                if h & fZ != 0 { try r.exts() }
                out.append(.keepalive)
            } else if mid == tClose {
                out.append(.close(try r.u8()))
            } else if mid == tFrame {
                _ = try r.zint()
                if h & fZ != 0 { try r.exts() }
                out.append(.frame)
                out += try parseNetwork(&r, keymap: &keymap)
            } else {
                out.append(.other(mid))
                break
            }
        }
        return out
    }

    private static func wireExpr(_ r: inout ByteReader, _ h: UInt8, _ keymap: [UInt64: String]) throws -> String {
        let scope = try r.zint()
        let suffix = h & fA != 0 ? String(decoding: try r.zbytes(), as: UTF8.self) : ""
        return scope != 0 ? (keymap[scope] ?? "") + suffix : suffix
    }

    private static func parseNetwork(_ r: inout ByteReader, keymap: inout [UInt64: String]) throws -> [Message] {
        var out: [Message] = []
        while r.more {
            let h = try r.u8(), mid = h & 0x1F
            if mid == nPush {
                let key = try wireExpr(&r, h, keymap)
                if h & fZ != 0 { try r.exts() }
                let bh = try r.u8()
                if bh & 0x1F != pbPut { out.append(.other(bh)); break }
                if bh & 0x20 != 0 { _ = try r.zint(); _ = try r.zbytes() }
                var enc: UInt64 = 0
                if bh & 0x40 != 0 {
                    let e = try r.zint()
                    enc = e >> 1
                    if e & 1 != 0 { _ = try r.zbytes() }
                }
                if bh & fZ != 0 { try r.exts() }
                out.append(.put(key: key, encoding: enc, payload: try r.zbytes()))
            } else if mid == nDeclare {
                if h & fA != 0 { _ = try r.zint() }
                if h & fZ != 0 { try r.exts() }
                let dh = try r.u8(), did = dh & 0x1F
                if did == dKeyexpr {
                    let eid = try r.zint()
                    keymap[eid] = try wireExpr(&r, dh, keymap)
                } else if did == dSubscriber {
                    _ = try r.zint()
                    out.append(.declareSubscriber(try wireExpr(&r, dh, keymap)))
                } else {
                    out.append(.other(did))
                    break
                }
                if dh & fZ != 0 { try r.exts() }
            } else {
                out.append(.other(mid))
                break
            }
        }
        return out
    }
}

// MARK: - Security envelope and protobuf

public enum BeniEnvelope {
    static let encoding = Array("application/protobuf".utf8)

    static func lp16(_ b: [UInt8]) -> [UInt8] { u16be(UInt16(b.count)) + b }

    /// Appended after the AAD prefix on the zenoh channel: |topic| topic |encoding| encoding.
    public static func aadSuffix(_ topic: String) -> [UInt8] { lp16(Array(topic.utf8)) + lp16(encoding) }

    static func control(_ ctl: [UInt8]) -> [UInt8] { [0x2A] + zint(UInt64(ctl.count)) + ctl }
    static func sealed(_ record: [UInt8]) -> [UInt8] { [0x18, 0x01, 0x22] + zint(UInt64(record.count)) + record }

    enum Parsed: Equatable { case sealed([UInt8]), control([UInt8]) }

    static func parse(_ p: [UInt8]) throws -> Parsed {
        var r = ByteReader(p)
        var version: UInt8?
        var record: [UInt8]?
        var ctl: [UInt8]?
        while r.more {
            let t = try r.u8()
            if t == 0x18 {
                version = try r.u8()
                if version != 1 { throw BeniLinkError.malformed("envelope version") }
            } else if t == 0x22 || t == 0x2A {
                let v = try r.zbytes()
                if t == 0x22 { record = v } else { ctl = v }
            } else {
                throw BeniLinkError.malformed("envelope tag")
            }
        }
        if let record, version == 1, ctl == nil { return .sealed(record) }
        if let ctl, record == nil, version == nil { return .control(ctl) }
        throw BeniLinkError.malformed("envelope")
    }
}

public enum Protobuf {
    public enum Value: Equatable {
        case varint(UInt64)
        case bytes([UInt8])
        case fixed64([UInt8])
        case fixed32([UInt8])

        public var uint: UInt64? { if case let .varint(v) = self { return v }; return nil }
        public var sint: Int64? { uint.map { Int64(bitPattern: ($0 >> 1) ^ (0 &- ($0 & 1))) } }
        public var data: [UInt8]? { if case let .bytes(b) = self { return b }; return nil }
        public var float: Float? {
            if case let .fixed32(b) = self { return Float(bitPattern: readU32le(b, 0)) }
            return nil
        }
    }

    public static func key(_ tag: Int, _ wire: Int) -> [UInt8] { zint(UInt64(tag << 3 | wire)) }
    public static func u32(_ tag: Int, _ v: UInt64) -> [UInt8] { key(tag, 0) + zint(v) }
    public static func f32(_ tag: Int, _ v: Float) -> [UInt8] {
        key(tag, 5) + (0..<4).map { UInt8(truncatingIfNeeded: v.bitPattern >> (8 * UInt32($0))) }
    }
    public static func bytes(_ tag: Int, _ b: [UInt8]) -> [UInt8] { key(tag, 2) + zint(UInt64(b.count)) + b }

    public static func decode(_ b: [UInt8]) throws -> [Int: [Value]] {
        var r = ByteReader(b)
        var out: [Int: [Value]] = [:]
        while r.more {
            let k = try r.zint()
            let tag = Int(k >> 3), wire = Int(k & 7)
            let v: Value
            switch wire {
            case 0: v = .varint(try r.zint())
            case 2: v = .bytes(try r.zbytes())
            case 1: v = .fixed64(try r.raw(8))
            case 5: v = .fixed32(try r.raw(4))
            default: throw BeniLinkError.malformed("wire type")
            }
            out[tag, default: []].append(v)
        }
        return out
    }

    /// <Name>Req{1: WireHeader{1: seqNum}, 2: data}
    public static func wrapRequest(seq: UInt32, data: [UInt8]) -> [UInt8] {
        bytes(1, u32(1, UInt64(seq))) + bytes(2, data)
    }

    /// (seqNum, data fields) of a reply or status message.
    public static func parseMessage(_ payload: [UInt8]) throws -> (seq: UInt32, data: [Int: Value]) {
        let top = try decode(payload)
        var seq: UInt32 = 0
        if let header = top[1]?.first?.data {
            seq = UInt32(truncatingIfNeeded: try decode(header)[1]?.first?.uint ?? 0)
        }
        let fields = try decode(top[2]?.first?.data ?? [])
        return (seq, fields.compactMapValues { $0.first })
    }
}
