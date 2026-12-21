// BecomeBeni wire types, carried over unchanged from Beni Nod 7 (Pan/PanLink.swift).
import Foundation
import Network
import CryptoKit
import Security
import Observation
import simd

/// Only authenticated Mac challenges can solicit a horizontal angle. Live
/// mode adds a receipt for the last frame observed by the active scene.
struct PanChannel {
    private let key: SymmetricKey
    let id: String
    private(set) var sequence: UInt64 = 0

    init(code: String, id: String = UUID().uuidString.lowercased()) {
        self.key = SymmetricKey(data: Data(code.utf8))
        self.id = id
    }

    init(pairedKey: SymmetricKey, id: String = UUID().uuidString.lowercased()) {
        self.key = pairedKey
        self.id = id
    }

    // ---- BecomeBeni: no code. A hello signed with the provisioned base key, a session key from
    // both sides' nonces (the Mac's FpvHeadset.welcome and session_key).

    static func nonce() -> String {
        var bytes = [UInt8](repeating: 0, count: 16)
        _ = SecRandomCopyBytes(kSecRandomDefault, bytes.count, &bytes)
        return bytes.map { String(format: "%02x", $0) }.joined()
    }

    /// began: the headset had begun this FPV run (Begin), so the Mac carries on with no Begin.
    static func hello(id: String, nonce: String, base: Data, began: Bool = false) -> Data {
        let body = Data("pan2 hello \(id) \(nonce)\(began ? " began" : "")".utf8)
        return body + Data(HMAC<SHA256>.authenticationCode(for: body, using: SymmetricKey(data: base)))
    }

    /// The menu's Practice button: asks a Mac that waits at its word prompt for a PRACTICE run
    /// (a stand-in Beni; it can never start a real one).
    static func practiceRequest(nonce: String, base: Data) -> Data {
        let body = Data("pan2 practice \(nonce)".utf8)
        return body + Data(HMAC<SHA256>.authenticationCode(for: body, using: SymmetricKey(data: base)))
    }

    /// The Mac's welcome for this hello: the session channel, or nil.
    static func welcome(_ packet: Data, id: String, nonce: String, base: Data) -> PanChannel? {
        guard (33...220).contains(packet.count), packet.starts(with: "pan2 welcome ".utf8) else { return nil }
        let body = Data(packet.dropLast(32))
        let baseKey = SymmetricKey(data: base)
        guard HMAC<SHA256>.isValidAuthenticationCode(Data(packet.suffix(32)), authenticating: body, using: baseKey),
              let text = String(data: body, encoding: .ascii) else { return nil }
        let f = text.components(separatedBy: " ")
        guard f.count == 5, f[2] == id, f[3] == nonce, f[4].count == 32, f[4].allSatisfy(\.isHexDigit) else { return nil }
        let label = Data("BeniFPV-session-v1/\(nonce)/\(f[4])".utf8)
        let key = SymmetricKey(data: Data(HMAC<SHA256>.authenticationCode(for: label, using: baseKey)))
        return PanChannel(pairedKey: key, id: id)
    }

    /// Sealing for this session's voice frames (a new key at every rejoin).
    var voiceSealer: VoiceSealer { VoiceSealer(sessionKey: key, sid: id) }

    /// A signed message from the Mac for this session other than a challenge, as its fields
    /// after "pan1 <id>" (e.g. ["state", "beniLost", ...]).
    func message(_ packet: Data) -> [String]? {
        guard (33...220).contains(packet.count) else { return nil }
        let body = Data(packet.dropLast(32))
        guard HMAC<SHA256>.isValidAuthenticationCode(Data(packet.suffix(32)), authenticating: body, using: key),
              let text = String(data: body, encoding: .ascii) else { return nil }
        let f = text.components(separatedBy: " ")
        guard f.count >= 3, f[0] == "pan1", f[1] == id, f[2] != "ask" else { return nil }
        return Array(f.dropFirst(2))
    }

    static func shortKey(_ digits: String, pair: Data) -> SymmetricKey? {
        guard digits.utf8.count == 6, digits.utf8.allSatisfy({ (48...57).contains($0) }),
              pair.count == 32 else { return nil }
        let label = Data("BeniPan-short-v1/\(digits)".utf8)
        return SymmetricKey(data: Data(HMAC<SHA256>.authenticationCode(
            for: label, using: SymmetricKey(data: pair))))
    }

    static func installedPair() -> Data? {
        guard let library = FileManager.default.urls(for: .libraryDirectory, in: .userDomainMask).first else {
            return nil
        }
        var file = library.appendingPathComponent("beni-pan-pair-v1.bin")
        guard let data = try? Data(contentsOf: file), data.count == 32 else { return nil }
        var values = URLResourceValues()
        values.isExcludedFromBackup = true
        try? file.setResourceValues(values)
        return data
    }

    func packet(_ fields: String) -> Data {
        let body = Data("pan1 \(id) \(fields)".utf8)
        return body + Data(HMAC<SHA256>.authenticationCode(for: body, using: key))
    }

    func videoFragment(_ packet: Data) -> PanFragment? {
        guard (45...1144).contains(packet.count), packet.starts(with: "bpv1".utf8),
              HMAC<SHA256>.isValidAuthenticationCode(packet.suffix(32),
                  authenticating: Data(id.utf8) + packet.dropLast(32), using: key) else { return nil }
        let header = [UInt8](packet.prefix(12))
        let id = header[4...7].reduce(UInt32(0)) { $0 << 8 | UInt32($1) }
        let index = Int(header[8]) << 8 | Int(header[9])
        let count = Int(header[10]) << 8 | Int(header[11])
        guard id > 0, (1...48).contains(count), index < count else { return nil }
        return PanFragment(id: id, index: index, count: count, data: packet.dropFirst(12).dropLast(32))
    }

    /// Beni Nod picture tag from Headset Look on the Mac: bpt2, as bpt1 with an i32 camera yaw in
    /// hundredths of a degree, right positive, after the pitch.
    func lookTag(_ packet: Data) -> PanTag? {
        guard packet.count == 55, packet.starts(with: "bpt2".utf8),
              HMAC<SHA256>.isValidAuthenticationCode(packet.suffix(32),
                  authenticating: Data(id.utf8) + packet.dropLast(32), using: key) else { return nil }
        let b = [UInt8](packet.prefix(23))
        func u32(_ i: Int) -> UInt32 { b[i...(i+3)].reduce(UInt32(0)) { $0 << 8 | UInt32($1) } }
        let focal = Double(UInt16(b[20]) << 8 | UInt16(b[21])) / 10
        let up = Int32(bitPattern: u32(8))
        let yaw = Int32(bitPattern: u32(12))
        guard (100...400).contains(focal), abs(up) <= 9000, abs(yaw) <= 18000 else { return nil }
        return PanTag(id: u32(4), up: Int(up), focal: focal, noPicture: b[22] & 1 == 1,
                      yaw: Int(yaw), yawHeld: b[22] & 2 == 2, flags: b[22])
    }

    /// Beni Nod picture tag from Headset View on the Mac: bpt1, u32 picture, i32 camera-up
    /// hundredths of a degree, u32 Mac ms, u16 focal tenths of a pixel at 384x288, u8 flags.
    func viewTag(_ packet: Data) -> PanTag? {
        guard packet.count == 51, packet.starts(with: "bpt1".utf8),
              HMAC<SHA256>.isValidAuthenticationCode(packet.suffix(32),
                  authenticating: Data(id.utf8) + packet.dropLast(32), using: key) else { return nil }
        let b = [UInt8](packet.prefix(19))
        func u32(_ i: Int) -> UInt32 { b[i...(i+3)].reduce(UInt32(0)) { $0 << 8 | UInt32($1) } }
        let focal = Double(UInt16(b[16]) << 8 | UInt16(b[17])) / 10
        let up = Int32(bitPattern: u32(8))
        guard (100...400).contains(focal), abs(up) <= 9000 else { return nil }
        return PanTag(id: u32(4), up: Int(up), focal: focal, noPicture: b[18] & 1 == 1)
    }

    mutating func challenge(_ packet: Data) -> (String, String)? {
        guard (33...220).contains(packet.count) else { return nil }
        let body = Data(packet.dropLast(32))
        guard HMAC<SHA256>.isValidAuthenticationCode(Data(packet.suffix(32)), authenticating: body, using: key),
              let text = String(data: body, encoding: .ascii) else { return nil }
        let fields = text.components(separatedBy: " ")
        guard fields.count == 6, fields[0] == "pan1", fields[1] == id, fields[2] == "ask",
              let n = UInt64(fields[3]), n > sequence, fields[4].count == 24,
              fields[4].allSatisfy(\.isHexDigit) else { return nil }
        sequence = n
        return ("\(n) \(fields[4])", fields[5])
    }

    static func heading(_ v: SIMD3<Double>?) -> Double? {
        guard let v, v.x.isFinite, v.y.isFinite, v.z.isFinite, abs(v.y) < 0.71,
              (0.99...1.01).contains(v.x*v.x + v.y*v.y + v.z*v.z) else { return nil }
        return atan2(v.x, -v.z)
    }

    static func yaw(_ heading: Double, from zero: Double) -> Int? {
        let d = heading - zero
        let degrees = atan2(sin(d), cos(d)) * 180 / .pi
        guard degrees.isFinite, abs(degrees) <= 25 else { return nil }
        return Int((degrees * 10).rounded())
    }

    /// Head elevation in radians, positive looking up. Any head direction, straight up and
    /// down included: nod mode only, so the 0.71 heading limit does not apply.
    /// Look mode heading: any elevation short of straight up or down, unlike heading's limit.
    static func lookHeading(_ v: SIMD3<Double>?) -> Double? {
        guard let v, v.x.isFinite, v.y.isFinite, v.z.isFinite,
              (0.99...1.01).contains(v.x*v.x + v.y*v.y + v.z*v.z), v.x*v.x + v.z*v.z >= 0.04 else { return nil }
        return atan2(v.x, -v.z)
    }

    static func elevation(_ v: SIMD3<Double>?) -> Double? {
        guard let v, v.x.isFinite, v.y.isFinite, v.z.isFinite,
              (0.99...1.01).contains(v.x*v.x + v.y*v.y + v.z*v.z) else { return nil }
        return asin(max(-1, min(1, v.y)))
    }

    /// Tenths of a degree from the elevation at Begin, positive looking up, clamped to 25°.
    /// no limit on how far the head moves. Beni stops at its own end.
    static func pitch(_ elevation: Double, from zero: Double) -> Int? {
        let degrees = (elevation - zero) * 180 / .pi
        guard degrees.isFinite else { return nil }
        return Int((max(-25, min(25, degrees)) * 10).rounded())
    }
}

struct PanTag: Equatable {
    let id: UInt32
    let up: Int           // camera pitch when the picture was taken, hundredths, up positive
    let focal: Double     // pixels at 384x288
    let noPicture: Bool
    var yaw = 0           // Headset Look: camera yaw of the picture, hundredths, right positive
    var yawHeld = false   // the Mac lost the picture chain; yaw is the last known
    var flags: UInt8 = 0  // FPV: 4 look paused, bits 3-4 the gear (0 Soft, 1 Standard, 2 Sport), 32 no dim, 64 dark
}

/// Head yaw from the heading at Begin, unwrapped across ±180°, right positive, in tenths
/// clamped to ±90°. A heading that cannot be read (head straight up or down) keeps the last.
struct LookYaw {
    private var last: Double?
    private var total = 0.0

    init(zero: Double? = nil) { last = zero }

    mutating func update(_ heading: Double?) -> Int {
        if let heading, heading.isFinite {
            if let last {
                let d = heading - last
                total += atan2(sin(d), cos(d))
            }
            last = heading
        }
        let degrees = total * 180 / .pi
        return Int((max(-90, min(90, degrees)) * 10).rounded())
    }
}

/// Beni Nod's camera panel: true angular size, pitched by the picture's camera pitch.
enum NodGeometry {
    static let distance: Float = 2.0

    static func panel(focal: Double, distance: Float = distance) -> SIMD2<Float> {
        let f = Float(max(100, min(400, focal)))
        return [distance * 384 / f, distance * 288 / f]
    }

    static func pitch(_ hundredths: Int) -> Float {
        Float(max(-9000, min(9000, hundredths))) / 100 * .pi / 180
    }

    /// The panel's turn about the vertical for a camera yaw, right positive. RealityKit turns
    /// left for a positive angle about +y, so a right yaw is a negative angle.
    static func yaw(_ hundredths: Int) -> Float {
        -Float(max(-18000, min(18000, hundredths))) / 100 * .pi / 180
    }

    /// Yaw first, then pitch, about the head position: where the picture's camera looked.
    static func orientation(up: Int, yaw: Int) -> simd_quatf {
        simd_quatf(angle: Self.yaw(yaw), axis: [0, 1, 0]) * simd_quatf(angle: pitch(up), axis: [1, 0, 0])
    }

    /// Yaw of the head's forward direction about the vertical, for the panel's anchor.
    static func heading(_ head: simd_float4x4) -> Float {
        let z = head.columns.2
        return atan2(-z.x, z.z)
    }
}

struct PanFragment {
    let id: UInt32
    let index: Int
    let count: Int
    let data: Data
}

struct PanPicture: Sendable {
    let id: UInt32
    let received: ContinuousClock.Instant
    let jpeg: Data
}

/// One incomplete picture at most. A newer authenticated frame immediately
/// retires any unfinished older frame. A duplicate cannot reset its age.
struct PanAssembler {
    private var latest: UInt32 = 0
    private var first = ContinuousClock.now
    private var parts: [Data?] = []
    private var received = 0

    mutating func push(_ part: PanFragment, at now: ContinuousClock.Instant = .now) -> PanPicture? {
        // Numbers far below the last one: the Mac started counting again (a new segment or a
        // new run without an end), so start again instead of dropping every picture.
        if part.id > 0, part.id + 300 < latest { latest = 0; parts = [] }
        guard part.id > 0, part.id >= latest, (1...48).contains(part.count),
              (0..<part.count).contains(part.index), (1...1100).contains(part.data.count) else { return nil }
        if part.id > latest {
            latest = part.id
            first = now
            received = 0
            parts = Array(repeating: nil, count: part.count)
        }
        guard parts.count == part.count, parts[part.index] == nil,
              now >= first, first.duration(to: now) < .milliseconds(120) else { return nil }
        parts[part.index] = part.data
        received += 1
        guard received == parts.count else { return nil }
        var jpeg = Data()
        jpeg.reserveCapacity(parts.count * 1100)
        for case let bytes? in parts { jpeg.append(bytes) }
        parts = []
        return PanPicture(id: latest, received: first, jpeg: jpeg)
    }
}
