import CryptoKit
import Foundation

/// The owner identity a Bluetooth pairing produced (the Mac's ~/.config/beni-fpv/pair.json):
/// the app's X25519 key, the 16-byte pair id and Beni's public key. Nothing else is needed to open
/// a session; there is no per-session Bluetooth or cloud step.
public struct BeniOwnerIdentity {
    public let privateKey: Curve25519.KeyAgreement.PrivateKey
    public let pairID: [UInt8]
    public let devicePublicKey: [UInt8]

    public init(privateKey: [UInt8], pairID: [UInt8], devicePublicKey: [UInt8]) throws {
        guard pairID.count == 16, devicePublicKey.count == 32, privateKey.count == 32 else {
            throw BeniLinkError.malformed("owner identity")
        }
        self.privateKey = try Curve25519.KeyAgreement.PrivateKey(rawRepresentation: privateKey)
        self.pairID = pairID
        self.devicePublicKey = devicePublicKey
    }

    /// pair.json: {"identity_priv": hex, "pair_id": hex, "device_pub": hex}
    public init(json: Data) throws {
        guard let object = try JSONSerialization.jsonObject(with: json) as? [String: Any],
              let priv = (object["identity_priv"] as? String).flatMap(hexBytes),
              let pair = (object["pair_id"] as? String).flatMap(hexBytes),
              let device = (object["device_pub"] as? String).flatMap(hexBytes) else {
            throw BeniLinkError.malformed("owner identity file")
        }
        try self.init(privateKey: priv, pairID: pair, devicePublicKey: device)
    }

    public var publicKey: [UInt8] { Array(privateKey.publicKey.rawRepresentation) }

    /// The same three values as pair.json, for the Keychain.
    public var json: Data {
        let object = ["identity_priv": hexString(Array(privateKey.rawRepresentation)),
                      "pair_id": hexString(pairID), "device_pub": hexString(devicePublicKey)]
        return (try? JSONSerialization.data(withJSONObject: object, options: [.sortedKeys])) ?? Data()
    }
}

public func hexBytes(_ s: String) -> [UInt8]? {
    let chars = Array(s.utf8)
    guard chars.count % 2 == 0 else { return nil }
    var out: [UInt8] = []
    out.reserveCapacity(chars.count / 2)
    var i = 0
    while i < chars.count {
        guard let hi = hexNibble(chars[i]), let lo = hexNibble(chars[i + 1]) else { return nil }
        out.append(hi << 4 | lo)
        i += 2
    }
    return out
}

private func hexNibble(_ c: UInt8) -> UInt8? {
    switch c {
    case 48...57: return c - 48
    case 97...102: return c - 87
    case 65...70: return c - 55
    default: return nil
    }
}

public func hexString(_ b: [UInt8]) -> String {
    let digits = Array("0123456789abcdef".utf8)
    var out: [UInt8] = []
    out.reserveCapacity(b.count * 2)
    for x in b { out.append(digits[Int(x >> 4)]); out.append(digits[Int(x & 15)]) }
    return String(decoding: out, as: UTF8.self)
}

/// The MD-TS secure session (security version 1) on the zenoh channel.
public enum BeniSecure {
    public static let chZenoh: UInt8 = 2
    public static let dirApp: UInt8 = 0, dirDevice: UInt8 = 1
    public static let helloApp: UInt8 = 4, helloDevice: UInt8 = 5, confirmApp: UInt8 = 6, confirmDevice: UInt8 = 7
    public static let status: UInt8 = 3, error: UInt8 = 0x7F
    static let payloadLength: [UInt8: Int] = [1: 32, 2: 32, 3: 1, 4: 32, 5: 40, 6: 32, 7: 32, 0x7F: 2]
    static let labelHS = Array("MD-TS-HS".utf8) + [0], labelKey = Array("MD-TS-KEY".utf8) + [0]
    static let labelAAD = Array("MD-TS-AAD".utf8) + [0]
    public static let replayWindow: UInt64 = 4096

    /// 01 01 type | pairId[16] | reqId u32 BE | payload
    public static func controlEncode(type: UInt8, pairID: [UInt8], reqID: UInt32, payload: [UInt8]) throws -> [UInt8] {
        guard let n = payloadLength[type], payload.count == n else { throw BeniLinkError.malformed("control type") }
        guard pairID.count == 16, pairID.contains(where: { $0 != 0 }), reqID != 0 else {
            throw BeniLinkError.malformed("pair or request id")
        }
        return [1, 1, type] + pairID + u32be(reqID) + payload
    }

    public static func controlDecode(_ b: [UInt8]) throws -> (type: UInt8, pairID: [UInt8], reqID: UInt32, payload: [UInt8]) {
        guard b.count >= 23, b.count <= 63, b[0] == 1, b[1] == 1 else { throw BeniLinkError.malformed("control header") }
        guard let n = payloadLength[b[2]], b.count == 23 + n else { throw BeniLinkError.malformed("control length") }
        return (b[2], Array(b[3..<19]), readU32be(b, 19), Array(b[23...]))
    }

    static func transcript(ch: UInt8, pairID: [UInt8], reqID: UInt32, appPub: [UInt8], devPub: [UInt8],
                           appNonce: [UInt8], devNonce: [UInt8], sessionID: [UInt8]) -> [UInt8] {
        var out: [UInt8] = labelHS
        out += [1, 1, ch]
        out += pairID
        out += u32be(reqID)
        out += appPub
        out += devPub
        out += appNonce
        out += devNonce
        out += sessionID
        return out
    }

    /// (key app->device, key device->app, transcript hash). The hash is also the confirm payload.
    public static func derive(ch: UInt8, privateKey: Curve25519.KeyAgreement.PrivateKey, pairID: [UInt8], reqID: UInt32,
                              appPub: [UInt8], devPub: [UInt8], appNonce: [UInt8], devNonce: [UInt8],
                              sessionID: [UInt8], peerPub: [UInt8]) throws -> (kApp: [UInt8], kDev: [UInt8], th: [UInt8]) {
        guard appPub.count == 32, devPub.count == 32, appNonce.count == 32, devNonce.count == 32, sessionID.count == 8 else {
            throw BeniLinkError.malformed("handshake lengths")
        }
        let peer = try Curve25519.KeyAgreement.PublicKey(rawRepresentation: peerPub)
        let secret = try privateKey.sharedSecretFromKeyAgreement(with: peer)
        let shared = secret.withUnsafeBytes { Array($0) }
        guard shared.contains(where: { $0 != 0 }) else { throw BeniLinkError.crypto("all-zero ECDH") }
        let salt = Array(SHA256.hash(data: appNonce + devNonce))
        let th = Array(SHA256.hash(data: transcript(ch: ch, pairID: pairID, reqID: reqID, appPub: appPub, devPub: devPub,
                                                    appNonce: appNonce, devNonce: devNonce, sessionID: sessionID)))
        func key(_ d: UInt8) -> [UInt8] {
            let k = HKDF<SHA256>.deriveKey(inputKeyMaterial: SymmetricKey(data: shared), salt: salt,
                                           info: labelKey + [1, 1, ch, d] + th, outputByteCount: 32)
            return k.withUnsafeBytes { Array($0) }
        }
        return (key(dirApp), key(dirDevice), th)
    }

    static func aadPrefix(ch: UInt8, direction: UInt8, sessionID: [UInt8], seq: UInt64) -> [UInt8] {
        labelAAD + [1, 1, ch, direction, 1] + sessionID + u64be(seq)
    }

    static func nonce(_ seq: UInt64) throws -> [UInt8] {
        guard seq <= 0xFFFF_FFFF else { throw BeniLinkError.crypto("sequence exhausted") }
        return [UInt8](repeating: 0, count: 8) + u32be(UInt32(seq))
    }
}

/// One direction pair of AES-256-GCM records: sid8 | seq u64 BE | ciphertext | tag16.
public final class BeniSecureChannel {
    public let ch: UInt8
    public let role: UInt8               // 0 app, 1 device
    public let pairID: [UInt8]
    public let reqID: UInt32
    public let sessionID: [UInt8]
    public let th: [UInt8]
    let kApp: [UInt8]
    let kDev: [UInt8]
    public private(set) var txSeq: UInt64 = 0
    private var rxSeen = Set<UInt64>()
    private var rxHi: Int64 = -1
    public private(set) var rxCount = 0

    public init(ch: UInt8, role: UInt8, pairID: [UInt8], reqID: UInt32, sessionID: [UInt8], th: [UInt8],
                kApp: [UInt8], kDev: [UInt8]) {
        self.ch = ch; self.role = role; self.pairID = pairID; self.reqID = reqID
        self.sessionID = sessionID; self.th = th; self.kApp = kApp; self.kDev = kDev
    }

    private func key(_ d: UInt8) -> SymmetricKey { SymmetricKey(data: d == BeniSecure.dirApp ? kApp : kDev) }

    public func seal(_ plain: [UInt8], aadSuffix: [UInt8]) throws -> [UInt8] {
        let d = role, seq = txSeq
        txSeq += 1
        let aad = BeniSecure.aadPrefix(ch: ch, direction: d, sessionID: sessionID, seq: seq) + aadSuffix
        let box = try AES.GCM.seal(plain, using: key(d), nonce: try AES.GCM.Nonce(data: try BeniSecure.nonce(seq)),
                                   authenticating: aad)
        return sessionID + u64be(seq) + Array(box.ciphertext) + Array(box.tag)
    }

    public func open(_ record: [UInt8], aadSuffix: [UInt8]) throws -> [UInt8] {
        let d: UInt8 = 1 - role
        guard record.count >= 32 else { throw BeniLinkError.malformed("record too short") }
        let sid = Array(record[0..<8]), seq = readU64be(record, 8)
        if sid != sessionID || rxSeen.contains(seq) || Int64(clamping: seq) <= rxHi - Int64(BeniSecure.replayWindow) {
            throw BeniLinkError.replay
        }
        let aad = BeniSecure.aadPrefix(ch: ch, direction: d, sessionID: sid, seq: seq) + aadSuffix
        let body = Array(record[16...])
        let box = try AES.GCM.SealedBox(nonce: try AES.GCM.Nonce(data: try BeniSecure.nonce(seq)),
                                        ciphertext: body.dropLast(16), tag: body.suffix(16))
        let plain: Data
        do {
            plain = try AES.GCM.open(box, using: key(d), authenticating: aad)
        } catch {
            throw BeniLinkError.crypto("authentication")
        }
        rxSeen.insert(seq)
        rxCount += 1
        if Int64(clamping: seq) > rxHi { rxHi = Int64(clamping: seq) }
        if rxSeen.count > 2 * Int(BeniSecure.replayWindow) {
            let floor = rxHi - Int64(BeniSecure.replayWindow)
            rxSeen = rxSeen.filter { Int64(clamping: $0) > floor }
        }
        return Array(plain)
    }
}
