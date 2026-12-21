import CryptoKit
import XCTest
@testable import BeniCore

/// The headset's own Beni link against sessions recorded from the Mac's pinned Python transport
/// (bridge/tools/beni_link_vectors.py). Same inputs and random bytes in, same bytes out.
final class BeniLinkTests: XCTestCase {
    static let vectors: [String: Any] = {
        let text = beniLinkVectorsJSON.replacingOccurrences(of: "\n", with: "")
        return (try? JSONSerialization.jsonObject(with: Data(text.utf8))) as? [String: Any] ?? [:]
    }()

    func hex(_ any: Any?) -> [UInt8] { hexBytes(any as? String ?? "") ?? [] }

    var crypto: [String: Any] { Self.vectors["crypto"] as? [String: Any] ?? [:] }

    func testVectorsLoaded() {
        XCTAssertFalse(crypto.isEmpty)
        XCTAssertEqual((Self.vectors["sessions"] as? [Any])?.count, 2)
    }

    func testFramingMatchesPython() throws {
        let c = crypto
        XCTAssertEqual(BeniEnvelope.control([1, 2, 3]), hex(c["env_ctl"]))
        XCTAssertEqual(BeniEnvelope.sealed([UInt8](repeating: 9, count: 40)), hex(c["env_sealed"]))
        XCTAssertEqual(BeniEnvelope.aadSuffix("app/security/session"), hex(c["aad_suffix"]))
        XCTAssertEqual(Zenoh.initSyn(zid: [UInt8](repeating: 0x11, count: 16), wai: 2, batch: 1457), hex(c["z_init"]))
        XCTAssertEqual(Zenoh.openSyn(leaseMs: 10000, isn: 0x0ABCDEF, cookie: Array("cookie!".utf8)), hex(c["z_open"]))
        XCTAssertEqual(Zenoh.put(key: "app/cmd/vt/status_req", payload: [UInt8](repeating: 5, count: 7)), hex(c["n_put"]))
        XCTAssertEqual(Zenoh.declareSubscriber(id: 1, key: "device/**"), hex(c["n_declare"]))
        XCTAssertEqual(MZU.ctl(MZU.open, gen: 1), hex(c["mz_open"]))
        XCTAssertEqual(MZU.data(gen: 1, batch: [4, 5]), hex(c["mz_data"]))
        XCTAssertEqual(UCP.segment(Array("ab".utf8), flags: UCP.flagsDDSRel, sn: 7, una: 3, ts: 0),
                       hexBytes("510f030007000e00000000006162"))
        let ctl = try BeniSecure.controlEncode(type: BeniSecure.helloApp, pairID: hex(c["pair_id"]),
                                               reqID: UInt32(c["req_id"] as? Int ?? 0), payload: hex(c["app_nonce"]))
        XCTAssertEqual(ctl, hex(c["ctl_hello"]))
        XCTAssertEqual(try BeniSecure.controlDecode(ctl).payload, hex(c["app_nonce"]))
    }

    func testKeyDerivationAndRecordsMatchPython() throws {
        let c = crypto
        let app = try Curve25519.KeyAgreement.PrivateKey(rawRepresentation: hex(c["app_priv"]))
        XCTAssertEqual(Array(app.publicKey.rawRepresentation), hex(c["app_pub"]))
        let reqID = UInt32(c["req_id"] as? Int ?? 0)
        let keys = try BeniSecure.derive(ch: BeniSecure.chZenoh, privateKey: app, pairID: hex(c["pair_id"]), reqID: reqID,
                                         appPub: hex(c["app_pub"]), devPub: hex(c["dev_pub"]), appNonce: hex(c["app_nonce"]),
                                         devNonce: hex(c["dev_nonce"]), sessionID: hex(c["sid"]), peerPub: hex(c["dev_pub"]))
        XCTAssertEqual(keys.kApp, hex(c["k_app"]))
        XCTAssertEqual(keys.kDev, hex(c["k_dev"]))
        XCTAssertEqual(keys.th, hex(c["th"]))
        func channel(_ role: UInt8) -> BeniSecureChannel {
            BeniSecureChannel(ch: 2, role: role, pairID: hex(c["pair_id"]), reqID: reqID, sessionID: hex(c["sid"]),
                              th: keys.th, kApp: keys.kApp, kDev: keys.kDev)
        }
        let sealers = [channel(0), channel(1)], openers = [channel(1), channel(0)]
        for case let s as [String: Any] in c["seals"] as? [Any] ?? [] {
            let role = s["role"] as? Int ?? 0
            let topic = BeniEnvelope.aadSuffix(s["topic"] as? String ?? "")
            XCTAssertEqual(try sealers[role].seal(hex(s["plain"]), aadSuffix: topic), hex(s["record"]))
            XCTAssertEqual(try openers[role].open(hex(s["record"]), aadSuffix: topic), hex(s["plain"]))
        }
        // a replayed record is refused; a tampered one fails authentication
        let first = (c["seals"] as? [[String: Any]])?.first ?? [:]
        XCTAssertThrowsError(try openers[0].open(hex(first["record"]),
                                                 aadSuffix: BeniEnvelope.aadSuffix(first["topic"] as? String ?? "")))
        var bad = hex(first["record"])
        bad[bad.count - 1] ^= 1
        let fresh = channel(1)
        XCTAssertThrowsError(try fresh.open(bad, aadSuffix: BeniEnvelope.aadSuffix(first["topic"] as? String ?? "")))
    }

    func replay(_ s: [String: Any]) throws -> (sent: [(Double, [UInt8])], plain: [[Any]], media: [[Any]], session: BeniLinkSession) {
        let identity = try BeniOwnerIdentity(privateKey: hex(s["app_priv"]), pairID: hex(s["pair_id"]),
                                             devicePublicKey: hex(s["device_pub"]))
        var draws = (s["app_random"] as? [String] ?? []).map { hexBytes($0) ?? [] }
        var now = 0.0
        var sent: [(Double, [UInt8])] = []
        var plain: [[Any]] = []
        var media: [[Any]] = []
        let session = BeniLinkSession(identity: identity, send: { sent.append((now, $0)) }, clock: { now },
                                      random: { n in
                                          XCTAssertFalse(draws.isEmpty, "more random draws than the Python made")
                                          let d = draws.isEmpty ? [UInt8](repeating: 0, count: n) : draws.removeFirst()
                                          XCTAssertEqual(d.count, n)
                                          return d
                                      })
        session.onPlain = { topic, p in plain.append([topic, hexString(p)]) }
        session.ucp.onMedia = { sub, body, flags in media.append([sub, Int(flags), hexString(body)]) }
        for case let e as [Any] in s["events"] as? [Any] ?? [] {
            now = (e[1] as? Double) ?? Double(e[1] as? Int ?? 0)
            switch e[0] as? String {
            case "start": session.start()
            case "rx": session.receive(hex(e[2]))
            case "tick": session.tick()
            case "request":
                let topic = e[4] as? String ?? ""
                try session.request(e[2] as? String ?? "", data: hex(e[3]), topic: topic.isEmpty ? nil : topic)
            case "heartbeat": session.sendHeartbeat(hex(e[2]))
            default: XCTFail("unknown event \(e[0])")
            }
        }
        XCTAssertTrue(draws.isEmpty, "fewer random draws than the Python made")
        return (sent, plain, media, session)
    }

    func testRecordedSessionsReplayByteForByte() throws {
        for case let s as [String: Any] in Self.vectors["sessions"] as? [Any] ?? [] {
            let name = s["name"] as? String ?? "?"
            let out = try replay(s)
            let expected = (s["sent"] as? [[Any]] ?? []).map { ((($0[0] as? Double) ?? Double($0[0] as? Int ?? 0)), hex($0[1])) }
            XCTAssertEqual(out.sent.count, expected.count, "\(name): datagram count")
            for (i, (got, want)) in zip(out.sent, expected).enumerated() {
                if got.1 != want.1 || abs(got.0 - want.0) > 1e-6 {
                    XCTFail("\(name): datagram \(i) at \(want.0) differs: got \(hexString(got.1)) want \(hexString(want.1))")
                    break
                }
            }
            XCTAssertEqual(out.session.state.rawValue, s["final_state"] as? String, name)
            let wantPlain = (s["plain"] as? [[Any]] ?? []).map { "\($0[0])|\($0[1])" }
            XCTAssertEqual(out.plain.map { "\($0[0])|\($0[1])" }, wantPlain, name)
            let wantMedia = (s["media"] as? [[Any]] ?? []).map { "\($0[0])|\($0[1])|\($0[2])" }
            XCTAssertEqual(out.media.map { "\($0[0])|\($0[1])|\($0[2])" }, wantMedia, name)
            let wantResponses = (s["responses"] as? [String: String] ?? [:]).keys.compactMap { UInt32($0) }.sorted()
            XCTAssertEqual(out.session.responses.keys.sorted(), wantResponses, name)
        }
    }

    func testStatusAndVideoFromTheCleanSession() throws {
        guard let s = (Self.vectors["sessions"] as? [[String: Any]])?.first else { return XCTFail("no session") }
        let out = try replay(s)
        var status = BeniStatus()
        for p in out.plain { status.update(topic: p[0] as? String ?? "", plain: hexBytes(p[1] as? String ?? "") ?? [], at: 1) }
        XCTAssertEqual(status.robotState, 3)
        XCTAssertTrue(status.isStanding)
        XCTAssertEqual(status.velocity, -12)
        XCTAssertEqual(status.pitchTenths, 15)
        XCTAssertEqual(status.gimbalTenths, -337)
        XCTAssertEqual(status.rollTenths, -3)
        XCTAssertEqual(status.height, 111)
        XCTAssertEqual(status.sportMode, 2)
        XCTAssertNil(status.obstacleCm)
        XCTAssertEqual(status.egoActive, 1)
        XCTAssertEqual(status.avoidanceFlags, 11)
        XCTAssertEqual(status.battery, 80)
        XCTAssertEqual(status.powerBits, 1)
        var frames = BeniVideoFrames()
        var units: [BeniVideoFrames.AccessUnit] = []
        for m in out.media where (m[0] as? Int) == UCP.subVideo {
            if let u = frames.push(hexBytes(m[2] as? String ?? "") ?? [], flags: UInt8(m[1] as? Int ?? 0), at: 0) {
                units.append(u)
            }
        }
        XCTAssertEqual(units.count, 2)
        XCTAssertEqual(units.map(\.keyframe), [true, false])
        XCTAssertEqual(units.first?.segments, 3)
    }

    func testVideoRequestBytesMatchNebi() {
        XCTAssertEqual(BeniVideoRequests.statusData, hexBytes("08011203000000"))
        XCTAssertEqual(BeniVideoRequests.setModeData(on: true), [0x08, 0x01])
        XCTAssertEqual(BeniVideoRequests.keyPictureData, [0x08, 0x01])
    }

    func testOwnerIdentityRoundTripsThroughPairJSON() throws {
        let c = crypto
        let json = """
        {"identity_priv": "\(c["app_priv"] as? String ?? "")", "pair_id": "\(c["pair_id"] as? String ?? "")", "device_pub": "\(c["dev_pub"] as? String ?? "")"}
        """
        let identity = try BeniOwnerIdentity(json: Data(json.utf8))
        XCTAssertEqual(identity.publicKey, hex(c["app_pub"]))
        let again = try BeniOwnerIdentity(json: identity.json)
        XCTAssertEqual(again.publicKey, identity.publicKey)
        XCTAssertEqual(again.pairID, identity.pairID)
        XCTAssertThrowsError(try BeniOwnerIdentity(json: Data("{}".utf8)))
    }
}
