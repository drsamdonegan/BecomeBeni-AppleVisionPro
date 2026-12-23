import XCTest
@testable import BeniCore

/// Horn, SD recording, top-speed setting and voice against a stand-in for Beni's session, with the
/// Mac's bytes (vectors "requests") and the cases of bridge/tests/test_fpv_recording.py and _voice.
final class BeniExtrasTests: XCTestCase {
    final class Link: BeniRequests {
        var isReady = true, broken = false
        var requests: [(seq: UInt32, path: String, data: [UInt8], topic: String?)] = []
        var puts: [(topic: String, plain: [UInt8])] = []
        var replies: [UInt32: (topic: String, plain: [UInt8])] = [:]
        var nextPacket: UInt16 = 0
        var acknowledges = true
        struct Down: Error {}

        func request(_ path: String, data: [UInt8], topic: String?) throws -> UInt32 {
            if broken { throw Down() }
            requests.append((UInt32(requests.count + 1), path, data, topic))
            nextPacket += 1
            return UInt32(requests.count)
        }
        func putPlain(topic: String, plain: [UInt8]) throws {
            if broken { throw Down() }
            puts.append((topic, plain))
            nextPacket += 1
        }
        func take(_ seq: UInt32) -> (topic: String, plain: [UInt8])? { replies.removeValue(forKey: seq) }
        func isWaiting(_ sn: UInt16) -> Bool { !acknowledges }

        func reply(_ topic: String, _ data: [UInt8], to seq: UInt32? = nil, header: UInt32? = nil) {
            let n = seq ?? UInt32(requests.count)
            replies[n] = (topic, Protobuf.wrapRequest(seq: header ?? n, data: data))
        }
    }

    private var mac: [String: Any] { BeniPilotTests.vectors["requests"] as? [String: Any] ?? [:] }
    private func hex(_ key: String) -> [UInt8] { hexBytes(mac[key] as? String ?? "") ?? [] }
    private func hexes(_ key: String) -> [[UInt8]] { (mac[key] as? [String] ?? []).compactMap { hexBytes($0) } }

    // ---- horn ----------------------------------------------------------------------------

    func testTheHornIsTheMacsOneRequest() {
        let link = Link()
        var horn = BeniHorn()
        XCTAssertTrue(horn.play(link))
        XCTAssertEqual(link.requests.count, 1)
        XCTAssertEqual(link.requests[0].data, hex("horn"))
        XCTAssertEqual(link.requests[0].topic, "app/cmd/speaker/play_cmd")
        XCTAssertNil(horn.answer(link))
        link.reply(BeniHorn.reply, [0x08, 0x00])
        XCTAssertEqual(horn.answer(link), "horn reply 0")
        link.broken = true
        XCTAssertFalse(horn.play(link))
        link.isReady = false
        XCTAssertFalse(horn.play(link))
    }

    // ---- recording -----------------------------------------------------------------------

    final class Camera {
        let link = Link()
        let rec = BeniRecorder(clockMs: { 1_766_379_600_123 })

        func camera(_ now: Double, state: UInt64? = 0, version: UInt64? = 2, seconds: UInt64 = 0) {
            var d = Protobuf.u32(1, state == 1 ? 1 : 0) + Protobuf.u32(19, seconds)
            if let state { d += Protobuf.u32(26, state) }
            if let version { d += Protobuf.u32(27, version) }
            rec.observe(topic: BeniRecorder.cameraTopic, plain: Protobuf.wrapRequest(seq: 1, data: d), at: now)
        }

        func card(_ now: Double, _ change: [Int: UInt64?] = [:]) {
            var fields: [Int: UInt64?] = [5: 1, 6: 1]
            for (k, v) in change { fields[k] = v }
            let d = fields.sorted { $0.key < $1.key }.flatMap { k, v in v.map { Protobuf.u32(k, $0) } ?? [] }
            rec.observe(topic: BeniRecorder.storageTopic, plain: Protobuf.wrapRequest(seq: 1, data: d), at: now)
        }

        func respond(_ change: [Int: UInt64?] = [:], header: UInt32? = nil) {
            let asked = (try? Protobuf.decode(link.requests.last!.data)) ?? [:]
            var fields: [Int: UInt64?] = [1: asked[1]?.first?.uint, 2: asked[2]?.first?.uint, 3: 0, 4: 2]
            for (k, v) in change { fields[k] = v }
            let d = fields.sorted { $0.key < $1.key }.flatMap { k, v in v.map { Protobuf.u32(k, $0) } ?? [] }
            link.reply(BeniRecorder.replyTopic, d, header: header)
        }

        func state(_ now: Double) -> BeniRecorder.State { rec.update(now, link).0 }

        func begin(_ version: UInt64 = 2) {
            camera(0, version: version)
            card(0)
            XCTAssertEqual(state(0.1), .ready)
            XCTAssertTrue(rec.request(start: true, 0.1, link))
            XCTAssertEqual(state(0.1), .starting)
        }
    }

    func testStartAndStopConfirmOnlyFromTheCamera() {
        for version in [UInt64(1), 2] {
            let c = Camera()
            c.begin(version)
            XCTAssertEqual(c.link.requests[0].data, hexes("record")[0])
            XCTAssertFalse(c.rec.request(start: true, 0.15, c.link))
            XCTAssertFalse(c.rec.request(start: false, 0.15, c.link))
            c.respond()
            XCTAssertEqual(c.state(0.2), .starting)
            c.camera(0.3, state: 2, version: version, seconds: 7)
            XCTAssertEqual(c.state(0.3), .starting)
            c.camera(0.4, state: 1, version: version, seconds: 2)
            XCTAssertEqual(c.state(0.4), .recording)
            XCTAssertEqual(c.rec.update(0.4, c.link).1, 2)
            XCTAssertTrue(c.rec.request(start: false, 0.5, c.link))
            XCTAssertNotEqual(c.link.requests[1].data.suffix(6), c.link.requests[0].data.suffix(6), "a new request number")
            c.respond([4: 0])
            XCTAssertEqual(c.state(0.6), .stopping)
            c.camera(0.7, version: version)
            XCTAssertEqual(c.state(0.7), .ready)
            XCTAssertEqual(c.link.requests.count, 2)
            XCTAssertEqual(c.link.puts.map(\.plain), version == 1 ? hexes("trigger") : [])
        }
    }

    func testNoStartWithoutAnAvailableSelectedCard() {
        let cases: [([Int: UInt64?], BeniRecorder.State)] = [
            ([6: nil], .unknown), ([5: nil], .unknown), ([6: 0], .missing), ([6: 2], .unmounted),
            ([5: 0], .internalStorage), ([6: 3], .storage), ([6: 2, 12: 1], .usb), ([10: 1], .full),
            ([4: 1000, 3: 24, 13: 1], .full)]
        for (change, want) in cases {
            let c = Camera()
            c.camera(0)
            c.card(0, change)
            XCTAssertEqual(c.state(0.1), want)
            XCTAssertFalse(c.rec.request(start: true, 0.1, c.link))
            XCTAssertTrue(c.link.requests.isEmpty)
        }
        for version in [nil, UInt64(0), 3] {
            let c = Camera()
            c.camera(0, version: version)
            c.card(0)
            XCTAssertEqual(c.state(0.1), .unsupported)
        }
    }

    func testRecordingElsewhereStaleAndUnreadableStatus() {
        let c = Camera()
        c.camera(0, state: 1)
        c.card(0, [5: 0])
        XCTAssertEqual(c.state(0.1), .other)
        XCTAssertFalse(c.rec.request(start: false, 0.1, c.link))
        c.card(0.2, [6: 3])
        XCTAssertEqual(c.state(0.2), .recording)
        XCTAssertTrue(c.rec.request(start: false, 0.2, c.link), "a clip can be ended though the card reports an error")
        let d = Camera()
        d.camera(0, state: 2)
        d.card(0)
        XCTAssertEqual(d.state(0.1), .busy)
        d.camera(6)
        XCTAssertFalse(d.rec.request(start: true, 6, d.link), "the card's status is old")
        d.card(6)
        XCTAssertEqual(d.state(6), .ready)
        d.rec.observe(topic: BeniRecorder.cameraTopic, plain: [0xFF], at: 6)
        XCTAssertFalse(d.rec.request(start: true, 6.1, d.link))
        d.camera(6.2, state: 1)
        XCTAssertEqual(d.state(6.2), .recording)
        XCTAssertEqual(d.state(12), .unknown)
    }

    func testAdmissionNeedsTheExactReplyAndFreshStatus() {
        for (change, header) in [([:], 999), ([1: 2], nil), ([2: 1], nil), ([3: nil], nil)] as [([Int: UInt64?], UInt32?)] {
            let c = Camera()
            c.begin(1)
            c.respond(change, header: header)
            XCTAssertEqual(c.state(0.2), .starting)
            c.card(0.3, [5: 0])
            c.respond()
            XCTAssertEqual(c.state(0.4), .internalStorage)
            XCTAssertTrue(c.link.puts.isEmpty)
        }
    }

    func testNoDelayedTriggerAndNoAutomaticStop() {
        for reason in ["pause", "timeout", "closed"] {
            let c = Camera()
            c.begin(1)
            let now = reason == "timeout" ? 81.0 : 0.3
            c.camera(now, version: 1)
            c.card(now)
            c.respond()
            if reason == "pause" { c.rec.interrupt(c.link) }
            if reason == "closed" { c.link.isReady = false }
            _ = c.state(now)
            _ = c.state(now + 1)
            XCTAssertEqual(c.link.requests.count, 1)
            XCTAssertTrue(c.link.puts.isEmpty, reason)
        }
        let c = Camera()
        c.begin(1)
        c.camera(1, version: 2)
        c.respond()
        XCTAssertEqual(c.state(1.1), .unknown, "the camera's version changed before the trigger")
        XCTAssertTrue(c.link.puts.isEmpty)
    }

    func testADeclineShowsBrieflyAndNothingRetries() {
        for (change, want) in [([3: 12], .usb), ([3: 10], .full), ([3: 5], .failed), ([4: 1], .failed)] as [([Int: UInt64?], BeniRecorder.State)] {
            let c = Camera()
            c.begin()
            c.respond(change)
            XCTAssertEqual(c.state(0.2), want)
            c.camera(3)
            XCTAssertEqual(c.state(3), .ready)
            XCTAssertEqual(c.link.requests.count, 1)
        }
        let c = Camera()
        c.camera(0)
        c.card(0)
        c.link.broken = true
        XCTAssertFalse(c.rec.request(start: true, 0.1, c.link))
        XCTAssertEqual(c.state(0.1), .failed)
        c.camera(3)
        XCTAssertEqual(c.state(3), .ready)
    }

    func testTheMacsStatusBytesRead() {
        let link = Link(), rec = BeniRecorder()
        rec.observe(topic: BeniRecorder.cameraTopic, plain: hex("camera"), at: 0)
        rec.observe(topic: BeniRecorder.storageTopic, plain: hex("storage"), at: 0)
        XCTAssertEqual(rec.update(0.1, link).0, .recording)
        XCTAssertEqual(rec.update(0.1, link).1, 79)
    }

    // ---- top-speed setting ----------------------------------------------------------------

    private func value(_ v: Float, code: UInt64 = 0) -> [UInt8] { Protobuf.u32(3, code) + Protobuf.f32(5, v) }

    func testTheTopSpeedIsReadAndRaisedOnlyWhenAskedAtRest() {
        let link = Link()
        var top = BeniTopSpeed()
        top.step(0, atRest: true, link)
        XCTAssertEqual(link.requests.map(\.data), [1, 2, 3].map { [0x08, 0x01, 0x10, $0, 0x1A, 0x02, 0x00, 0x00] })
        link.replies[1] = ("device/cmd/parameter/query_rsp", hex("query_reply"))
        link.reply("device/cmd/parameter/query_rsp", value(90), to: 2)
        link.reply("device/cmd/parameter/query_rsp", value(2), to: 3)
        top.step(0.1, atRest: true, link)
        XCTAssertTrue(top.isDone)
        XCTAssertEqual(top.cap, 1.5)
        XCTAssertEqual(link.requests.count, 3, "nothing is set unasked")
        top.raise()
        top.step(0.2, atRest: false, link)
        XCTAssertEqual(link.requests.count, 3, "never while Beni moves")
        top.step(6, atRest: true, link)
        XCTAssertEqual(link.requests.last?.data, [0x08, 0x01, 0x10, 0x01, 0x1D, 0, 0, 0, 0x41, 0x22, 0x02, 0, 0])
        link.reply("device/cmd/parameter/update_rsp", [0x08, 0x00])
        top.step(6.1, atRest: true, link)
        link.reply("device/cmd/parameter/query_rsp", value(8))
        top.step(6.2, atRest: true, link)
        XCTAssertTrue(top.isDone)
        XCTAssertEqual(top.cap, 8)
        top.raise()
        top.step(9, atRest: true, link)
        XCTAssertEqual(link.requests.count, 5, "already at Beni's maximum")
    }

    func testAnUnreadableTopSpeedCannotBeRaised() {
        for answer in [nil, value(1, code: 5)] as [[UInt8]?] {
            let link = Link()
            var top = BeniTopSpeed()
            top.step(0, atRest: true, link)
            if let answer { for n in 1...3 { link.reply("q", answer, to: UInt32(n)) } }
            for i in 1..<60 { top.step(Double(i) * 0.1, atRest: true, link); top.raise() }
            XCTAssertTrue(top.isDone)
            XCTAssertEqual(link.requests.count, 3)
        }
    }

    // ---- voice ----------------------------------------------------------------------------

    private let packet: [UInt8] = [0x78, 1, 2, 3]            // 20 ms, mono, one frame

    private func listening(_ link: Link, _ want: BeniVoice.Want = .init(listen: true)) -> BeniVoice {
        var v = BeniVoice()
        v.want = want
        v.update(0, link)
        XCTAssertEqual(v.state, .starting)
        link.reply(BeniVoice.reply, [0x08, 0x00])
        v.update(0.01, link)
        XCTAssertEqual(v.state, .on)
        v.update(0.02, link)
        return v
    }

    func testListeningUsesTheMacsRequestsAndPutsPacketsTogether() {
        let link = Link()
        var v = listening(link)
        XCTAssertEqual(link.requests[0].data, hex("voice_on"))
        XCTAssertNil(v.media([0x78, 1], flags: UCP.fMore, 1))
        XCTAssertEqual(v.media([2, 3], flags: 0, 1), packet)
        XCTAssertTrue(v.hearing(1.5))
        XCTAssertNil(v.media([0x7C, 1], flags: 0, 1), "stereo is not Beni's voice")
        XCTAssertNil(v.media([UInt8](repeating: 0x78, count: 961), flags: 0, 1))
        XCTAssertEqual(v.media(packet, flags: 0, 1), packet, "and the next one is whole again")
        v.want.listen = false
        v.update(2, link)
        XCTAssertEqual(link.requests[1].data, hex("voice_off"))
        XCTAssertNil(v.media(packet, flags: 0, 2))
        link.reply(BeniVoice.reply, [0x08, 0x00])
        v.update(2.1, link)
        XCTAssertEqual(v.state, .off)
    }

    func testTalkIsTheMacsMessagePacedAndNumberedFromEachPress() {
        for row in mac["talk"] as? [[Any]] ?? [] {
            XCTAssertEqual(BeniVoice.playback([1, 2, 3], UInt32(row[0] as? Int ?? -1)), hexBytes(row[2] as? String ?? ""))
        }
        let link = Link()
        var v = listening(link)
        v.say(packet, talk: 1, 1)
        v.update(1, link)
        XCTAssertTrue(link.puts.isEmpty, "the microphone is off")
        v.want = .init(listen: true, mic: .held, talk: 1)
        v.update(1, link)
        var now = 1.0
        for i in 0..<200 {                                      // 1 s, 5 ms ticks, a packet each 20 ms
            now = 1 + Double(i) * 0.005
            if i % 4 == 0 { v.say(packet, talk: 1, now) }
            v.update(now, link)
        }
        XCTAssertEqual(Double(link.puts.count), 50, accuracy: 2)
        XCTAssertEqual(link.puts[3].plain, BeniVoice.playback(packet, 3))
        v.say(packet, talk: 1, now)
        v.want.mic = .off
        v.update(now + 0.01, link)
        let before = link.puts.count
        v.update(now + 0.1, link)
        XCTAssertEqual(link.puts.count, before, "nothing after the release")
        v.want = .init(listen: true, mic: .held, talk: 2)
        v.update(now + 1, link)
        v.say(packet, talk: 1, now + 1)
        v.say(packet, talk: 2, now + 1)
        v.update(now + 1.01, link)
        XCTAssertEqual(link.puts.last?.plain, BeniVoice.playback(packet, 0))
        XCTAssertEqual(link.puts.count, before + 1, "a packet of the last press is not played")
    }

    func testAHeldTalkEndsAfterTwentySecondsAndSlowBeniPausesTalk() {
        let link = Link()
        var v = listening(link, .init(listen: true, mic: .held, talk: 1))
        XCTAssertEqual(v.mic, .held)
        v.update(20.5, link)
        XCTAssertEqual(v.mic, .off)
        v.update(21, link)
        XCTAssertEqual(v.mic, .off, "not again under the same press")
        v.want = .init(listen: true, mic: .open, talk: 2)
        v.update(22, link)
        link.acknowledges = false
        for i in 0..<100 { v.say(packet, talk: 2, 22 + Double(i) * 0.02); v.update(22 + Double(i) * 0.02, link) }
        XCTAssertGreaterThanOrEqual(v.pauses, 1)
        XCTAssertLessThan(link.puts.count, 30)
        XCTAssertEqual(v.state, .on)
    }

    func testVoiceFaultsTryAgainAndNeverThrow() {
        let link = Link()
        var v = BeniVoice()
        v.want = .init(listen: true)
        v.update(0, link)
        link.reply(BeniVoice.reply, [0x08, 0x07])
        v.update(0.1, link)
        XCTAssertEqual(v.state, .error)
        XCTAssertFalse(v.detail.isEmpty)
        v.update(1, link)
        XCTAssertEqual(link.requests.count, 1)
        v.update(2.2, link)
        XCTAssertEqual(v.state, .starting)
        v.update(8, link)
        XCTAssertEqual(v.state, .error, "no answer in 5 s")
        link.broken = true
        v.update(11, link)
        XCTAssertEqual(v.state, .error)
        v.want.listen = false
        v.update(11.1, link)
        XCTAssertEqual(v.state, .off)
        link.broken = false
        var on = listening(Link())
        let other = Link()
        on.detach(other)
        XCTAssertEqual(other.requests.first?.data, hex("voice_off"))
        XCTAssertEqual(on.state, .off)
    }
}
