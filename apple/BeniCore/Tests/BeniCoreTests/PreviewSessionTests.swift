import XCTest
@testable import BeniCore

final class PreviewSessionTests: XCTestCase {
    func testReceiptIsPerFrameAndNeverAControl() {
        let bytes = PanelReceipt.encode(sequence: 8, frame: 42, bridgeRxUs: 1_000_000,
                                        elapsedUs: 210_000, roundTripUs: 4_000, hidden: true)
        XCTAssertEqual(hex(bytes), "42460107080000002a00000040420f000000000050340300a00f000001")
        XCTAssertNil(ControlPacket.decode(bytes))
    }

    func testOnlyConsistentlyTaggedFragmentsRequestTiming() throws {
        var f = VideoFragment.fragment(frameNo: 2, data: Data([10, 20]), keyframe: true,
                                       bridgeRxUs: 345, maxPayload: 1)
        var rebuild = VideoReassembler()
        XCTAssertFalse(f[0].requestReceipt)
        f[1].requestReceipt = true
        XCTAssertNil(rebuild.push(f[0]))
        XCTAssertNil(rebuild.push(f[1]))
        XCTAssertEqual(rebuild.dropped, 1)
        f[0].requestReceipt = true
        XCTAssertEqual(f[0].encode()[12], 3)
        XCTAssertNil(rebuild.push(try XCTUnwrap(VideoFragment.decode(f[1].encode()))))
        let frame = try XCTUnwrap(rebuild.push(try XCTUnwrap(VideoFragment.decode(f[0].encode()))))
        XCTAssertTrue(frame.requestReceipt)
        XCTAssertEqual(frame.bridgeRxUs, 345)
    }

    func testStaleGPUCompletionCannotRenewVideoDuringDropout() {
        var s = PreviewSession()
        _ = s.heartbeat(at: 300_000, needsKeyframe: false)
        var status = StatusPacket()
        status.linkState = .preview
        status.echoTSendUs = 300_000
        status.bridgeTimeUs = 1_302_000
        s.note(status, at: 304_000)
        XCTAssertEqual(s.bestRoundTripUs, 4_000)
        XCTAssertFalse(s.uploaded(origin: 105_000, at: 305_001))
        XCTAssertFalse(s.live(at: 305_001))
        XCTAssertTrue(s.uploaded(origin: 305_000, at: 307_000))
        XCTAssertTrue(s.live(at: 307_000))
        XCTAssertEqual(s.uploads, 1)
    }

    func testProgressIsASeparatePacketWithoutMotionOrPose() {
        let data = PreviewProgress.encode(sequence: 50, replies: 10, assembled: 20, decoded: 18,
                                          uploaded: 16, presented: 15, medianMs: 41.1)
        XCTAssertEqual(data.map { String(format: "%02x", $0) }.joined(),
                       "42460106320000000a0000001400000012000000100000000f00000029000000")
        XCTAssertNil(ControlPacket.decode(data))
    }

    func testViewerNeverNegotiatesMotionOrSendsInput() throws {
        var session = PreviewSession()
        for i in 1...8 {
            let key = i.isMultiple(of: 2)
            let bytes = session.heartbeat(at: UInt64(i), needsKeyframe: key)
            let packet = try XCTUnwrap(ControlPacket.decode(bytes))
            XCTAssertEqual(packet, ControlPacket(seq: UInt32(i), tSendUs: UInt64(i),
                flags: key ? [.inhibitHead, .requestKeyframe] : [.inhibitHead]))
            XCTAssertFalse(packet.flags.contains(.supportsHeadInhibit))
            XCTAssertEqual(Array(bytes.suffix(11)), Array(repeating: 0, count: 11))
        }
    }

    func testOnlyRecentPreviewWithFreshUploadsCanPan() throws {
        var s = PreviewSession()
        var status = StatusPacket()
        status.linkState = .preview
        status.echoTSendUs = 10_000
        status.bridgeTimeUs = 1_011_000
        s.note(status, at: 12_000)
        XCTAssertFalse(s.connected(at: 12_000))
        _ = s.heartbeat(at: 10_000, needsKeyframe: true)
        s.note(status, at: 12_000)
        XCTAssertFalse(s.live(at: 12_000))
        XCTAssertNil(s.origin(bridgeUs: 1_099_000, received: 32_000))
        let origin = try XCTUnwrap(s.origin(bridgeUs: 1_012_000, received: 32_000))
        s.uploaded(origin: origin, at: 42_000)
        XCTAssertTrue(s.live(at: 42_000))
        s.uploaded(origin: origin, at: 70_000)
        XCTAssertEqual(s.uploads, 1)
        s.uploaded(origin: 40_000, at: 80_000)
        XCTAssertEqual(s.medianUploadMs, 35)
        XCTAssertFalse(s.live(at: 230_001))
        _ = s.heartbeat(at: 235_000, needsKeyframe: false)
        status.echoTSendUs = 235_000
        s.note(status, at: 238_000)
        XCTAssertTrue(s.live(at: 239_000))
        XCTAssertFalse(s.live(at: 240_001))
    }

    func testReadyOrStaleStatusCannotAuthorisePreview() {
        var s = PreviewSession()
        var status = StatusPacket()
        _ = s.heartbeat(at: 10, needsKeyframe: true)
        for (i, link) in [LinkState.ready, .aimOnly, .connecting, .disconnected, .preview].enumerated() {
            status.linkState = link
            status.echoTSendUs = UInt64(i + 10)
            status.speedCapPct = link == .preview ? 10 : 0
            s.note(status, at: 30)
            XCTAssertFalse(s.acceptsVideo(at: 30))
        }
        status.speedCapPct = 0
        s.note(status, at: 31)
        XCTAssertFalse(s.acceptsVideo(at: 31))
        status.echoTSendUs = 15
        s.note(status, at: 300_000)
        XCTAssertFalse(s.connected(at: 300_000))
    }
}
