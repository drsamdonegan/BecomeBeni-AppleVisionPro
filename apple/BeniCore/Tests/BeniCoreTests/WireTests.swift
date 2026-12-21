import XCTest
@testable import BeniCore

func hex(_ d: Data) -> String { d.map { String(format: "%02x", $0) }.joined() }

func dataFromHex(_ s: String) -> Data {
    var d = Data()
    var i = s.startIndex
    while i < s.endIndex {
        let j = s.index(i, offsetBy: 2)
        d.append(UInt8(s[i..<j], radix: 16)!)
        i = j
    }
    return d
}

final class WireTests: XCTestCase {
    // The same byte strings are asserted in bridge/tests/test_wire.py.
    let controlHex = "424601010100000002000000000000000301040064009cfff4010cfe"
    let statusHex = "42460102090000000a000000000000000b00000000000000"
        + "02010c00011e8007a0050d00000000000000"

    func testControlMatchesPythonBytes() {
        let c = ControlPacket(seq: 1, tSendUs: 2, flags: [.deadman, .armed], actionCode: 1, actionId: 4,
                              throttle: 100, yaw: -100, headPan: 500, headTilt: -500)
        XCTAssertEqual(hex(c.encode()), controlHex)
        XCTAssertEqual(c.encode().count, Wire.controlSize)
        XCTAssertEqual(ControlPacket.decode(dataFromHex(controlHex)), c)
    }

    func testStatusMatchesPythonBytes() {
        let s = StatusPacket.decode(dataFromHex(statusHex))
        XCTAssertNotNil(s)
        XCTAssertEqual(s?.lastSeq, 9)
        XCTAssertEqual(s?.echoTSendUs, 10)
        XCTAssertEqual(s?.bridgeTimeUs, 11)
        XCTAssertEqual(s?.linkState, .ready)
        XCTAssertEqual(s?.safetyState, .driving)
        XCTAssertEqual(s?.lastActionId, 12)
        XCTAssertEqual(s?.lastActionResult, .requested)
        XCTAssertEqual(s?.speedCapPct, 30)
        XCTAssertEqual(s?.videoWidth, 1920)
        XCTAssertEqual(s?.videoHeight, 1440)
        XCTAssertEqual(s?.flashUs, 13)
        XCTAssertNil(s?.cameraMode)
        XCTAssertEqual(hex(s!.encode()), statusHex)
    }

    func testNegotiatedCameraModeStatusPreservesLegacyPrefix() throws {
        let legacy = dataFromHex(statusHex)
        for mode in CameraModeState.allCases {
            var status = try XCTUnwrap(StatusPacket.decode(legacy))
            status.cameraMode = mode
            let extended = legacy + Data([mode.rawValue])
            XCTAssertEqual(status.encode(), extended)
            XCTAssertEqual(StatusPacket.decode(extended), status)
        }
        XCTAssertEqual(StatusPacket.decode(legacy + Data([255]))?.cameraMode, .unavailable)
        XCTAssertNil(StatusPacket.decode(legacy + Data([0, 0])))
    }

    func testAimOnlyStatusAndUnknownFutureLinksFailClosed() throws {
        var packet = dataFromHex(statusHex)
        packet[24] = 4
        let aim = try XCTUnwrap(StatusPacket.decode(packet))
        XCTAssertEqual(aim.linkState, .aimOnly)
        XCTAssertEqual(aim.encode(), packet)
        packet[24] = 5
        XCTAssertEqual(StatusPacket.decode(packet)?.linkState, .disconnected)
    }

    func testCameraRequestIsOneNeutralControlPacket() {
        var builder = ControlBuilder(initialActionId: 0)
        builder.requestAction(.jump)
        var sticks = ControlBuilder.Sticks()
        sticks.deadman = true
        sticks.armed = true
        sticks.throttle = 0.5
        sticks.yaw = 1
        sticks.headPan = -0.7
        sticks.headTilt = 0.2
        let request = builder.next(sticks: sticks, permission: .drive, requestKeyframe: true,
                                   requestCameraMode: true, nowUs: 2)
        XCTAssertEqual(request, ControlPacket(seq: 1, tSendUs: 2, flags: [.acceptsCameraModeStatus,
                              .supportsHeadInhibit, .requestCameraMode, .requestKeyframe], actionId: 1))
        XCTAssertEqual(request.encode()[16], 0x5C)
        XCTAssertEqual(ControlPacket.decode(request.encode()), request)
        let next = builder.next(sticks: .init(), permission: .inhibited, requestKeyframe: false, nowUs: 3)
        XCTAssertEqual(next.encode()[16], 0x70)
        XCTAssertEqual(next.actionCode, 0)
    }

    func testDecodeWorksOnDataSlices() {
        // Network code often hands over slices whose startIndex is not zero.
        let padded = Data([0xAA, 0xBB]) + dataFromHex(controlHex)
        let slice = padded.dropFirst(2)
        XCTAssertEqual(ControlPacket.decode(slice)?.headTilt, -500)
    }

    func testAxesAreClamped() {
        XCTAssertEqual(ControlPacket.axis(2.5), 1000)
        XCTAssertEqual(ControlPacket.axis(-9), -1000)
        XCTAssertEqual(ControlPacket.axis(.nan), 0)
        XCTAssertEqual(ControlPacket.axis(0.2504), 250)
        var raw = dataFromHex(controlHex)
        raw[20] = 0x00; raw[21] = 0x7D     // throttle 32000
        XCTAssertEqual(ControlPacket.decode(raw)?.throttle, 1000)
    }

    func testRejectsGarbage() {
        XCTAssertNil(ControlPacket.decode(Data()))
        XCTAssertNil(ControlPacket.decode(Data(count: 28)))
        XCTAssertNil(StatusPacket.decode(dataFromHex(controlHex)))
        XCTAssertNil(VideoFragment.decode(dataFromHex(controlHex)))
        var wrongVersion = dataFromHex(controlHex)
        wrongVersion[2] = 9
        XCTAssertNil(ControlPacket.decode(wrongVersion))
    }

    func testCounterOrderingWraps() {
        XCTAssertTrue(counterIsOlder(4, than: 5))
        XCTAssertFalse(counterIsOlder(5, than: 5))
        XCTAssertFalse(counterIsOlder(6, than: 5))
        XCTAssertTrue(counterIsOlder(0xFFFF_FFFE, than: 2))
    }

    func testVideoFragmentRoundTrip() {
        let f = VideoFragment(frameNo: 77, fragIndex: 2, fragCount: 5, keyframe: true,
                              bridgeRxUs: 123_456_789, payload: Data([1, 2, 3]))
        XCTAssertEqual(VideoFragment.decode(f.encode()), f)
        XCTAssertEqual(f.encode().count, Wire.videoHeaderSize + 3)
    }
}

final class ReassemblerTests: XCTestCase {
    private func frags(_ n: UInt32, _ byte: UInt8, _ size: Int, key: Bool) -> [VideoFragment] {
        VideoFragment.fragment(frameNo: n, data: Data(repeating: byte, count: size), keyframe: key, bridgeRxUs: 0)
    }

    func testCompleteFrameInAnyOrder() {
        var r = VideoReassembler()
        let all = frags(1, 7, 5000, key: true)
        XCTAssertEqual(all.count, 5)
        var out: VideoReassembler.Frame?
        for f in all.reversed() { out = r.push(f) }
        XCTAssertEqual(out?.data, Data(repeating: 7, count: 5000))
        XCTAssertEqual(out?.keyframe, true)
    }

    func testWaitsForKeyframeAfterLoss() {
        var r = VideoReassembler()
        var got: [UInt8] = []
        let sequence = frags(1, 0x4B, 3000, key: true)
            + frags(2, 0x61, 3000, key: false).dropLast()      // frame 2 loses a fragment
            + frags(3, 0x62, 3000, key: false)                 // undecodable without 2
            + frags(4, 0x4C, 3000, key: true)
            + frags(5, 0x63, 100, key: false)
        for f in sequence {
            if let out = r.push(f) { got.append(out.data[0]) }
        }
        XCTAssertEqual(got, [0x4B, 0x4C, 0x63])
        XCTAssertEqual(r.dropped, 2)
        XCTAssertFalse(r.waitingForKeyframe)
    }

    func testStartsOnlyOnKeyframe() {
        var r = VideoReassembler()
        XCTAssertNil(r.push(frags(10, 1, 10, key: false)[0]))
        XCTAssertTrue(r.waitingForKeyframe)
        XCTAssertNotNil(r.push(frags(11, 2, 10, key: true)[0]))
    }

    func testDuplicateAndLateFragmentsIgnored() {
        var r = VideoReassembler()
        let k = frags(1, 1, 10, key: true)[0]
        XCTAssertNotNil(r.push(k))
        XCTAssertNil(r.push(k))
        XCTAssertNotNil(r.push(frags(2, 2, 10, key: false)[0]))
        XCTAssertNil(r.push(k))
        XCTAssertFalse(r.waitingForKeyframe)
    }

    func testResyncForcesKeyframe() {
        var r = VideoReassembler()
        _ = r.push(frags(1, 1, 10, key: true)[0])
        r.resync()
        XCTAssertNil(r.push(frags(2, 2, 10, key: false)[0]))
        XCTAssertNotNil(r.push(frags(3, 3, 10, key: true)[0]))
    }
}
