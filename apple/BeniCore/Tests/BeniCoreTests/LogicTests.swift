import XCTest
@testable import BeniCore

final class AnnexBTests: XCTestCase {
    // NAL headers: type is bits 1-6 of the first byte.
    let vps = Data([32 << 1, 1, 0xAA])
    let sps = Data([33 << 1, 1, 0xBB, 0xCC])
    let pps = Data([34 << 1, 1, 0xDD])
    let aud = Data([35 << 1, 1, 0x50])
    let idr = Data([19 << 1, 1, 0x80, 0x11, 0x22])
    let trail = Data([1 << 1, 1, 0x80, 0x33])

    private func stream(_ nals: [Data], longCodes: Bool = true) -> Data {
        var d = Data()
        for n in nals {
            d.append(contentsOf: longCodes ? [0, 0, 0, 1] : [0, 0, 1])
            d.append(n)
        }
        return d
    }

    func testSplitsThreeAndFourByteStartCodes() {
        XCTAssertEqual(AnnexB.splitNALs(stream([vps, sps, idr])), [vps, sps, idr])
        XCTAssertEqual(AnnexB.splitNALs(stream([vps, sps, idr], longCodes: false)), [vps, sps, idr])
        XCTAssertEqual(AnnexB.splitNALs(Data([9, 9, 9])), [])
    }

    func testKeyframeAccessUnit() {
        let au = AnnexB.parseAccessUnit(stream([aud, vps, sps, pps, idr]))
        XCTAssertTrue(au.isKeyframe)
        XCTAssertEqual(au.parameterSets, AnnexB.ParameterSets(vps: vps, sps: sps, pps: pps))
        // Only the slice remains, with a 4-byte big-endian length in front.
        XCTAssertEqual(au.sampleData, Data([0, 0, 0, 5]) + idr)
    }

    func testDeltaAccessUnit() {
        let au = AnnexB.parseAccessUnit(stream([trail]))
        XCTAssertFalse(au.isKeyframe)
        XCTAssertNil(au.parameterSets)
        XCTAssertEqual(au.sampleData, Data([0, 0, 0, 4]) + trail)
    }

    func testNalTypes() {
        XCTAssertEqual(AnnexB.nalType(vps), 32)
        XCTAssertEqual(AnnexB.nalType(idr), 19)
        XCTAssertTrue(AnnexB.isIRAP(19))
        XCTAssertFalse(AnnexB.isIRAP(1))
    }
}

final class HeadMapperTests: XCTestCase {
    /// Forward vector for a head turned `yaw` right and `pitch` up, in degrees.
    private func forward(yaw: Double, pitch: Double) -> (Double, Double, Double) {
        let y = yaw * .pi / 180, p = pitch * .pi / 180
        return (sin(y) * cos(p), sin(p), -cos(y) * cos(p))
    }

    private func settled(_ m: inout HeadMapper, yaw: Double, pitch: Double) -> HeadMapper.Output {
        let f = forward(yaw: yaw, pitch: pitch)
        var out = HeadMapper.Output()
        for _ in 0..<400 { out = m.update(forwardX: f.0, y: f.1, z: f.2, dt: 0.02) }
        return out
    }

    func testAnglesFromForwardVector() {
        let f = forward(yaw: 35, pitch: -12)
        let a = HeadMapper.angles(forwardX: f.0, y: f.1, z: f.2)
        XCTAssertEqual(a.yaw, 35, accuracy: 1e-6)
        XCTAssertEqual(a.pitch, -12, accuracy: 1e-6)
    }

    func testMappingTable() {
        var cfg = HeadMapper.Config()
        cfg.panLimitDeg = 60
        cfg.tiltLimitDeg = 30
        cfg.deadbandDeg = 2
        // (head yaw, head pitch) -> expected (pan, tilt)
        let table: [(Double, Double, Double, Double)] = [
            (0, 0, 0, 0),
            (1.5, -1.5, 0, 0),                 // inside the deadband
            (32, 0, 0.5, 0),                   // (32 - 2) / 60
            (-32, 17, -0.5, 0.5),              // (17 - 2) / 30
            (62, 32, 1, 1),                    // exactly at the limits
            (120, -80, 1, -1),                 // clamped
        ]
        for (yaw, pitch, pan, tilt) in table {
            var m = HeadMapper(config: cfg)
            let out = settled(&m, yaw: yaw, pitch: pitch)
            XCTAssertEqual(out.pan, pan, accuracy: 1e-3, "yaw \(yaw)")
            XCTAssertEqual(out.tilt, tilt, accuracy: 1e-3, "pitch \(pitch)")
        }
    }

    func testRecenterMakesCurrentDirectionZero() {
        var m = HeadMapper()
        let f = forward(yaw: 170, pitch: 5)
        m.recenter(forwardX: f.0, y: f.1, z: f.2)
        XCTAssertEqual(settled(&m, yaw: 170, pitch: 5).pan, 0, accuracy: 1e-6)
        // 170 -> -160 is 30 degrees to the right through the wrap, not 330 left.
        let out = settled(&m, yaw: -160, pitch: 5)
        XCTAssertEqual(out.pan, (30.0 - 2) / 60, accuracy: 1e-3)
    }

    func testRateLimit() {
        var cfg = HeadMapper.Config()
        cfg.smoothingS = 0
        cfg.maxRatePerS = 2
        var m = HeadMapper(config: cfg)
        let zero = forward(yaw: 0, pitch: 0)
        _ = m.update(forwardX: zero.0, y: zero.1, z: zero.2, dt: 0.02)
        let far = forward(yaw: 90, pitch: 0)
        let out = m.update(forwardX: far.0, y: far.1, z: far.2, dt: 0.02)
        XCTAssertEqual(out.pan, 0.04, accuracy: 1e-9)     // 2 per second * 20 ms
    }

    func testOverflowBeyondPanLimit() {
        var m = HeadMapper()
        XCTAssertEqual(settled(&m, yaw: 40, pitch: 0).panOverflow, 0)
        XCTAssertEqual(settled(&m, yaw: 77, pitch: 0).panOverflow, 0.5, accuracy: 1e-3)   // 15 of 30 beyond
        XCTAssertEqual(settled(&m, yaw: -150, pitch: 0).panOverflow, -1)
    }

    func testDegenerateVectorIsSafe() {
        var m = HeadMapper()
        let out = m.update(forwardX: 0, y: 0, z: 0, dt: 0.02)
        XCTAssertEqual(out.pan, 0)
        XCTAssertEqual(out.tilt, 0)
        let nan = m.update(forwardX: .nan, y: .nan, z: .nan, dt: 0.02)
        XCTAssertTrue(nan.pan.isFinite && nan.tilt.isFinite)
    }
}

final class SafetyGateTests: XCTestCase {
    func testCameraRequestNeedsFreshViewAndReleasedControlsBeforeDriveIsReady() {
        let gate = SafetyGate()
        var inputs = SafetyGate.Inputs()
        inputs.sceneActive = true
        inputs.controllerConnected = true
        inputs.statusAgeS = 0.02
        inputs.videoAgeS = 0.04
        for mode in CameraModeState.allCases {
            XCTAssertEqual(gate.mayRequestCameraMode(inputs, mode: mode, controlsReleased: true),
                           mode == .eligible || mode == .retry)
        }
        XCTAssertFalse(gate.mayRequestCameraMode(inputs, mode: nil, controlsReleased: true))
        XCTAssertFalse(gate.mayRequestCameraMode(inputs, mode: .eligible, controlsReleased: false))
        inputs.statusAgeS = 0.25
        XCTAssertFalse(gate.mayRequestCameraMode(inputs, mode: .eligible, controlsReleased: true))
        inputs.statusAgeS = 0.02
        inputs.videoAgeS = nil
        XCTAssertFalse(gate.mayRequestCameraMode(inputs, mode: .retry, controlsReleased: true))
        inputs.videoAgeS = 0.04
        inputs.sceneActive = false
        XCTAssertFalse(gate.mayRequestCameraMode(inputs, mode: .eligible, controlsReleased: true))
        inputs.sceneActive = true
        inputs.controllerConnected = false
        XCTAssertFalse(gate.mayRequestCameraMode(inputs, mode: .eligible, controlsReleased: true))
    }

    private func good() -> SafetyGate.Inputs {
        var i = SafetyGate.Inputs()
        i.sceneActive = true
        i.controllerConnected = true
        i.videoAgeS = 0.05
        i.statusAgeS = 0.05
        i.linkState = .ready
        return i
    }

    func testAllGood() {
        XCTAssertTrue(SafetyGate().mayDrive(good()))
    }

    func testPreviewAndStartupInhibitEveryAxisAndRetireStunts() {
        let gate = SafetyGate()
        var input = good()
        var builder = ControlBuilder(initialActionId: 40)
        var s = ControlBuilder.Sticks()
        s.deadman = true
        s.armed = true
        s.headPan = 0.7
        s.headTilt = -0.6
        s.yaw = -1
        s.throttle = 0.5
        for link in [LinkState.preview, .connecting, .disconnected] {
            input.linkState = link
            XCTAssertEqual(gate.permission(input), .inhibited)
            builder.requestAction(.jump)
            let packet = builder.next(sticks: s, permission: gate.permission(input), requestKeyframe: true, nowUs: 1)
            XCTAssertEqual(packet, ControlPacket(seq: builder.seq, tSendUs: 1,
                flags: [.inhibitHead, .acceptsCameraModeStatus, .supportsHeadInhibit, .requestKeyframe],
                actionId: builder.actionId))
            XCTAssertEqual(packet.encode()[16], 0x74)
            XCTAssertEqual(builder.actionCode, .none)
        }
    }

    func testAimOnlyForbidsWheelsAndActionsAndStillRequiresFreshInputs() {
        let gate = SafetyGate()
        var input = good()
        input.linkState = .aimOnly
        XCTAssertFalse(gate.mayDrive(input))
        XCTAssertEqual(gate.permission(input), .aimOnly)
        var builder = ControlBuilder(initialActionId: 7)
        var s = ControlBuilder.Sticks()
        s.deadman = true
        s.armed = true
        s.throttle = 0.8
        s.yaw = -0.2
        s.headPan = -0.5
        s.headTilt = 0.65
        builder.requestAction(.flipBack)
        let packet = builder.next(sticks: s, permission: gate.permission(input), requestKeyframe: false, nowUs: 1)
        XCTAssertEqual(packet, ControlPacket(seq: 1, tSendUs: 1,
                                             flags: [.acceptsCameraModeStatus, .supportsHeadInhibit],
                                             actionId: 8, headPan: -500, headTilt: 650))
        XCTAssertEqual(packet.encode()[16], 0x50)
        XCTAssertEqual(builder.actionCode, .none)
        input.videoAgeS = 0.21
        XCTAssertEqual(gate.permission(input), .inhibited)
        input.videoAgeS = 0.01
        input.tracking = .missing
        XCTAssertEqual(gate.permission(input), .inhibited)
        input.tracking = .ready
        input.statusAgeS = nil
        XCTAssertEqual(gate.permission(input), .inhibited)
    }

    func testTrackingRecoveryRequiresFreshRecentreAfterRelease() {
        var tracking = HeadTrackingInterlock()
        var input = good()
        let gate = SafetyGate()
        func sample(_ tracked: Bool, recentre: Bool = false, released: Bool = true) -> SafetyGate.Permission {
            tracking.update(required: true, tracked: tracked, explicitRecenter: recentre, released: released)
            input.tracking = tracking.state
            return gate.permission(input)
        }
        XCTAssertEqual(sample(false), .inhibited)
        XCTAssertEqual(sample(true), .drive)
        XCTAssertEqual(sample(false, released: false), .inhibited)
        XCTAssertEqual(sample(false, recentre: true), .inhibited)
        XCTAssertFalse(gate.mayRequestCameraMode(input, mode: .eligible, controlsReleased: true))
        XCTAssertEqual(sample(true, recentre: true, released: false), .inhibited)
        XCTAssertEqual(sample(true), .inhibited)
        XCTAssertEqual(tracking.state, .needsRecenter)
        XCTAssertEqual(sample(true, recentre: true), .drive)
        tracking.update(required: false, tracked: false, explicitRecenter: false, released: true)
        XCTAssertEqual(tracking.state, .ready)
    }

    func testHeldInputCannotResumeAcrossFault() {
        var interlock = DriveInterlock()
        XCTAssertFalse(interlock.accepts(healthy: true, held: true, x: 0, y: 0.8))
        XCTAssertTrue(interlock.accepts(healthy: true, held: false, x: 0, y: 0))
        XCTAssertTrue(interlock.accepts(healthy: true, held: true, x: 0, y: 0.8))
        XCTAssertFalse(interlock.accepts(healthy: false, held: true, x: 0, y: 0.8))
        XCTAssertFalse(interlock.accepts(healthy: true, held: true, x: 0, y: 0))
        XCTAssertFalse(interlock.accepts(healthy: true, held: false, x: 0.3, y: 0))
        XCTAssertTrue(interlock.accepts(healthy: true, held: false, x: 0, y: 0))
        XCTAssertTrue(interlock.accepts(healthy: true, held: true, x: 0, y: 0.8))
    }

    func testInterruptedActionCannotFireOnLaterPackets() {
        var builder = ControlBuilder(initialActionId: 27)
        builder.requestAction(.flipLeft)
        builder.clearAction()
        var input = ControlBuilder.Sticks()
        input.deadman = true
        input.armed = true
        let resumed = builder.next(sticks: input, permission: .drive, requestKeyframe: false, nowUs: 42)
        XCTAssertEqual(resumed.actionCode, ActionCode.none.rawValue)
        XCTAssertEqual(resumed.actionId, 28)
    }

    func testEachBlock() {
        let gate = SafetyGate()
        var i = good(); i.sceneActive = false
        XCTAssertEqual(gate.blocks(i), [.appInactive])
        i = good(); i.controllerConnected = false
        XCTAssertEqual(gate.blocks(i), [.noController])
        i = good(); i.videoAgeS = 0.31
        XCTAssertEqual(gate.blocks(i), [.videoStale])
        i = good(); i.videoAgeS = nil
        XCTAssertEqual(gate.blocks(i), [.videoStale])
        i = good(); i.statusAgeS = 0.6
        XCTAssertEqual(gate.blocks(i), [.noBridge])
        i = good(); i.linkState = .disconnected
        XCTAssertEqual(gate.blocks(i), [.robotNotReady])
        XCTAssertEqual(gate.blocks(SafetyGate.Inputs()), [.appInactive, .noController, .noBridge, .videoStale])
    }

    func testBlockedControlCarriesNoMotion() {
        var b = ControlBuilder(initialActionId: 10)
        var s = ControlBuilder.Sticks()
        s.throttle = 1; s.yaw = -1; s.headPan = 0.5; s.deadman = true; s.armed = true
        let blocked = b.next(sticks: s, permission: .inhibited, requestKeyframe: false, nowUs: 1)
        XCTAssertEqual(blocked.throttle, 0)
        XCTAssertEqual(blocked.yaw, 0)
        XCTAssertEqual(blocked.flags, [.acceptsCameraModeStatus, .supportsHeadInhibit, .inhibitHead])
        XCTAssertEqual(blocked.headPan, 0)

        let ok = b.next(sticks: s, permission: .drive, requestKeyframe: true, nowUs: 2)
        XCTAssertEqual(ok.throttle, 1000)
        XCTAssertEqual(ok.yaw, -1000)
        XCTAssertEqual(ok.flags, [.deadman, .armed, .requestKeyframe, .acceptsCameraModeStatus, .supportsHeadInhibit])
        XCTAssertEqual(ok.encode()[16], 0x57)
        XCTAssertEqual(ok.seq, 2)
    }

    func testNoDeadmanMeansNoMotion() {
        var b = ControlBuilder(initialActionId: 0)
        var s = ControlBuilder.Sticks()
        s.throttle = 1
        s.armed = true
        b.requestAction(.jump)
        let p = b.next(sticks: s, permission: .drive, requestKeyframe: false, nowUs: 1)
        XCTAssertEqual(p.throttle, 0)
        XCTAssertEqual(p.actionCode, 0)
        XCTAssertFalse(p.flags.contains(.armed))
        XCTAssertFalse(p.flags.contains(.deadman))
    }

    func testEachActionRequestIsOneNewId() {
        var b = ControlBuilder(initialActionId: 0xFFFF)
        var s = ControlBuilder.Sticks()
        s.deadman = true
        s.armed = true
        let before = b.next(sticks: s, permission: .drive, requestKeyframe: false, nowUs: 1)
        XCTAssertEqual(before.actionId, 0xFFFF)
        b.requestAction(.jump)
        let a = b.next(sticks: s, permission: .drive, requestKeyframe: false, nowUs: 2)
        let again = b.next(sticks: s, permission: .drive, requestKeyframe: false, nowUs: 3)
        XCTAssertEqual(a.actionCode, ActionCode.jump.rawValue)
        XCTAssertEqual(a.actionId, 0)                     // wrapped
        XCTAssertEqual(again.actionCode, ActionCode.jump.rawValue)
        XCTAssertEqual(again.actionId, 0)                 // repeated packets, same request
        b.requestAction(.none)
        XCTAssertEqual(b.actionId, 0)
        b.requestAction(.flipLeft)
        XCTAssertEqual(b.actionId, 1)
    }

    func testStickShaping() {
        XCTAssertEqual(shapeStick(0.05), 0)
        XCTAssertEqual(shapeStick(1), 1, accuracy: 1e-9)
        XCTAssertEqual(shapeStick(-1), -1, accuracy: 1e-9)
        XCTAssertEqual(shapeStick(.nan), 0)
        XCTAssertLessThan(shapeStick(0.5), 0.5)           // expo softens the middle
        XCTAssertEqual(shapeStick(-0.5), -shapeStick(0.5), accuracy: 1e-12)
    }
}

final class ClockAndFlashTests: XCTestCase {
    func testOffsetFromBestRoundTrip() {
        var c = ClockSync()
        XCTAssertNil(c.offsetUs)
        // Bridge clock is headset clock + 1_000_000. Second sample has less delay.
        c.addSample(echoTSendUs: 1_000, bridgeTimeUs: 1_051_000, rxUs: 61_000)     // rtt 60 ms, skewed
        c.addSample(echoTSendUs: 100_000, bridgeTimeUs: 1_102_000, rxUs: 104_000)  // rtt 4 ms, symmetric
        XCTAssertEqual(c.bestRoundTripUs, 4_000)
        XCTAssertEqual(c.offsetUs, 1_000_000)
        XCTAssertEqual(c.toLocalUs(bridgeUs: 1_500_000), 500_000)
        XCTAssertEqual(c.toBridgeUs(localUs: 500_000), 1_500_000)
    }

    func testIgnoresImpossibleSamples() {
        var c = ClockSync()
        c.addSample(echoTSendUs: 0, bridgeTimeUs: 5, rxUs: 10)
        c.addSample(echoTSendUs: 20, bridgeTimeUs: 5, rxUs: 10)
        XCTAssertNil(c.offsetUs)
    }

    func testFlashLatency() {
        var d = FlashDetector(threshold: 0.25)
        var t: UInt64 = 1_000_000
        for _ in 0..<30 {                                  // dark frames at 60 fps
            XCTAssertNil(d.addFrame(meanLuma: 0.05, shownBridgeUs: t))
            t += 16_667
        }
        d.noteFlash(bridgeUs: t)
        let flashAt = t
        var result: Double?
        for i in 0..<20 {
            let luma = i >= 9 ? 0.9 : 0.05                // brightens 9 frames later
            t += 16_667
            if let r = d.addFrame(meanLuma: luma, shownBridgeUs: t) { result = r; break }
        }
        XCTAssertEqual(result ?? -1, Double(t - flashAt) / 1000, accuracy: 0.001)
        XCTAssertEqual(result ?? -1, 166.67, accuracy: 0.1)
        XCTAssertEqual(d.medianMs ?? -1, 166.67, accuracy: 0.1)
        // The same flash is not counted twice.
        d.noteFlash(bridgeUs: flashAt)
        XCTAssertNil(d.addFrame(meanLuma: 0.9, shownBridgeUs: t + 16_667))
    }

    func testFlashGivesUpAfterTwoSeconds() {
        var d = FlashDetector()
        _ = d.addFrame(meanLuma: 0.05, shownBridgeUs: 1)
        d.noteFlash(bridgeUs: 1_000)
        XCTAssertNil(d.addFrame(meanLuma: 0.05, shownBridgeUs: 2_100_000))
        XCTAssertNil(d.addFrame(meanLuma: 0.9, shownBridgeUs: 2_200_000))
        XCTAssertTrue(d.results.isEmpty)
    }
}
