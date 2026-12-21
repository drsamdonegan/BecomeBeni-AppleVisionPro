import Foundation

/// Headset-side decision on whether stick input may leave the device.
/// The bridge has its own independent watchdog; this is the first line.
public struct SafetyGate: Sendable {
    public enum Block: String, Sendable, CaseIterable {
        case appInactive = "App is not active"
        case noController = "No game controller"
        case trackingLost = "Head tracking unavailable"
        case recenterRequired = "Release controls and recentre to resume"
        case videoStale = "Video is stale"
        case noBridge = "Bridge not responding"
        case robotNotReady = "Robot drive unavailable"
        case aimOnly = "Camera aim only"
        case releaseToRearm = "Release controls and return to centre"
    }

    public struct Inputs: Sendable {
        public var sceneActive = false
        public var controllerConnected = false
        /// Age of the most recent bridge frame acknowledged on an active panel update.
        public var videoAgeS: Double?
        /// Age of the control packet echoed by the newest accepted bridge status.
        public var statusAgeS: Double?
        public var linkState: LinkState = .disconnected
        public var tracking: HeadTrackingInterlock.State = .ready
        public init() {}
    }

    public var maxVideoAgeS: Double
    public var maxStatusAgeS: Double

    public init(maxVideoAgeS: Double = 0.20, maxStatusAgeS: Double = 0.22) {
        self.maxVideoAgeS = maxVideoAgeS
        self.maxStatusAgeS = maxStatusAgeS
    }

    /// Reasons driving is blocked, most important first. Empty means go.
    public func blocks(_ i: Inputs) -> [Block] {
        var out: [Block] = []
        if !i.sceneActive { out.append(.appInactive) }
        if i.tracking == .missing { out.append(.trackingLost) }
        if i.tracking == .needsRecenter { out.append(.recenterRequired) }
        if !i.controllerConnected { out.append(.noController) }
        if let s = i.statusAgeS, s <= maxStatusAgeS {
            switch i.linkState {
            case .ready: break
            case .aimOnly: out.append(.aimOnly)
            default: out.append(.robotNotReady)
            }
        } else {
            out.append(.noBridge)
        }
        if let v = i.videoAgeS, v <= maxVideoAgeS {} else { out.append(.videoStale) }
        return out
    }

    public func mayDrive(_ i: Inputs) -> Bool { blocks(i).isEmpty }

    public enum Permission: Sendable { case inhibited, aimOnly, drive }

    /// The aim-only link never grants wheel or action authority. All other
    /// interlocks (fresh video, tracking, input, etc.) still apply to aim.
    public func permission(_ i: Inputs) -> Permission {
        let reasons = blocks(i)
        if reasons.isEmpty { return .drive }
        return reasons == [.aimOnly] ? .aimOnly : .inhibited
    }

    /// Drive readiness can follow the switch. The operator must already have a live view
    /// and a fresh round-trip status before asking the bridge to change robot mode.
    public func mayRequestCameraMode(_ i: Inputs, mode: CameraModeState?, controlsReleased: Bool) -> Bool {
        controlsReleased && mode?.canRequest == true && blocks(i).allSatisfy { $0 == .robotNotReady }
    }
}

/// A recovered tracking provider can have a different origin. Do not replay the
/// previous camera target or acknowledge recovery with an automatic recentre.
public struct HeadTrackingInterlock: Sendable {
    public enum State: Sendable { case ready, missing, needsRecenter }
    public private(set) var state: State = .ready
    private var hasTracked = false
    public init() {}

    public mutating func update(required: Bool, tracked: Bool, explicitRecenter: Bool, released: Bool) {
        if !required {
            self = Self()
        } else if !tracked {
            state = .missing
        } else {
            if !hasTracked || (explicitRecenter && released) {
                state = .ready
            } else if state == .missing {
                state = .needsRecenter
            }
            hasTracked = true
        }
    }
}

/// A held control may only start moving after a healthy, released, centred sample.
public struct DriveInterlock {
    public private(set) var needsRelease = true
    public init() {}

    public mutating func interrupt() { needsRelease = true }

    public mutating func accepts(healthy: Bool, held: Bool, x: Double, y: Double) -> Bool {
        if !healthy {
            interrupt()
        } else if !held && x.isFinite && y.isFinite && abs(x) <= 0.08 && abs(y) <= 0.08 {
            needsRelease = false
        }
        return healthy && !needsRelease
    }
}

/// Builds the 50 Hz control packets and owns the sequence and action counters.
public struct ControlBuilder: Sendable {
    public private(set) var seq: UInt32 = 0
    public private(set) var actionId: UInt16
    public private(set) var actionCode: ActionCode = .none

    public init(initialActionId: UInt16 = UInt16.random(in: 0...UInt16.max)) {
        self.actionId = initialActionId
    }

    /// One press of jump or a flip. Each call is exactly one request.
    public mutating func requestAction(_ code: ActionCode) {
        guard code != .none else { return }
        actionId &+= 1
        actionCode = code
    }

    /// Retire the request without creating another button press on the wire.
    public mutating func clearAction() { actionCode = .none }

    public struct Sticks: Sendable, Equatable {
        public var throttle: Double = 0
        public var yaw: Double = 0
        public var headPan: Double = 0
        public var headTilt: Double = 0
        public var deadman = false
        public var armed = false
        public init() {}
    }

    /// Always send the heartbeat, even when no motion is permitted.
    public mutating func next(sticks: Sticks, permission: SafetyGate.Permission, requestKeyframe: Bool,
                              requestCameraMode: Bool = false, nowUs: UInt64) -> ControlPacket {
        seq &+= 1
        var flags: ControlFlags = [.acceptsCameraModeStatus, .supportsHeadInhibit]
        if requestKeyframe { flags.insert(.requestKeyframe) }
        if requestCameraMode {
            clearAction()
            flags.insert(.requestCameraMode)
            return ControlPacket(seq: seq, tSendUs: nowUs, flags: flags, actionId: actionId)
        }
        let driving = permission == .drive && sticks.deadman
        if !driving || !sticks.armed { clearAction() }
        if permission == .inhibited {
            flags.insert(.inhibitHead)
            return ControlPacket(seq: seq, tSendUs: nowUs, flags: flags, actionId: actionId)
        }
        if driving { flags.insert(.deadman) }
        if sticks.armed && driving { flags.insert(.armed) }
        return ControlPacket(
            seq: seq, tSendUs: nowUs, flags: flags,
            actionCode: actionCode.rawValue, actionId: actionId,
            throttle: driving ? ControlPacket.axis(sticks.throttle) : 0,
            yaw: driving ? ControlPacket.axis(sticks.yaw) : 0,
            headPan: ControlPacket.axis(sticks.headPan),
            headTilt: ControlPacket.axis(sticks.headTilt))
    }
}

/// Shapes a raw stick axis: deadzone, then an expo curve for fine control near centre.
public func shapeStick(_ raw: Double, deadzone: Double = 0.08, expo: Double = 0.4) -> Double {
    guard raw.isFinite else { return 0 }
    let v = max(-1, min(1, raw))
    let mag = abs(v)
    guard mag > deadzone else { return 0 }
    let scaled = (mag - deadzone) / (1 - deadzone)
    let curved = (1 - expo) * scaled + expo * scaled * scaled * scaled
    return v < 0 ? -curved : curved
}
