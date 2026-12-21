import Foundation

/// Packet codecs for the headset <-> bridge protocol. See docs/PROTOCOL.md.
/// The Python side (bridge/benibridge/wire.py) is the reference; the tests on
/// both sides share the same known byte strings.
public enum Wire {
    public static let magic: UInt16 = 0x4642
    public static let version: UInt8 = 1
    public static let defaultPort: UInt16 = 47800
    public static let serviceType = "_benifpv._udp"

    public static let controlSize = 28
    public static let statusSize = 42
    public static let videoHeaderSize = 22

    public enum PacketType: UInt8 {
        case control = 1, status = 2, video = 3, flash = 5, previewProgress = 6, panelReceipt = 7
    }

    public static func packetType(_ data: Data) -> PacketType? {
        guard data.count >= 4,
              data.le(UInt16.self, at: 0) == magic,
              data.byte(at: 2) == version else { return nil }
        return PacketType(rawValue: data.byte(at: 3))
    }
}

/// Only requested during a timing trial. Match the scene update to the exact
/// picture using its number and original bridge timestamp. No pose or imagery.
public enum PanelReceipt {
    public static func encode(sequence: UInt32, frame: UInt32, bridgeRxUs: UInt64,
                              elapsedUs: UInt64, roundTripUs: UInt64, hidden: Bool) -> Data {
        var packet = Data()
        packet.appendLE(Wire.magic)
        packet.append(Wire.version)
        packet.append(Wire.PacketType.panelReceipt.rawValue)
        packet.appendLE(sequence)
        packet.appendLE(frame)
        packet.appendLE(bridgeRxUs)
        packet.appendLE(UInt32(clamping: elapsedUs))
        packet.appendLE(UInt32(clamping: roundTripUs))
        packet.append(hidden ? 1 : 0)
        return packet
    }
}

/// Aggregate video counters only. Never a heartbeat or control input.
public enum PreviewProgress {
    public static func encode(sequence: UInt32, replies: Int, assembled: Int, decoded: Int,
                              uploaded: Int, presented: Int, medianMs: Double?) -> Data {
        var packet = Data()
        packet.appendLE(Wire.magic)
        packet.append(Wire.version)
        packet.append(Wire.PacketType.previewProgress.rawValue)
        packet.appendLE(sequence)
        for count in [replies, assembled, decoded, uploaded, presented] {
            packet.appendLE(UInt32(clamping: count))
        }
        let ms = medianMs.flatMap { $0.isFinite && $0 >= 0 && $0 < 60_000 ? UInt32($0.rounded()) : nil }
        packet.appendLE(ms ?? UInt32.max)
        return packet
    }
}

public enum ActionCode: UInt8, Sendable, CaseIterable {
    case none = 0, jump = 1, flipForward = 2, flipBack = 3, flipLeft = 4, flipRight = 5

    public var label: String {
        switch self {
        case .none: return "None"
        case .jump: return "Jump"
        case .flipForward: return "Flip forward"
        case .flipBack: return "Flip back"
        case .flipLeft: return "Flip left"
        case .flipRight: return "Flip right"
        }
    }
}

public enum LinkState: UInt8, Sendable {
    case disconnected = 0, connecting = 1, ready = 2, preview = 3, aimOnly = 4
}

public enum CameraModeState: UInt8, Sendable, CaseIterable {
    case unavailable = 0, blocked = 1, eligible = 2, pending = 3, manual = 4, retry = 5
    case manualPitchUnverified = 6

    public var canRequest: Bool { self == .eligible || self == .retry }
    public var manualConfirmed: Bool { self == .manual || self == .manualPitchUnverified }
}

public enum BridgeSafetyState: UInt8, Sendable {
    case idle = 0, driving = 1, watchdog = 2
}

public enum ActionResult: UInt8, Sendable {
    case none = 0, requested = 1, refusedNotArmed = 2, refusedSpeed = 3
    case refusedLockout = 4, refusedLink = 5, refusedDeadman = 6

    public var label: String {
        switch self {
        case .none: return ""
        case .requested: return "requested"
        case .refusedNotArmed: return "refused: action was not armed"
        case .refusedSpeed: return "refused: stop and let Beni settle"
        case .refusedLockout: return "refused: action cooling down"
        case .refusedLink: return "refused: robot unavailable for actions"
        case .refusedDeadman: return "refused: control was released"
        }
    }

    @available(*, deprecated, renamed: "requested")
    public static var executed: Self { .requested }
}

public struct ControlFlags: OptionSet, Sendable {
    public let rawValue: UInt8
    public init(rawValue: UInt8) { self.rawValue = rawValue }
    public static let deadman = ControlFlags(rawValue: 0x01)
    public static let armed = ControlFlags(rawValue: 0x02)
    public static let requestKeyframe = ControlFlags(rawValue: 0x04)
    public static let requestCameraMode = ControlFlags(rawValue: 0x08)
    public static let acceptsCameraModeStatus = ControlFlags(rawValue: 0x10)
    /// Hold the camera instead of interpreting zero pan/tilt as a request to centre.
    public static let inhibitHead = ControlFlags(rawValue: 0x20)
    /// This client supports pose-loss inhibition. This bit never grants motion.
    public static let supportsHeadInhibit = ControlFlags(rawValue: 0x40)
}

public struct ControlPacket: Equatable, Sendable {
    public var seq: UInt32
    public var tSendUs: UInt64
    public var flags: ControlFlags
    public var actionCode: UInt8
    public var actionId: UInt16
    public var throttle: Int16
    public var yaw: Int16
    public var headPan: Int16
    public var headTilt: Int16

    public init(seq: UInt32, tSendUs: UInt64, flags: ControlFlags = [], actionCode: UInt8 = 0,
                actionId: UInt16 = 0, throttle: Int16 = 0, yaw: Int16 = 0,
                headPan: Int16 = 0, headTilt: Int16 = 0) {
        self.seq = seq
        self.tSendUs = tSendUs
        self.flags = flags
        self.actionCode = actionCode
        self.actionId = actionId
        self.throttle = ControlPacket.clampAxis(Int(throttle))
        self.yaw = ControlPacket.clampAxis(Int(yaw))
        self.headPan = ControlPacket.clampAxis(Int(headPan))
        self.headTilt = ControlPacket.clampAxis(Int(headTilt))
    }

    public static func clampAxis(_ v: Int) -> Int16 {
        Int16(max(-1000, min(1000, v)))
    }

    /// Converts a -1...1 stick value to the wire range, NaN-safe.
    public static func axis(_ v: Double) -> Int16 {
        guard v.isFinite else { return 0 }
        return clampAxis(Int((v * 1000).rounded()))
    }

    public func encode() -> Data {
        var d = Data(capacity: Wire.controlSize)
        d.appendLE(Wire.magic)
        d.append(Wire.version)
        d.append(Wire.PacketType.control.rawValue)
        d.appendLE(seq)
        d.appendLE(tSendUs)
        d.append(flags.rawValue)
        d.append(actionCode)
        d.appendLE(actionId)
        d.appendLE(throttle)
        d.appendLE(yaw)
        d.appendLE(headPan)
        d.appendLE(headTilt)
        return d
    }

    public static func decode(_ data: Data) -> ControlPacket? {
        guard data.count == Wire.controlSize, Wire.packetType(data) == .control else { return nil }
        return ControlPacket(
            seq: data.le(UInt32.self, at: 4),
            tSendUs: data.le(UInt64.self, at: 8),
            flags: ControlFlags(rawValue: data.byte(at: 16)),
            actionCode: data.byte(at: 17),
            actionId: data.le(UInt16.self, at: 18),
            throttle: data.le(Int16.self, at: 20),
            yaw: data.le(Int16.self, at: 22),
            headPan: data.le(Int16.self, at: 24),
            headTilt: data.le(Int16.self, at: 26))
    }
}

public struct StatusPacket: Equatable, Sendable {
    public var lastSeq: UInt32 = 0
    public var echoTSendUs: UInt64 = 0
    public var bridgeTimeUs: UInt64 = 0
    public var linkState: LinkState = .disconnected
    public var safetyState: BridgeSafetyState = .idle
    public var lastActionId: UInt16 = 0
    public var lastActionResult: ActionResult = .none
    public var speedCapPct: UInt8 = 0
    public var videoWidth: UInt16 = 0
    public var videoHeight: UInt16 = 0
    public var flashUs: UInt64 = 0
    public var cameraMode: CameraModeState?

    public init() {}

    public func encode() -> Data {
        var d = Data(capacity: Wire.statusSize)
        d.appendLE(Wire.magic)
        d.append(Wire.version)
        d.append(Wire.PacketType.status.rawValue)
        d.appendLE(lastSeq)
        d.appendLE(echoTSendUs)
        d.appendLE(bridgeTimeUs)
        d.append(linkState.rawValue)
        d.append(safetyState.rawValue)
        d.appendLE(lastActionId)
        d.append(lastActionResult.rawValue)
        d.append(speedCapPct)
        d.appendLE(videoWidth)
        d.appendLE(videoHeight)
        d.appendLE(flashUs)
        if let cameraMode { d.append(cameraMode.rawValue) }
        return d
    }

    public static func decode(_ data: Data) -> StatusPacket? {
        guard data.count == Wire.statusSize || data.count == Wire.statusSize + 1,
              Wire.packetType(data) == .status else { return nil }
        var s = StatusPacket()
        s.lastSeq = data.le(UInt32.self, at: 4)
        s.echoTSendUs = data.le(UInt64.self, at: 8)
        s.bridgeTimeUs = data.le(UInt64.self, at: 16)
        s.linkState = LinkState(rawValue: data.byte(at: 24)) ?? .disconnected
        s.safetyState = BridgeSafetyState(rawValue: data.byte(at: 25)) ?? .idle
        s.lastActionId = data.le(UInt16.self, at: 26)
        s.lastActionResult = ActionResult(rawValue: data.byte(at: 28)) ?? .none
        s.speedCapPct = data.byte(at: 29)
        s.videoWidth = data.le(UInt16.self, at: 30)
        s.videoHeight = data.le(UInt16.self, at: 32)
        s.flashUs = data.le(UInt64.self, at: 34)
        if data.count > Wire.statusSize {
            s.cameraMode = CameraModeState(rawValue: data.byte(at: Wire.statusSize)) ?? .unavailable
        }
        return s
    }
}

public struct VideoFragment: Equatable, Sendable {
    public var frameNo: UInt32
    public var fragIndex: UInt16
    public var fragCount: UInt16
    public var keyframe: Bool
    public var bridgeRxUs: UInt64
    public var payload: Data
    public var requestReceipt = false

    public init(frameNo: UInt32, fragIndex: UInt16, fragCount: UInt16, keyframe: Bool,
                bridgeRxUs: UInt64, payload: Data, requestReceipt: Bool = false) {
        self.frameNo = frameNo
        self.fragIndex = fragIndex
        self.fragCount = fragCount
        self.keyframe = keyframe
        self.bridgeRxUs = bridgeRxUs
        self.payload = payload
        self.requestReceipt = requestReceipt
    }

    public func encode() -> Data {
        var d = Data(capacity: Wire.videoHeaderSize + payload.count)
        d.appendLE(Wire.magic)
        d.append(Wire.version)
        d.append(Wire.PacketType.video.rawValue)
        d.appendLE(frameNo)
        d.appendLE(fragIndex)
        d.appendLE(fragCount)
        d.append(UInt8(keyframe ? 1 : 0) | (requestReceipt ? 2 : 0))
        d.append(0)
        d.appendLE(bridgeRxUs)
        d.append(payload)
        return d
    }

    public static func decode(_ data: Data) -> VideoFragment? {
        guard data.count >= Wire.videoHeaderSize, Wire.packetType(data) == .video else { return nil }
        let count = data.le(UInt16.self, at: 10)
        let index = data.le(UInt16.self, at: 8)
        guard count > 0, index < count else { return nil }
        return VideoFragment(
            frameNo: data.le(UInt32.self, at: 4),
            fragIndex: index,
            fragCount: count,
            keyframe: data.byte(at: 12) & 0x01 != 0,
            bridgeRxUs: data.le(UInt64.self, at: 14),
            payload: Data(data.dropFirst(Wire.videoHeaderSize)),
            requestReceipt: data.byte(at: 12) & 2 != 0)
    }

    /// Splits one access unit into datagram-sized fragments (used by tests and tools).
    public static func fragment(frameNo: UInt32, data: Data, keyframe: Bool, bridgeRxUs: UInt64,
                                maxPayload: Int = 1200) -> [VideoFragment] {
        guard !data.isEmpty else { return [] }
        let bytes = Data(data)
        let count = (bytes.count + maxPayload - 1) / maxPayload
        return (0..<count).map { i in
            let lo = i * maxPayload
            let hi = min(bytes.count, lo + maxPayload)
            return VideoFragment(frameNo: frameNo, fragIndex: UInt16(i), fragCount: UInt16(count),
                                 keyframe: keyframe, bridgeRxUs: bridgeRxUs,
                                 payload: bytes.subdata(in: lo..<hi))
        }
    }
}

/// True if 32-bit counter `a` is strictly older than `b`, allowing wrap-around.
public func counterIsOlder(_ a: UInt32, than b: UInt32) -> Bool {
    a != b && (b &- a) < 0x8000_0000
}

// MARK: - Little-endian helpers

extension Data {
    func byte(at offset: Int) -> UInt8 {
        self[self.startIndex + offset]
    }

    func le<T: FixedWidthInteger>(_ type: T.Type, at offset: Int) -> T {
        let size = MemoryLayout<T>.size
        precondition(offset >= 0 && offset + size <= count, "read past end of packet")
        var value: T = 0
        for i in 0..<size {
            value |= T(truncatingIfNeeded: self[startIndex + offset + i]) << T(8 * i)
        }
        return value
    }

    mutating func appendLE<T: FixedWidthInteger>(_ value: T) {
        var v = value.littleEndian
        Swift.withUnsafeBytes(of: &v) { self.append(contentsOf: $0) }
    }
}
