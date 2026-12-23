import Foundation

/// Beni's status broadcasts, decoded by hand from the protobuf field numbers in nebi-lib 0.2.0's
/// catalog (md.protocol.status.*). Fields Beni leaves out stay nil.
public struct BeniStatus: Equatable {
    public static let robotTopic = "device/status/robot/status"
    public static let modeTopic = "device/status/scheduler/status"
    public static let powerTopic = "device/status/pmu/osd_status"
    public static let standing: UInt32 = 3

    // RobotStatusData
    public var robotState: UInt32?
    public var velocity: Int32?          // the Mac logs this as cm/s (unit unconfirmed)
    public var pitchTenths: Int32?       // body pitch, 0.1 degree, positive = camera looks down
    public var gimbalTenths: Int32?
    public var rollTenths: Int32?
    public var height: UInt32?
    public var sportMode: UInt32?        // 1 Soft, 2 Standard, 3 Sport; 0 unset
    public var bodyFlags: UInt32?
    public var obstacleCm: UInt32?
    public var tripMetres: Double?       // distance counters
    public var sessionMetres: Double?
    // SchedulerStatusData
    public var mode: UInt32?
    public var subMode: UInt32?
    public var locked: UInt32?
    public var paused: UInt32?
    public var egoActive: UInt32?
    public var avoidanceFlags: UInt32?
    public var manualSteering: UInt32?   // byte 0 of the 14-byte Manual state: 0 separate steering
    public var speedGear: UInt32?        // byte 3: the gear Beni is in, 0 slow, 1 normal, 2 sport
    // PmuOsdStatusData
    public var battery: UInt32?
    public var powerBits: UInt32?
    public var powerFlags: UInt32?

    public var robotAt: Double?
    public var modeAt: Double?
    public var powerAt: Double?

    public init() {}

    /// Folds one decrypted message in. Returns false for topics that are not status, or bytes
    /// that do not decode.
    @discardableResult
    public mutating func update(topic: String, plain: [UInt8], at now: Double) -> Bool {
        guard [Self.robotTopic, Self.modeTopic, Self.powerTopic].contains(topic),
              let message = try? Protobuf.parseMessage(plain) else { return false }
        let d = message.data
        func u(_ tag: Int) -> UInt32? { d[tag]?.uint.map { UInt32(truncatingIfNeeded: $0) } }
        func s(_ tag: Int) -> Int32? { d[tag]?.sint.map { Int32(truncatingIfNeeded: $0) } }
        switch topic {
        case Self.robotTopic:
            robotState = u(1); velocity = s(2); obstacleCm = u(4).flatMap { $0 < 65535 ? $0 : nil }
            pitchTenths = s(5); gimbalTenths = s(6); rollTenths = s(7); height = u(8); sportMode = u(9)
            bodyFlags = u(10)
            func metres(_ tag: Int) -> Double? {
                d[tag]?.float.map(Double.init).flatMap { $0.isFinite && $0 >= 0 ? $0 : nil }
            }
            tripMetres = metres(3); sessionMetres = metres(11)
            robotAt = now
        case Self.modeTopic:
            mode = u(1); subMode = u(2); locked = u(4); paused = u(5); egoActive = u(8); avoidanceFlags = u(9)
            manualSteering = Self.steering(d[7]?.data)
            speedGear = manualSteering == nil ? nil : d[7]?.data.map { UInt32($0[3]) }
            modeAt = now
        default:
            battery = u(1); powerBits = u(2); powerFlags = u(3)
            powerAt = now
        }
        return true
    }

    /// Port of feedback.manual_steering: nil unless every byte is one Mondo documents.
    static func steering(_ state: [UInt8]?) -> UInt32? {
        guard let state, state.count == 14, state[0] <= 1, state[1] <= 1, state[2] <= 1, state[3] <= 2,
              state[4] & 0x78 == 0, state[5...].allSatisfy({ $0 == 0 }) else { return nil }
        return UInt32(state[0])
    }

    /// Folded and locked, as Beni sits.
    public var isFolded: Bool { robotState == 0 && locked == 1 }
    public var isStanding: Bool { robotState == Self.standing }

    /// One line for the headset panel and the run log.
    public var summary: String {
        var parts: [String] = []
        if let robotState { parts.append(robotState == Self.standing ? "standing" : "state \(robotState)") }
        if let battery { parts.append("battery \(battery)%") }
        if let pitchTenths { parts.append(String(format: "pitch %.1f°", Double(pitchTenths) / 10)) }
        if let velocity { parts.append("speed \(velocity)") }
        return parts.isEmpty ? "no status yet" : parts.joined(separator: " · ")
    }
}

/// Beni's video substream (UCP substream 1) as HEVC access units: segments append until one
/// arrives with the MORE flag clear (Beni sends 0x07 for middle segments, 0x05 for the last).
/// Port of the pinned media.VideoReassembler's flagged mode.
public struct BeniVideoFrames {
    public struct AccessUnit: Equatable {
        public let data: [UInt8]
        public let keyframe: Bool
        public let segments: Int
        public let firstArrival: Double
    }

    public static let maxBytes = 0x20_0000         // the app's 2 MiB "frame too large, reset"
    public private(set) var oversizeResets = 0
    public private(set) var units = 0
    public private(set) var keyframes = 0
    private var buffer: [UInt8] = []
    private var segments = 0
    private var firstArrival = 0.0

    public init() {}

    public mutating func push(_ body: [UInt8], flags: UInt8, at now: Double) -> AccessUnit? {
        if buffer.isEmpty { firstArrival = now }
        if buffer.count + body.count > Self.maxBytes {
            oversizeResets += 1
            buffer.removeAll(keepingCapacity: true)
            segments = 0
            return nil
        }
        buffer += body
        segments += 1
        if flags & UCP.fMore != 0 { return nil }
        let key = Self.isKeyframe(buffer)
        let unit = AccessUnit(data: buffer, keyframe: key, segments: segments, firstArrival: firstArrival)
        units += 1
        if key { keyframes += 1 }
        buffer.removeAll(keepingCapacity: true)
        segments = 0
        return unit
    }

    /// The app's own rule: a 4-byte start code followed by NAL type 19, 20, 21 (IDR/CRA) or 32 (VPS).
    public static func isKeyframe(_ frame: [UInt8]) -> Bool {
        let n = frame.count
        guard n >= 6 else { return false }
        var i = 0
        while i < n - 5 {
            if frame[i] == 0 && frame[i + 1] == 0 && frame[i + 2] == 0 && frame[i + 3] == 1 {
                let t = (frame[i + 4] >> 1) & 0x3F
                if t == 19 || t == 20 || t == 21 || t == 32 { return true }
                i += 5
            } else {
                i += 1
            }
        }
        return false
    }
}

/// The three video requests the Mac's camera path uses (nebi 0.2.0 bytes, checked in the tests).
public enum BeniVideoRequests {
    public static let statusPath = "/cmd/vt/status"
    public static let statusData: [UInt8] = [0x08, 0x01, 0x12, 0x03, 0x00, 0x00, 0x00]   // version 1, resv[3]
    public static let setModePath = "/cmd/vt/set_mode"
    public static func setModeData(on: Bool) -> [UInt8] { [0x08, on ? 0x01 : 0x00] }
    public static let keyPicturePath = "/cmd/vt/req_iframe"
    public static let keyPictureTopic = "app/cmd/vt/req_iframe"   // one-way, no reply
    public static let keyPictureData: [UInt8] = [0x08, 0x01]
}
