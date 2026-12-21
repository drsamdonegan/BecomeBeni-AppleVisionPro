import Foundation
import Observation

/// SD recording is independent of driving. Each button press answers a fresh signed
/// status once. A tap alone is never evidence that Beni started or stopped recording.
@Observable public final class FPVRecording {
    public enum State: String {
        case ready, recording, starting, stopping, missing, unmounted, storage, usb, full
        case unknown, unsupported, busy, failed, other
        case internalStorage = "internal"
    }

    public private(set) var state: State = .unknown
    public private(set) var seconds = 0
    public private(set) var enabled = false
    private var waiting = false
    private var noReply = false
    @ObservationIgnored private var serial: UInt64 = 0
    @ObservationIgnored private var lastUpdate = -Double.infinity
    @ObservationIgnored private var pressed = -Double.infinity

    public init() {}

    public var recording: Bool { state == .recording || state == .stopping }

    public var duration: String {
        let time = String(format: "%02d:%02d", (seconds / 60) % 60, seconds % 60)
        return seconds < 3600 ? time : "\(seconds / 3600):" + time
    }

    public var title: String {
        if waiting { return recording ? "Ending…" : "Starting…" }
        switch state {
        case .recording: return "End clip"
        case .starting: return "Starting…"
        case .stopping: return "Ending…"
        default: return "Record"
        }
    }

    public var hint: String? {
        if noReply { return "No recording confirmation. Check Beni." }
        switch state {
        case .ready, .starting, .stopping: return nil
        case .recording: return "End the clip before leaving FPV."
        case .missing: return "Insert an SD card in Beni to record."
        case .internalStorage: return "Select the SD card as Beni’s recording destination."
        case .unmounted: return "Beni can’t access the SD card."
        case .storage: return "Check Beni’s SD card."
        case .usb: return "Disconnect USB storage to record."
        case .full: return "Not enough free space on the SD card."
        case .unknown: return "Waiting for Beni’s camera and SD card status…"
        case .unsupported: return "This camera hasn’t reported a supported recording mode."
        case .busy: return "Beni’s camera is busy."
        case .failed: return "Recording request failed. Check Beni."
        case .other: return "Beni is recording. SD destination unconfirmed."
        }
    }

    public func reset(newSession: Bool = false) {
        if newSession { serial = 0 }
        lastUpdate = -.infinity
        pressed = -.infinity
        enabled = false
        state = .unknown
        waiting = false
        noReply = false
        seconds = 0
    }

    public func receive(_ fields: [String], now: Double) {
        guard fields.count == 4, fields[0] == "record",
              let n = UInt64(fields[1]), n > serial, let value = State(rawValue: fields[2]),
              let elapsed = UInt16(fields[3]) else { return }
        serial = n
        lastUpdate = now
        if state != value {
            waiting = false
            noReply = false
            state = value
        }
        if seconds != Int(elapsed) { seconds = Int(elapsed) }
        tick(now: now)
    }

    public func tick(now: Double) {
        if now - lastUpdate >= 1 {
            if lastUpdate.isFinite { reset() }
            return
        }
        if waiting && now - pressed >= 1.25 {
            waiting = false
            noReply = true
        }
        if noReply && now - pressed >= 4 { noReply = false }
        let allowed = !waiting && now - pressed >= 0.6 && (state == .ready || state == .recording)
        if enabled != allowed { enabled = allowed }
    }

    public func request(now: Double) -> String? {
        tick(now: now)
        guard enabled, now >= lastUpdate else { return nil }
        enabled = false
        waiting = true
        noReply = false
        pressed = now
        return "record \(serial) " + (state == .ready ? "start" : "stop")
    }
}
