import Observation

/// BecomeBeni's moves and horn, separate from the SDK bridge's ActionCode.
public enum FPVAction: String, CaseIterable, Sendable {
    case jump, dance, forward, back, left, right, horn

    public var title: String {
        switch self {
        case .jump: "Jump"
        case .dance: "Beni Dance"
        case .forward: "Forward flip"
        case .back: "Back flip"
        case .left: "Left side flip"
        case .right: "Right side flip"
        case .horn: "Horn"
        }
    }
}

/// Owned by the headset's link. Confirmation and submission have separate short deadlines.
/// Only the next live pose can carry a tap. A missing reply never causes a retry.
@Observable public final class FPVActions {
    public private(set) var open = false
    public private(set) var selected: FPVAction?
    public private(set) var available = false
    public private(set) var message = ""
    public private(set) var status = ""
    public private(set) var waiting = false
    public private(set) var busy = false
    public private(set) var hornReady = false
    private var hasPicture = false
    private var expires = 0.0
    private var hornAfter = 0.0
    private var motionAfter = 0.0
    private var statusAt = -Double.infinity
    private var statusIndex: UInt64 = 0
    private var pending: FPVAction?
    private var sent: (UInt64, FPVAction)?
    private var replyBy = 0.0
    private var clearBy = 0.0

    public init() {}

    public var ready: Bool { open && available && status == "ready" && !waiting && !busy }

    public var hint: String {
        if !hasPicture { return "Waiting for live video and tracking…" }
        if !available { return "Waiting for Beni…" }
        switch status {
        case "ready": return busy ? "Waiting for Beni to recover…" : "Choose a move. Driving and head steering are paused."
        case "charging": return "Unplug Beni before moving."
        case "auto": return "Waiting for manual control…"
        case "video": return "Waiting for live video…"
        case "dance": return "Dancing…"
        case "cooldown": return "Waiting for Beni to recover…"
        case "steady": return "Waiting for Beni to steady…"
        case "gear": return "Waiting for Standard gear…"
        case "settle", "drive": return "Waiting for Beni to settle…"
        default: return "Waiting for Beni's status…"
        }
    }

    public func reset() {
        close()
        hasPicture = false
        available = false
        hornReady = false
        statusAt = -.infinity
        statusIndex = 0
        status = ""
        message = ""
    }

    public func show() {
        guard available, !waiting, !busy else { return }
        open = true
        message = ""
    }

    public func close() {
        open = false
        selected = nil
        pending = nil
        sent = nil
        waiting = false
        message = ""
    }

    public func choose(_ action: FPVAction, now: Double) {
        guard ready, action != .horn else { return }
        selected = action
        expires = now + 4
        message = ""
    }

    public func cancel() { selected = nil }

    public func confirm(now: Double) {
        guard ready, let action = selected, now < expires else { cancel(); return }
        selected = nil
        queue(action, now: now)
    }

    public func horn(now: Double) {
        guard !open, available, !waiting, hornReady else { return }
        queue(.horn, now: now)
    }

    private func queue(_ action: FPVAction, now: Double) {
        waiting = true
        pending = action
        expires = now + 0.15
        message = ""
    }

    public func tick(now: Double, live: Bool, picture: Bool, driving: Bool) {
        hasPicture = live && picture && !driving
        available = hasPicture && now - statusAt < 0.6
        busy = now < motionAfter
        hornReady = available && now >= hornAfter && !waiting
        if selected != nil && (!ready || now >= expires) { selected = nil }
        if pending != nil && (!available || now >= expires || (open && status != "ready")) {
            pending = nil
            waiting = false
            notice("Request cancelled", now)
        }
        if sent != nil && now >= replyBy {
            sent = nil
            waiting = false
            notice("No reply. Check Beni.", now)
        }
        if !message.isEmpty && now >= clearBy { message = "" }
    }

    /// What takes the place of an ordinary head pose.
    public enum Answer: Equatable, Sendable {
        case hold                           // Moves is open without pictures or tracking: send nothing
        case menu                           // Moves is open: level, wheels at zero
        case press(FPVAction)               // the one pose that carries a press
    }

    /// Nil for an ordinary pose. The panel has no drive axes, even while
    /// selecting a move. Lost video and stale status revoke confirmation immediately.
    public func answer(index: UInt64, now: Double) -> Answer? {
        if let action = pending, now < expires, available, now - statusAt < 0.6,
           (action == .horn ? !open : open && status == "ready") {
            pending = nil
            sent = (index, action)
            replyBy = now + 1
            if action == .horn {
                hornAfter = now + 1.05
                hornReady = false
            } else {
                motionAfter = now + 3
                busy = true
            }
            return .press(action)
        }
        // Once video recovers, send neutral menu poses again even if the
        // availability status expired during the interruption.
        if open { return hasPicture ? .menu : .hold }
        return nil
    }

    public func receive(_ fields: [String], now: Double) {
        if fields.count == 3, fields[0] == "actions",
           let n = UInt64(fields[1]), n > statusIndex {
            statusIndex = n
            statusAt = now
            if status != fields[2] { status = fields[2] }
            if status != "ready" { selected = nil }
        } else if fields.count == 4, fields[0] == "action", let (index, action) = sent,
                  UInt64(fields[1]) == index, fields[2] == action.rawValue {
            sent = nil
            waiting = false
            if fields[3] == "requested" {
                notice(action.title + " requested", now)
            } else {
                if action != .horn { motionAfter = now }
                notice(action.title + " declined", now)
            }
        }
    }

    private func notice(_ text: String, _ now: Double) {
        message = text
        clearBy = now + 2
    }
}
