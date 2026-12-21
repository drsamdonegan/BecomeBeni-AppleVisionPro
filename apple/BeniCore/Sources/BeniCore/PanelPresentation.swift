/// A GPU upload becomes eligible for drive only on an active scene update.
/// Physical display scanout and wearer visibility remain unverified.
@MainActor
public final class PanelPresentation {
    public private(set) var generation: UInt64 = 0
    private var origin: UInt64?
    private var pending: (() -> Void)?

    public init() {}

    public func reset() {
        generation &+= 1
        origin = nil
        pending = nil
    }

    public func uploaded(origin: UInt64, generation: UInt64, displayed: @escaping () -> Void) {
        guard generation == self.generation, origin > (self.origin ?? 0) else { return }
        self.origin = origin
        pending = displayed
    }

    /// A fresh upload can enable a hidden panel. Wait for a subsequent tick
    /// with the panel active before acknowledging it, once per upload.
    public func update(at now: UInt64, panelActive: Bool) -> Bool {
        guard let origin, now >= origin,
              Double(now - origin) / 1_000_000 <= SafetyGate().maxVideoAgeS else {
            self.origin = nil
            pending = nil
            return false
        }
        if panelActive, let displayed = pending {
            pending = nil
            displayed()
        }
        return true
    }
}
