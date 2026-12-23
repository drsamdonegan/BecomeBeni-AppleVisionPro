import BeniCore
import Foundation
import Observation
import UIKit

/// A few seconds from visionOS to finish what must not be cut short.
@MainActor private final class BackgroundTime {
    private var id = UIBackgroundTaskIdentifier.invalid

    init(_ name: String) {
        id = UIApplication.shared.beginBackgroundTask(withName: name) { [weak self] in
            MainActor.assumeIsolated { self?.end() }
        }
    }

    func end() {
        guard id != .invalid else { return }
        UIApplication.shared.endBackgroundTask(id)
        id = .invalid
    }
}

/// The one connection to Beni, as the rest of the app uses it.
@MainActor @Observable final class BeniDirect {
    static let hotspot = "192.168.7.1"
    private(set) var snapshot = BeniDirectEngine.Snapshot()
    private(set) var problem = ""
    var host = UserDefaults.standard.string(forKey: "beniDirectHost") ?? BeniDirect.hotspot {
        didSet { UserDefaults.standard.set(host, forKey: "beniDirectHost") }
    }
    var choices = BeniDirect.saved() {
        didSet { engine?.choose(choices) }
    }
    @ObservationIgnored private var engine: BeniDirectEngine?
    @ObservationIgnored private var closing: BeniDirectEngine?
    @ObservationIgnored private var again = false              // connect once the last session is closed
    @ObservationIgnored var onPicture: ((BeniDirectEngine.Picture) -> Void)?
    @ObservationIgnored var onNews: ((BeniDirectEngine.News) -> Void)?

    /// Speeds measured on earlier drives, and the top speed chosen last. The gear starts at Standard.
    private static func saved() -> BeniDirectEngine.Choices {
        var c = BeniDirectEngine.Choices()
        let d = UserDefaults.standard
        c.fast = d.object(forKey: "beniFast") as? Bool ?? true
        if let data = d.data(forKey: "beniSpeeds2"), let s = try? JSONDecoder().decode(BeniSpeedStore.self, from: data) {
            c.speeds = s
        }
        return c
    }

    func connect() {
        guard engine == nil else { return }
        guard closing == nil else { again = true; return }     // Beni takes one session at a time
        guard let identity = BeniOwnerStore.load() else {
            problem = "This headset has no Beni pairing yet. Installing BecomeBeni from the paired Mac copies it over, once."
            return
        }
        problem = ""
        let address = host.trimmingCharacters(in: .whitespaces)
        let e = BeniDirectEngine(identity: identity, host: address.isEmpty ? Self.hotspot : address, choices: choices,
                                 publish: { [weak self] snap in
            DispatchQueue.main.async {
                MainActor.assumeIsolated {
                    guard let self, self.engine != nil else { return }
                    self.snapshot = snap
                }
            }
        }, tell: { [weak self] news in
            DispatchQueue.main.async { MainActor.assumeIsolated { self?.take(news) } }
        }, show: { [weak self] picture in
            DispatchQueue.main.async { MainActor.assumeIsolated { self?.onPicture?(picture) } }
        })
        engine = e
        e.start()
    }

    private func take(_ news: BeniDirectEngine.News) {
        if case .speeds(let measured) = news {
            choices.speeds = measured
            if let data = try? JSONEncoder().encode(measured) { UserDefaults.standard.set(data, forKey: "beniSpeeds") }
            return
        }
        if engine != nil { onNews?(news) }
    }

    /// Beni to level, then the session closes. The app asks visionOS for the seconds this takes,
    /// in case it is on its way to the background.
    func disconnect() {
        again = false
        guard let old = engine else { return }
        engine = nil
        closing = old
        snapshot = BeniDirectEngine.Snapshot()
        let time = BackgroundTime("Beni to level")
        old.stop { [weak self] in
            DispatchQueue.main.async {
                MainActor.assumeIsolated {
                    time.end()
                    guard let self else { return }
                    self.closing = nil
                    if self.again { self.again = false; self.connect() }
                }
            }
        }
    }

    // ---- control ---------------------------------------------------------------------------

    func begin() { engine?.begin() }
    func halt() {
        guard let engine else { return }
        engine.halt()
        let time = BackgroundTime("Beni to level")          // a second of level words, or 5 s of folding
        DispatchQueue.main.asyncAfter(deadline: .now() + 6) { MainActor.assumeIsolated { time.end() } }
    }
    func stand() { engine?.stand() }
    func sit() { engine?.sit() }
    func letGo() { engine?.letGo() }
    func record(start: Bool) { engine?.record(start: start) }
    func say(_ opus: Data, talk: UInt64) { engine?.say(opus, talk: talk) }
    func pose(at: Double, pitchTenths: Int, yawTenths: Int, push: (left: Int, right: Int)?, ask: BeniMoves.Ask?) {
        engine?.pose(at: at, pitchTenths: pitchTenths, yawTenths: yawTenths, push: push, ask: ask)
    }
    func raiseTopSpeed() { engine?.raiseTopSpeed() }
    func setFast(_ on: Bool) {
        choices.fast = on
        UserDefaults.standard.set(on, forKey: "beniFast")
    }
}
