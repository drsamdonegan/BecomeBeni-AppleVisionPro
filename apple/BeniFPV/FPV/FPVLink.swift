import BeniCore
import Foundation
import Network
import Observation
import QuartzCore
import simd

/// BecomeBeni's link to the Mac's FPV program: signed challenges answered with head pitch and yaw
/// ("l<pitch>:<yaw>") and, while both hands hold, each hand's push (":t<left mm>:<right mm>").
/// Pictures arrive as signed fragments with a tag each (camera pitch and yaw, FPV flags).
@MainActor @Observable final class FPVLink {
    private var network: NWConnection?
    private var channel: PanChannel?
    private var lastReply: ContinuousClock.Instant?
    private var referenceElevation: Double?
    private var timer: Task<Void, Never>?
    @ObservationIgnored private var video = PanAssembler()
    @ObservationIgnored var submit: ((PanPicture) -> Void)?
    @ObservationIgnored var readForward: () -> SIMD3<Double>? = { nil }
    @ObservationIgnored private var tags: [UInt32: PanTag] = [:]
    @ObservationIgnored private var lastNotice: ContinuousClock.Instant?
    @ObservationIgnored private var lastView: ContinuousClock.Instant?
    @ObservationIgnored private var lastDiag: ContinuousClock.Instant?
    @ObservationIgnored private var lookYaw = LookYaw()
    @ObservationIgnored private(set) var shown: UInt32 = 0
    /// Pictures that arrived whole (shown or not), pose challenges seen, and the longest gap
    /// between link ticks since the last report (ms): the Mac tells link loss from a busy headset.
    @ObservationIgnored private(set) var received: UInt32 = 0
    @ObservationIgnored private(set) var asks: UInt32 = 0
    @ObservationIgnored private var tickGapMS = 0
    @ObservationIgnored private var lastTickAt: CFTimeInterval?
    @ObservationIgnored private(set) var newestShown: UInt32 = 0
    @ObservationIgnored private(set) var focal: Double?
    @ObservationIgnored var onClick: ((Bool) -> Void)?       // true: drive engaged, false: released

    let actions = FPVActions()
    let recording = FPVRecording()

    var canRecord: Bool {
        showingCamera && following && !paused && !reconnecting && linkState == .connected
            && beniState == "running" && mode == "beni" && recording.enabled
    }

    func pressRecord() {
        guard canRecord, let command = recording.request(now: CACurrentMediaTime()) else { return }
        send(command)
    }

    @ObservationIgnored private var lastPicture: ContinuousClock.Instant?

    var status = "Connecting to the Mac…"
    var ready = false
    var foreground = false
    var active = false
    /// From the Mac's "opts": the pinch walls on (WALLS=OFF turns them off without a reinstall)
    /// and the Beni noise level the Mac is using ("" until it says).
    var wallsOn = true
    var noise = ""
    private(set) var askedNoise: String?
    /// Top speed the Mac is using: "normal" (today's Standard) or "fast" (forward pushes in Sport).
    var speed = ""
    /// Why Fast gives nothing this run, if it doesn't: "no_faster" (Beni measured no faster in
    /// Sport at full push) or "fault" (Beni tipped while in Sport). Empty: Fast works.
    var fastOff = ""
    private(set) var askedSpeed: String?
    var finished = false
    var phase = ""
    var angle = 0
    var pictureNote = ""
    /// Both sources of each hand (ARKit contact and Apple's pinch) and the drive they make.
    private(set) var hands = FPVHands()
    @ObservationIgnored private(set) var events = PinchEvents()
    /// From the Mac's picture tags.
    private(set) var lookPaused = false
    private(set) var gearName = "Standard"
    private(set) var gear = 1               // from the tags: 0 Soft, 1 Standard, 2 Sport
    private(set) var askedGear: Int?        // the last gear asked for, until the tags show it
    static let gearNames = ["Soft", "Standard", "Sport"]
    private(set) var surroundings = 1      // 0 none, 1 semi-dark, 2 dark
    private(set) var reconnecting = false

    var driving: Bool { hands.engaged }
    var following: Bool { phase == "fpvFollow" }
    var showingCamera: Bool { active && foreground && !finished }


    private func age(_ stamp: ContinuousClock.Instant) -> Double {
        let parts = stamp.duration(to: .now).components
        return Double(parts.seconds) + Double(parts.attoseconds) * 1e-18
    }

    // ---- hands ---------------------------------------------------------------------------

    /// ARKit: one hand's palm position and thumb-to-index gap, or nil when not tracked.
    func handReading(_ side: FPVHands.Side, position: SIMD3<Float>?, gap: Float?) {
        hands.reading(side, position: position, gap: gap, now: CACurrentMediaTime())
    }

    /// Apple's pinch: the gesture's events now (empty when it ends or is cancelled).
    func pinchEvents(_ seen: [PinchEvents.Seen]) {
        let on = events.update(seen)
        let now = CACurrentMediaTime()
        var left = on.contains(0), right = on.contains(1)
        if on.contains(2) {                       // no chirality: the hand nearer a pinch
            if hands.closerHand(now) == .left { left = true } else { right = true }
        }
        hands.system(.left, left)
        hands.system(.right, right)
    }

    /// Every scene frame: contact timing, engage and release.
    func handTick() {
        let now = CACurrentMediaTime()
        if following && showingCamera && !paused && !reconnecting && !actions.open && !actions.busy {
            hands.goLive(now)
        } else if hands.live != nil {
            idleHands()
        }
        let forward = readForward().map { SIMD3<Float>(Float($0.x), Float($0.y), Float($0.z)) }
        guard let event = hands.tick(now, forward: forward) else { return }
        act(event)
    }

    private func act(_ event: FPVHands.Event) {
        switch event {
        case .engaged:
            onClick?(true)
        case .released(let drop):
            sendRelease()
            send(FPVHandReport.drop(drop))
            onClick?(false)
        }
    }

    private func idleHands() {
        if let event = hands.goIdle() { act(event) }
    }

    func openMoves() {
        guard !driving else { return }
        actions.show()
        if actions.open { idleHands() }
    }

    private func updateActions(tracking: Bool) {
        let live = showingCamera && following && !paused && !reconnecting && linkState == .connected
            && beniState == "running" && (mode == "beni" || mode == "practice")
            && (lastReply.map { age($0) < 0.15 } ?? false) && tracking
        let picture = !noticeRecent && (lastPicture.map { age($0) < 0.5 } ?? false)
        actions.tick(now: CACurrentMediaTime(), live: live, picture: picture, driving: driving)
    }

    private func sendRelease() {
        // Sent at once and twice more: a lost packet must not leave the wheels to the 0.25 s age.
        send("drive0")
        for delay in [0.02, 0.05] {
            DispatchQueue.main.asyncAfter(deadline: .now() + delay) { [weak self] in
                guard let self, !self.hands.engaged, !self.finished else { return }
                self.send("drive0")
            }
        }
    }

    // ---- prompts -------------------------------------------------------------------------

    static func prompt(_ phase: String) -> String? {
        switch phase {
        case "fpvWait": return "Face forward and choose Begin."
        case "fpvCheck": return "Hold still. The Mac is checking Beni."
        case "fpvCenter": return "Hold your head level and straight. Beni is being held level."
        case "fpvFollow": return "Look around. Drive: pinch both hands, push away to go, pull back to reverse."
        case "fpvEnd": return "Returning Beni to level."
        default: return nil
        }
    }

    // ---- connection ----------------------------------------------------------------------
    // Robust by design: nothing here ends the run on a timeout, so the app never needs reopening: a quiet Mac is rejoined with a fresh hello
    // (a new session key) every second, forever, from whatever address the headset now has.
    // Only Stop here or the Mac's own end closes it.

    /// Which link is down, for the line over the picture.
    enum LinkState: Equatable { case searching, joining, connected, reconnecting, paused }
    private(set) var linkState = LinkState.searching
    /// The Mac's word for Beni's side: running, connecting, beniLost, fault, sitting, standing…
    private(set) var beniState = ""
    private(set) var beniDetail = ""
    @ObservationIgnored private var base: Data?
    @ObservationIgnored private var helloID = ""
    @ObservationIgnored private var helloNonce = ""
    @ObservationIgnored private var lastHello: ContinuousClock.Instant?
    @ObservationIgnored private var heard: ContinuousClock.Instant?
    @ObservationIgnored private(set) var rejoins = 0
    /// Listen and talk (FPVVoice). Never affects driving or the look.
    @ObservationIgnored var voice: FPVVoice? {
        didSet {
            voice?.sendWish = { [weak self] text in self?.send(text) }
            voice?.sendNote = { [weak self] text in self?.send(text) }
            voice?.sendTalk = { [weak self] opus in
                guard let self, var sealer = self.sealer, let packet = sealer.seal(opus) else { return }
                self.sealer = sealer
                self.network?.send(content: packet, completion: .idempotent)
            }
        }
    }
    @ObservationIgnored private var sealer: VoiceSealer?
    /// The Mac's run: "beni", or "practice" with the stand-in.
    private(set) var mode = ""
    /// The person's travel (cm of push for full speed) and curve (tenths), sent to the Mac.
    @ObservationIgnored var settings: [String: Int] = [:] { didSet { sendSettings() } }
    @ObservationIgnored private var lastSettings: ContinuousClock.Instant?
    @ObservationIgnored private var lastGearAsk: ContinuousClock.Instant?

    private func sendSettings() {
        guard channel != nil else { return }
        lastSettings = .now
        for (key, value) in settings.sorted(by: { $0.key < $1.key }) { send("set \(key) \(value)") }
    }
    private(set) var paused = false

    /// Every way to reach the Mac, tried at once; the first signed welcome wins. Labels: "last"
    /// (the address that last worked), "mac" (addresses the Mac's installer left on the headset),
    /// "found" (Bonjour), "typed".
    @ObservationIgnored private var candidates: [(label: String, endpoint: NWEndpoint)] = []
    @ObservationIgnored private var joiners: [(label: String, conn: NWConnection)] = []
    /// How the current link joined, for the menu ("found", "last", …).
    private(set) var joinedVia = ""
    /// The headset refused local network access to this app (Settings → Privacy → Local Network).
    private(set) var localNetworkDenied = false

    /// A way to reach the Mac. While not joined it is tried at once, beside the others.
    func connect(to endpoint: NWEndpoint, label: String = "found") {
        guard !finished else { return }
        guard let pair = PanChannel.installedPair() else {
            status = "This headset is not paired with the Mac. Install BecomeBeni from the Mac."
            return
        }
        base = pair
        if !candidates.contains(where: { $0.endpoint == endpoint }) {
            candidates.append((label, endpoint))
            if channel == nil && !helloID.isEmpty { join(label, endpoint) }
        }
        if helloID.isEmpty || (network == nil && joiners.isEmpty) { rejoin() }
        startTimer()
    }

    private func startTimer() {
        guard timer == nil else { return }
        timer = Task { [weak self] in
            while !Task.isCancelled {
                guard let self, !self.finished else { break }
                self.tick()
                try? await Task.sleep(nanoseconds: 25_000_000)
            }
        }
    }

    /// A line for the Mac's report (window, scene and link events), queued while not joined.
    @ObservationIgnored private var pendingNotes: [String] = []
    func note(_ text: String) {
        let clean = text.unicodeScalars.filter { $0.isASCII && $0.value >= 32 }.map(String.init).joined()
        let line = "vnote app " + String(clean.prefix(100))
        if channel == nil { pendingNotes = Array((pendingNotes + [line]).suffix(20)); return }
        send(line)
    }

    /// The menu's Practice button: three signed requests on every way to the Mac, a second apart.
    /// Only a Mac waiting at its word prompt takes it; the run it starts is joined as usual.
    func requestPractice() {
        guard let base, channel == nil else { return }
        practiceAsked = .now
        for delay in [0.0, 1.0, 2.0] {
            DispatchQueue.main.asyncAfter(deadline: .now() + delay) { [weak self] in
                guard let self, self.channel == nil else { return }
                let packet = PanChannel.practiceRequest(nonce: PanChannel.nonce(), base: base)
                for j in self.joiners { j.conn.send(content: packet, completion: .idempotent) }
            }
        }
    }
    private(set) var practiceAsked: Date?

    func connect(host: String, label: String = "typed") {
        connect(to: .hostPort(host: NWEndpoint.Host(host), port: 47818), label: label)
    }

    /// Start FPV: a fresh session with the Mac before the space opens, unless a run is begun.
    func resetForStart() {
        guard !active else { return }
        rejoin("Start FPV")
    }

    /// A fresh hello on every way at once: a new session id and nonce, so a new session key.
    private func rejoin(_ why: String = "") {
        guard !candidates.isEmpty, !finished else { return }
        actions.reset()
        recording.reset(newSession: true)
        lastPicture = nil
        mode = ""
        beniState = ""
        beniDetail = ""
        if heard != nil || !why.isEmpty { note("rejoin: \(why.isEmpty ? "start" : why) active \(active ? 1 : 0)") }
        network?.cancel()
        network = nil
        for j in joiners { j.conn.cancel() }
        joiners = []
        channel = nil
        helloID = UUID().uuidString.lowercased()
        helloNonce = PanChannel.nonce()
        lastHello = nil
        joinStarted = .now
        if linkState != .paused { linkState = heard == nil ? .joining : .reconnecting }
        if heard != nil { rejoins += 1 }
        for c in candidates { join(c.label, c.endpoint) }
    }

    /// One way: IPv4 first (the Mac's FPV program and every home router speak it); a Bonjour
    /// name is also tried over any IP version.
    private func join(_ label: String, _ endpoint: NWEndpoint) {
        var kinds: [NWParameters] = []
        let v4 = NWParameters.udp
        (v4.defaultProtocolStack.internetProtocol as? NWProtocolIP.Options)?.version = .v4
        kinds.append(v4)
        if case .service = endpoint { kinds.append(.udp) }
        for params in kinds {
            let conn = NWConnection(to: endpoint, using: params)
            conn.stateUpdateHandler = { [weak self] state in
                Task { @MainActor in self?.noteNetwork(state) }
            }
            joiners.append((label, conn))
            conn.start(queue: Self.netQueue)
            receive(conn)
            sayHello(on: conn)
        }
    }

    private func noteNetwork(_ state: NWConnection.State) {
        switch state {
        case .waiting(let error), .failed(let error):
            if Self.denied(error) { localNetworkDenied = true }
        case .ready:
            localNetworkDenied = false
        default:
            break
        }
    }

    /// The system's "no local network for this app" answers.
    static func denied(_ error: NWError) -> Bool {
        switch error {
        case .dns(let code): return code == -65570 || code == -65555   // PolicyDenied, NoAuth
        case .posix(let code): return code == .EPERM || code == .EACCES
        default: return false
        }
    }

    func browserFailed(_ error: NWError) {
        if Self.denied(error) { localNetworkDenied = true }
    }

    @ObservationIgnored private var joinStarted: ContinuousClock.Instant?

    private func sayHello(on conn: NWConnection) {
        guard let base else { return }
        conn.send(content: PanChannel.hello(id: helloID, nonce: helloNonce, base: base, began: active),
                  completion: .idempotent)
    }

    private func sayHello() {
        lastHello = .now
        for j in joiners { sayHello(on: j.conn) }
    }

    /// The first way that answered: keep it, close the rest, remember its address.
    private func adopt(_ conn: NWConnection) {
        joinedVia = joiners.first(where: { $0.conn === conn })?.label ?? ""
        for j in joiners where j.conn !== conn { j.conn.cancel() }
        joiners = []
        network = conn
        localNetworkDenied = false
        if case .hostPort(let host, _)? = conn.currentPath?.remoteEndpoint {
            var text = "\(host)"
            if let cut = text.firstIndex(of: "%") { text = String(text[..<cut]) }
            if !text.isEmpty { UserDefaults.standard.set(text, forKey: "lastMac") }
        }
    }

    private func tick() {
        if active && following { updateActions(tracking: tracked) }
        let tickNow = CACurrentMediaTime()
        recording.tick(now: tickNow)
        if let last = lastTickAt { tickGapMS = max(tickGapMS, Int((tickNow - last) * 1000)) }
        lastTickAt = tickNow
        voice?.tick(linked: channel != nil && heard.map { age($0) < 1.0 } ?? false && !paused)
        if channel == nil {                       // waiting for the welcome: hello every second
            if lastHello.map({ age($0) >= 1.0 }) ?? true {
                // no welcome for 3 s: a fresh connection (the network or the Mac may have changed)
                if joinStarted.map({ age($0) > 3 }) ?? true { rejoin("no welcome in 3 s") } else { sayHello() }
            }
            if heard == nil && !status.hasPrefix("Connecting") && !status.hasPrefix("FPV ended") && !active {
                status = "Connecting to the Mac…"
            }
            return
        }
        guard let heard else { return }
        let quiet = age(heard)
        let lost = quiet > 0.5
        if lost && linkState == .connected { linkState = .reconnecting }
        if lost && active { idleHands() }
        reconnecting = lost
        if quiet > 2.0, lastHello.map({ age($0) >= 1.0 }) ?? true {
            rejoin("Mac quiet \(Int(quiet*10))ds")   // the Mac went quiet: a fresh hello, forever
            return
        }
        if lastSettings.map({ age($0) >= 2.0 }) ?? true { sendSettings() }
        // a new Beni segment starts in the Mac's gear: ask again for the one chosen here
        if let asked = askedGear, asked != gear, !driving, active,
           lastGearAsk.map({ age($0) >= 1.0 }) ?? true {
            lastGearAsk = .now
            send("gear \(asked)")
        }
        if active && focal != nil, lastView.map({ age($0) >= 0.5 }) ?? true {
            lastView = .now
            send("nview \(shown) \(newestShown) \(received) \(asks) \(tickGapMS) \(joinedVia.isEmpty ? "-" : joinedVia)")
            tickGapMS = 0
        }
        if active, lastDiag.map({ age($0) >= 0.5 }) ?? true {
            lastDiag = .now
            send(FPVHandReport.line(hands, events, now: CACurrentMediaTime()))
        }
        ready = foreground && !active && !paused && quiet < 0.15 && tracked
    }

    /// The scene went inactive or to the background: the wheels stop and the look holds, and
    /// the Mac waits (no end). resume() picks up again, with a fresh hello if needed.
    func pause() {
        guard !finished, !paused else { return }
        actions.reset()
        recording.reset()
        lastPicture = nil
        note("pause active \(active ? 1 : 0)")
        paused = true
        linkState = .paused
        if hands.engaged { sendRelease() }
        idleHands()
        voice?.pause()
        send("pause")
    }

    func resume() {
        guard !finished, paused else { return }
        paused = false
        note("resume")
        linkState = heard.map({ age($0) < 0.5 }) ?? false ? .connected : .reconnecting
        send("resume")
        if heard.map({ age($0) > 2.0 }) ?? true { rejoin("resume after quiet") }
    }

    /// What the line over the picture says when something is down.
    var downLine: String? {
        if paused { return "Paused. Beni's wheels are stopped." }
        switch linkState {
        case .searching: return "Looking for the Mac…"
        case .joining: return "Connecting to the Mac…"
        case .reconnecting: return "Reconnecting to the Mac… Beni's wheels are stopped."
        default: break
        }
        switch beniState {
        case "beniLost": return beniDetail.isEmpty ? "Beni link lost. Reconnecting…" : beniDetail
        case "fault", "sitting", "standing": return beniDetail
        case "connecting": return beniDetail
        default: return nil
        }
    }

    /// The Mac's run ended (Return or QUIT there). The app stays joinable: it keeps saying hello,
    /// so the next FPV or PRACTICE on the Mac is joined with no code and no reopening.
    private func macEnded(_ detail: String) {
        note("Mac ended: \(detail)")
        if hands.engaged { sendRelease() }
        idleHands()
        active = false
        ready = false
        referenceElevation = nil
        status = detail.isEmpty ? "FPV ended on the Mac. Type FPV there to carry on." :
            "FPV ended on the Mac (\(detail)). Type FPV there to carry on."
        channel = nil
        sealer = nil
        heard = nil
        lastReply = nil
        beniState = ""
        beniDetail = ""
        mode = ""
        tags = [:]
        video = PanAssembler()
        linkState = .searching
        runsEnded += 1
        rejoin("Mac run ended")
    }
    /// Counts the Mac's run ends, so the immersive view can close its picture.
    private(set) var runsEnded = 0

    func stand() { send("stand") }
    func sit() { send("sit") }

    func tag(for id: UInt32) -> PanTag? { tags[id] }
    var noticeRecent: Bool { lastNotice.map { (0...1.0).contains(age($0)) } ?? false }

    func noteShown(_ id: UInt32) {
        lastPicture = .now
        shown &+= 1
        newestShown = max(newestShown, id)
    }

    /// Ask the Mac for a gear. It changes only with the wheels at zero, and Sport only after
    /// CALIBRATE ran in Sport; the tags then show the gear in use.
    func askGear(_ g: Int) {
        guard (0...2).contains(g), !driving, channel != nil, !finished else { return }
        askedGear = g
        for _ in 0..<3 { send("gear \(g)") }
    }

    /// Ask the Mac for a top speed (normal, fast); opts then show the one in use.
    func askSpeed(_ value: String) {
        guard ["normal", "fast"].contains(value), channel != nil, !finished else { return }
        askedSpeed = value
        for _ in 0..<3 { send("speed \(value)") }
        note("speed asked \(value)")
    }

    /// Ask the Mac for a Beni noise level (off, low, high); opts then show the level in use.
    func askNoise(_ level: String) {
        guard ["off", "low", "high"].contains(level), channel != nil, !finished else { return }
        askedNoise = level
        for _ in 0..<3 { send("noise \(level)") }
        note("noise asked \(level)")
    }

    var gearRefused: Bool { askedGear != nil && askedGear != gear && !driving }

    func setPictureNote(_ text: String) {
        if pictureNote != text { pictureNote = text }
    }

    private func noteTag(_ tag: PanTag) {
        focal = tag.focal
        if !tag.noPicture {
            let f = tag.flags
            if lookPaused != (f & 4 != 0) { lookPaused = f & 4 != 0 }
            let g = Int((f >> 3) & 3)                   // the gear Beni drives in (bits 3-4)
            if gear != g { gear = g; gearName = FPVLink.gearNames[min(g, 2)] }
            let dim = f & 32 != 0 ? 0 : f & 64 != 0 ? 2 : 1
            if surroundings != dim { surroundings = dim }
        }
        if tag.noPicture {
            lastNotice = .now
            return
        }
        tags[tag.id] = tag
        if tags.count > 16 { tags = tags.filter { $0.key + 16 > tag.id } }
    }

    private var tracked: Bool { PanChannel.elevation(readForward()) != nil }

    func begin() {
        guard foreground, ready, !finished, !active else { return }
        guard let lastReply, (0...0.15).contains(age(lastReply)) else { return }
        guard let elevation = PanChannel.elevation(readForward()),
              let heading = PanChannel.lookHeading(readForward()) else { return }
        referenceElevation = elevation
        lookYaw = LookYaw(zero: heading)
        active = true
        ready = false
        note("begin")
        status = "Keep facing Beni. Checking the link…"
    }

    private func send(_ fields: String) {
        guard let data = channel?.packet(fields) else { return }
        network?.send(content: data, completion: .idempotent)
    }

    /// The link's own queue: the next datagram is asked for at once, off the main thread, so a
    /// busy frame (hand tracking, RealityKit) never leaves the socket full. The practice run of
    /// 21 December lost pose challenges and pictures for up to 2.7 s while the hands drove; the
    /// headset's own reports kept arriving, so the Mac-to-headset side was backing up here.
    nonisolated static let netQueue = DispatchQueue(label: "benifpv.link", qos: .userInteractive)

    nonisolated private static func pump(_ conn: NWConnection,
                                         _ deliver: @escaping (Data?, NWError?) -> Void) {
        conn.receiveMessage { data, _, _, error in
            deliver(data, error)
            if error == nil { pump(conn, deliver) }
        }
    }

    private func receive(_ conn: NWConnection) {
        Self.pump(conn) { [weak self] data, error in
            DispatchQueue.main.async {
                MainActor.assumeIsolated {
                    guard let self, !self.finished,
                          self.network === conn || self.joiners.contains(where: { $0.conn === conn }) else { return }
                    guard error == nil else {
                        // a network change: the timer's fresh hello opens a new connection
                        if self.network === conn { self.reconnecting = true }
                        return
                    }
                    if let data { self.reply(data, from: conn) }
                }
            }
        }
    }

    private func reply(_ data: Data, from conn: NWConnection) {
        if channel == nil {
            if let base, let joined = PanChannel.welcome(data, id: helloID, nonce: helloNonce, base: base) {
                adopt(conn)
                channel = joined
                let waiting = pendingNotes
                pendingNotes = []
                for line in waiting { send(line) }
                sealer = joined.voiceSealer
                heard = .now
                if !paused { linkState = .connected }
                if !active { status = "Connected. Face Beni and choose Begin." }
            }
            return
        }
        guard conn === network else { return }
        if data.starts(with: "bpt2".utf8) {
            if active, let tag = channel?.lookTag(data) { noteTag(tag) }
            return
        }
        if data.starts(with: "bpv1".utf8) {
            if showingCamera, let part = channel?.videoFragment(data),
               let picture = video.push(part) {
                received &+= 1
                submit?(picture)
            }
            return
        }
        if data.starts(with: "bva1".utf8) {
            if var sealer, let opus = sealer.open(data) {
                self.sealer = sealer
                voice?.heard(opus)
            }
            return
        }
        if let fields = channel?.message(data) {
            heard = .now
            if fields.first == "record" {
                if !paused && active && following && mode == "beni" && beniState == "running" {
                    recording.receive(fields, now: CACurrentMediaTime())
                }
                return
            }
            if fields.first == "actions" || fields.first == "action" {
                actions.receive(fields, now: CACurrentMediaTime())
                return
            }
            if fields.first == "voice" { voice?.macLine(fields); return }
            if fields.first == "opts" {
                // The Mac's options for this run: walls=0|1 (the invisible pinch walls) and
                // noise=off|low|high (how much of Beni's own noise the Mac takes out).
                if !fields.contains(where: { $0.hasPrefix("fastoff=") }), !fastOff.isEmpty { fastOff = "" }
                for f in fields.dropFirst() {
                    let kv = f.split(separator: "=", maxSplits: 1).map(String.init)
                    guard kv.count == 2 else { continue }
                    if kv[0] == "walls", (kv[1] == "1") != wallsOn { wallsOn = kv[1] == "1" }
                    if kv[0] == "noise", kv[1] != noise { noise = kv[1] }
                    if kv[0] == "speed", kv[1] != speed { speed = kv[1] }
                    if kv[0] == "fastoff", kv[1] != fastOff { fastOff = kv[1] }
                }
                return
            }
            if fields.first == "mode", fields.count == 2 {
                if mode != fields[1] { mode = fields[1] }
                return
            }
            if fields.first == "state", fields.count >= 2 {
                let detail = fields.dropFirst(2).joined(separator: " ")
                if beniState != fields[1] { beniState = fields[1] }
                if beniDetail != detail { beniDetail = detail }
                if fields[1] != "running" {
                    actions.reset()
                    recording.reset()
                    lastPicture = nil
                    idleHands()
                }
                if fields[1] == "ended" { macEnded(detail) }
            }
            return
        }
        guard let (token, phase) = channel?.challenge(data) else { return }
        asks &+= 1
        heard = .now
        if !paused && linkState != .connected { linkState = .connected }
        if phase == "fpvDone" || phase == "halt" {
            // A Beni segment closing (Beni lost, a fault, a sit). The run goes on: only the Mac's
            // "state ended" or Stop here ends it. Answer level so the closing steps run cleanly.
            actions.reset()
            recording.reset()
            idleHands()
            send("pose \(token) lhold")
            return
        }
        guard let text = Self.prompt(phase) else { return }
        lastReply = .now
        if self.phase != phase {
            self.phase = phase
            if phase != "fpvFollow" {
                actions.reset()
                recording.reset()
                idleHands()
            }
        }
        let waiting = phase == "fpvWait"
        if !active {
            status = tracked ? (waiting ? text : "Connected. Face Beni and choose Begin.") : "Waiting for head tracking…"
            send("pose \(token) lwait")
            return
        }
        // Paused or the head not tracked: the Mac holds the look and keeps the wheels at zero.
        guard foreground, !paused, let zero = referenceElevation, let elevation = PanChannel.elevation(readForward()),
              let pitch = PanChannel.pitch(elevation, from: zero) else {
            actions.tick(now: CACurrentMediaTime(), live: false, picture: false, driving: driving)
            send("pose \(token) lhold")
            return
        }
        angle = pitch
        let message = waiting ? "Keep facing Beni…" : text
        if status != message { status = message }
        let yaw = lookYaw.update(PanChannel.lookHeading(readForward()))
        var answer = "l\(pitch):\(yaw)"
        if following {
            updateActions(tracking: true)
            if let fields = actions.answer(index: channel?.sequence ?? 0, pose: answer, now: CACurrentMediaTime()) {
                answer = fields
            } else if let tank = hands.answer, !actions.busy {
                answer += tank
            }
        }
        send("pose \(token) \(answer)")
    }

    func end(_ message: String = "Test stopped.", reason: String = "user") {
        guard !finished else { return }
        actions.reset()
        recording.reset()
        lastPicture = nil
        note("end: \(reason)")
        voice?.shutDown()
        if hands.engaged { sendRelease() }
        if let conn = network, let channel {
            // Stop three times: one lost packet must not leave the Mac's run going.
            conn.send(content: channel.packet("stop"), completion: .idempotent)
            conn.send(content: channel.packet("stop"), completion: .idempotent)
            conn.send(content: channel.packet("stop"), completion: .contentProcessed { _ in conn.cancel() })
            DispatchQueue.main.asyncAfter(deadline: .now() + 0.15) { conn.cancel() }
        }
        finished = true
        active = false
        ready = false
        referenceElevation = nil
        status = message
        timer?.cancel()
        timer = nil
        network = nil
        for j in joiners { j.conn.cancel() }
        joiners = []
        channel = nil
        submit = nil
        video = PanAssembler()
        tags = [:]
        lastNotice = nil
        pictureNote = ""
        _ = hands.goIdle()
        // Stay joinable: the Mac starts the next practice by itself (and waits for FPV or
        // PRACTICE otherwise), so after a moment the link says hello again, with no reopening.
        DispatchQueue.main.asyncAfter(deadline: .now() + 1.5) { [weak self] in self?.rearm() }
    }

    private func rearm() {
        guard finished else { return }
        finished = false
        heard = nil
        linkState = .joining
        status = "Stopped. Start FPV joins the next run."
        rejoin("after Stop")
        startTimer()
        runsEnded += 1
    }
}
