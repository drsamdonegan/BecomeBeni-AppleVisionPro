import BeniCore
import CoreVideo
import Foundation
import Observation
import QuartzCore
import simd

/// BecomeBeni's view, hands and buttons on one side, Beni on the other. BeniDirect holds Beni's session
/// and runs the control loop; this gives it the head, the hands and one press at a time, and says
/// in plain words what Beni is doing.
///
/// Nothing here ends FPV on a timeout: a lost Beni is called again until it answers. Only Stop ends it.
@MainActor @Observable final class FPVLink {
    /// Which side is down, for the line over the picture.
    enum LinkState: Equatable { case idle, joining, connected, reconnecting, paused }

    @ObservationIgnored let beni: BeniDirect
    /// Listen and talk. Never affects driving or the look.
    @ObservationIgnored let voice: FPVVoice
    let actions = FPVActions()
    let recording = FPVRecording()
    /// Both sources of each hand (ARKit contact and Apple's pinch) and the drive they make.
    private(set) var hands = FPVHands()
    @ObservationIgnored private var events = PinchEvents()

    @ObservationIgnored var submit: ((UInt32, CVPixelBuffer) -> Void)?
    @ObservationIgnored var readForward: () -> SIMD3<Double>? = { nil }
    @ObservationIgnored var onClick: ((Bool) -> Void)?       // true: drive engaged, false: released

    var foreground = false
    private(set) var status = ""
    private(set) var linkState = LinkState.idle
    /// Begun, and connected to Beni or calling it.
    private(set) var active = false
    private(set) var joined = false
    /// Begin can be pressed.
    private(set) var ready = false
    /// Stop was pressed: Beni goes to level and its session closes.
    private(set) var finished = false
    private(set) var paused = false
    private(set) var following = false
    private(set) var beniState = BeniPilot.State.looking
    private(set) var beniDetail = ""
    private(set) var angle = 0
    private(set) var pictureNote = ""
    /// Counts Stops, so the immersive view can take its picture down.
    private(set) var runsEnded = 0

    /// Obstacle avoidance, by `BeniWord.soft` and `.standard`.
    static let gearNames = ["Off", "On"]
    private(set) var gear = BeniWord.standard
    var askedGear: Int { beni.choices.gear }
    var fast: Bool { beni.choices.fast }
    /// Why Fast gives nothing this run: "refused" or "fault". Empty: Fast works.
    private(set) var fastOff = ""
    /// Beni's own top-speed setting in m/s, once read.
    private(set) var topSpeed: Double?
    private(set) var lookPaused = false
    private(set) var battery: Int?

    @ObservationIgnored private var timer: Task<Void, Never>?
    @ObservationIgnored private var referenceElevation: Double?
    @ObservationIgnored private var lookYaw = LookYaw()
    @ObservationIgnored private var aims: [UInt32: (up: Int, yaw: Int)] = [:]
    @ObservationIgnored private var lastPicture: Double?
    @ObservationIgnored private var wasConnected = false
    @ObservationIgnored private var wasFollowing = false
    @ObservationIgnored private var poses: UInt64 = 0
    @ObservationIgnored private var lastHandReport = 0.0
    private var now: Double { CACurrentMediaTime() }

    init(beni: BeniDirect, voice: FPVVoice) {
        self.beni = beni
        self.voice = voice
        beni.onPicture = { [weak self] in self?.picture($0) }
        beni.onNews = { [weak self] in self?.news($0) }
        voice.onWant = { [weak self] in self?.beni.choices.voice = $0 }
        voice.onTalk = { [weak self] opus, talk in self?.beni.say(opus, talk: talk) }
    }

    /// How far a full push is (cm) and the speed curve (tenths).
    func setDrive(travel: Int, curve: Int) {
        beni.choices.travelMM = Double(travel) * 10
        beni.choices.curve = Double(curve) / 10
    }

    var driving: Bool { hands.engaged }
    var reconnecting: Bool { linkState == .reconnecting }
    var showingCamera: Bool { active && foreground && !finished }
    /// Beni follows the head and may be driven.
    private var live: Bool { showingCamera && following && !paused && linkState == .connected }

    /// A line for the run log.
    func note(_ text: String) { FPVLog.shared.add("app \(text)") }

    // ---- connection ----------------------------------------------------------------------

    /// Start FPV: call Beni, if not already connected.
    func join() {
        guard !finished, !joined else { return }
        joined = true
        wasConnected = false
        paused = false
        actions.reset()
        recording.reset()
        linkState = .joining
        beni.connect()
        note("start")
        guard timer == nil else { return }
        timer = Task { [weak self] in
            while !Task.isCancelled {
                guard let self, self.joined else { break }
                self.tick()
                try? await Task.sleep(nanoseconds: 25_000_000)
            }
        }
    }

    /// The person's view became active again: the loop starts again from Beni's level pose.
    func resume() {
        guard joined, paused else { return }
        paused = false
        note("resume")
        linkState = .reconnecting              // tick says so when Beni is there
        if active { beni.begin() }
    }

    /// The scene went inactive or to the background: the wheels stop, Beni goes to level, and then
    /// nothing more is sent. FPV is not ended.
    func pause() {
        guard joined, !paused else { return }
        paused = true
        linkState = .paused
        note("pause active \(active ? 1 : 0)")
        if hands.engaged { beni.letGo() }
        idleHands()
        if active { beni.halt() }
        actions.reset()
        recording.reset()
        lastPicture = nil
        voice.pause()
    }

    func begin() {
        guard foreground, ready, !active, let elevation = HeadAngles.elevation(readForward()),
              let heading = HeadAngles.heading(readForward()) else { return }
        referenceElevation = elevation
        lookYaw = LookYaw(zero: heading)
        active = true
        ready = false
        note("begin")
        beni.begin()
    }

    /// Stop: Beni to level, then its session closes.
    func end(reason: String = "user") {
        guard joined, !finished else { return }
        note("end: \(reason)")
        if hands.engaged { beni.letGo() }
        idleHands()
        voice.shutDown()
        actions.reset()
        recording.reset()
        beni.disconnect()
        timer?.cancel()
        timer = nil
        finished = true
        joined = false
        active = false
        ready = false
        paused = false
        following = false
        beniState = .looking
        beniDetail = ""
        fastOff = ""
        lookPaused = false
        battery = nil
        referenceElevation = nil
        lastPicture = nil
        aims = [:]
        submit = nil
        pictureNote = ""
        linkState = .idle
        status = "Stopped. Beni is back to level."
        voice.tick(linked: false, state: .off, detail: "", hearing: false)
        DispatchQueue.main.asyncAfter(deadline: .now() + 1.5) { [weak self] in
            guard let self, self.finished else { return }
            self.finished = false
            self.runsEnded += 1
        }
    }

    func stand() { beni.stand() }
    func sit() { beni.sit() }

    private func set<T: Equatable>(_ path: ReferenceWritableKeyPath<FPVLink, T>, _ value: T) {
        if self[keyPath: path] != value { self[keyPath: path] = value }      // no redraw for nothing
    }

    private func tick() {
        let snap = beni.snapshot, t = now
        if snap.ready { wasConnected = true }
        set(\.linkState, paused ? .paused : snap.ready ? .connected : wasConnected ? .reconnecting : .joining)
        set(\.beniState, snap.state)
        set(\.beniDetail, snap.detail)
        set(\.following, snap.state == .running)
        set(\.gear, snap.gear)
        set(\.fastOff, snap.fastOff)
        set(\.topSpeed, snap.topSpeed)
        set(\.lookPaused, snap.lookPaused)
        set(\.battery, snap.status.battery.map(Int.init))
        let on = snap.ready && following
        defer { wasFollowing = on }
        if wasFollowing && !on {
            idleHands()
            actions.reset()
            recording.reset()
            lastPicture = nil
        }
        if live { updateActions(tracking: tracked) }
        recording.tick(now: t)
        voice.tick(linked: snap.ready && !paused, state: snap.voice, detail: snap.voiceDetail, hearing: snap.hearing)
        if active && following && t - lastHandReport >= 1 {
            lastHandReport = t
            FPVLog.shared.add(FPVHandReport.line(hands, events, now: t))
        }
        let line: String
        if !snap.ready { line = linkLine }
        else if !active { line = tracked || !foreground ? "Connected to Beni. Face forward and choose Begin." : "Waiting for head tracking…" }
        else if following { line = "Look around. Drive: pinch both hands, push away to go, pull back to reverse." }
        else if snap.follow == .center { line = "Hold your head level and straight." }
        else { line = "BecomeBeni" }
        set(\.status, line)
        set(\.ready, foreground && !active && !paused && snap.ready && tracked)
    }

    private var linkLine: String { beni.problem.isEmpty ? beni.snapshot.phase : beni.problem }

    /// What the line over the picture says when something is down.
    var downLine: String? {
        switch linkState {
        case .paused: return "Paused. Beni's wheels are stopped."
        case .joining, .reconnecting: return linkLine
        case .idle: return nil
        case .connected: return beniState == .running || beniDetail.isEmpty ? nil : beniDetail
        }
    }

    // ---- from Beni -------------------------------------------------------------------------

    private func picture(_ picture: BeniDirectEngine.Picture) {
        guard showingCamera else { return }
        aims[picture.id] = (picture.up, picture.yaw)
        if aims.count > 16 { aims = aims.filter { $0.key &+ 16 > picture.id } }
        submit?(picture.id, picture.buffer)
    }

    private func news(_ news: BeniDirectEngine.News) {
        switch news {
        case .actions(let fields): if live { actions.receive(fields, now: now) }
        case .record(let fields): if live { recording.receive(fields, now: now) }
        case .heard(let opus): voice.heard(opus)
        case .speeds: break
        }
    }

    /// Where the camera pointed when this picture was taken, in hundredths of a degree.
    func aim(of id: UInt32) -> (up: Int, yaw: Int)? { aims[id] }

    func noteShown() { lastPicture = now }

    func setPictureNote(_ text: String) { set(\.pictureNote, text) }

    // ---- buttons ---------------------------------------------------------------------------

    var canRecord: Bool { live && recording.enabled }

    func pressRecord() {
        guard canRecord, let command = recording.request(now: now) else { return }
        beni.record(start: command.hasSuffix("start"))
    }

    /// Obstacle avoidance off or on. It changes only with the wheels at zero.
    func askGear(_ g: Int) {
        guard Self.gearNames.indices.contains(g), !driving, !finished else { return }
        beni.choices.gear = g
        note("avoid obstacles \(Self.gearNames[g])")
    }

    func askFast(_ on: Bool) {
        guard !driving, on != fast else { return }
        beni.setFast(on)
        note("top speed \(on ? "fast" : "normal")")
    }

    func raiseTopSpeed() {
        guard !driving else { return }
        beni.raiseTopSpeed()
        note("raise Beni's top speed setting")
    }

    func openMoves() {
        guard live, !driving else { return }
        actions.show()
        if actions.open { idleHands() }
    }

    private func updateActions(tracking: Bool) {
        let t = now
        actions.tick(now: t, live: live && tracking, picture: lastPicture.map { t - $0 < 0.5 } ?? false, driving: driving)
    }

    // ---- hands ---------------------------------------------------------------------------

    /// ARKit: one hand's palm position and thumb-to-index gap, or nil when not tracked.
    func handReading(_ side: FPVHands.Side, position: SIMD3<Float>?, gap: Float?) {
        hands.reading(side, position: position, gap: gap, now: now)
    }

    /// Apple's pinch: the gesture's events now (empty when it ends or is cancelled).
    func pinchEvents(_ seen: [PinchEvents.Seen]) {
        let on = events.update(seen)
        var left = on.contains(0), right = on.contains(1)
        if on.contains(2) {                       // no chirality: the hand nearer a pinch
            if hands.closerHand(now) == .left { left = true } else { right = true }
        }
        hands.system(.left, left)
        hands.system(.right, right)
    }

    /// Every scene frame: contact timing, engage and release, then the head pose and the hands'
    /// pushes for Beni.
    func handTick() {
        let t = now
        if live && !actions.open && !actions.busy {
            hands.goLive(t)
        } else if hands.live != nil {
            idleHands()
        }
        let forward = readForward().map { SIMD3<Float>(Float($0.x), Float($0.y), Float($0.z)) }
        if let event = hands.tick(t, forward: forward) { act(event) }
        sendPose()
    }

    private func act(_ event: FPVHands.Event) {
        switch event {
        case .engaged:
            onClick?(true)
        case .released(let drop):
            beni.letGo()
            FPVLog.shared.add(FPVHandReport.drop(drop))
            onClick?(false)
        }
    }

    private func idleHands() {
        if let event = hands.goIdle() { act(event) }
    }

    private var tracked: Bool { HeadAngles.elevation(readForward()) != nil }

    /// Head, hands and at most one press for the control loop, stamped now. Nothing while paused or
    /// not tracked: the loop then stops the wheels at once and holds the look.
    private func sendPose() {
        guard active, foreground, !paused, !finished, let zero = referenceElevation,
              let elevation = HeadAngles.elevation(readForward()),
              let pitch = HeadAngles.pitch(elevation, from: zero) else {
            if actions.open || actions.waiting { updateActions(tracking: false) }
            return
        }
        set(\.angle, pitch)
        let t = now, yaw = lookYaw.update(HeadAngles.heading(readForward()))
        var push: (left: Int, right: Int)?
        poses += 1
        if following {
            updateActions(tracking: true)
            if let answer = actions.answer(index: poses, now: t) {
                switch answer {
                case .hold: return
                case .menu: beni.pose(at: t, pitchTenths: 0, yawTenths: 0, push: nil, ask: .init(index: poses, action: nil))
                case .press(.horn):
                    beni.pose(at: t, pitchTenths: pitch, yawTenths: yaw, push: nil, ask: .init(index: poses, action: .horn))
                case .press(let move):
                    beni.pose(at: t, pitchTenths: 0, yawTenths: 0, push: nil, ask: .init(index: poses, action: move))
                }
                return
            }
            if hands.engaged && !actions.busy { push = (left: hands.mm[0], right: hands.mm[1]) }
        }
        beni.pose(at: t, pitchTenths: pitch, yawTenths: yaw, push: push, ask: nil)
    }
}
