import BeniCore
import CoreVideo
import Foundation
import Network
import Security

// BecomeBeni's link to Beni: the headset holds Beni's owner session itself, shows its camera, runs the
// control loop (BeniCore's BeniPilot) and carries the horn, recording and voice beside it.
//
// The engine sends nothing that moves Beni until the pilot is told to begin, stand or sit. Nothing
// else can stop Beni if visionOS suspends the app, so every pause, Stop and trip to the background
// brings the wheels to zero and Beni to level first, inside a background task. What Beni does if
// the headset vanishes without that (battery, Wi-Fi) has not been measured (the SILENCE test
// has not been run on a real Beni).
//
// One queue owns the socket and the loop. Pictures are decoded, sound is decoded and cleaned, and
// the log is written on queues of their own: none of them can hold up a heartbeat.

/// The owner identity on the headset. The installer on the paired Mac leaves pair.json in the app container
/// (Library/beni-owner-v1.json); the app moves it into the Keychain and deletes the file.
enum BeniOwnerStore {
    static let service = (Bundle.main.bundleIdentifier ?? "becomebeni") + ".beni-owner"
    static let account = "owner-v1"
    static let droppedName = "beni-owner-v1.json"

    static func load() -> BeniOwnerIdentity? {
        importDroppedFile()
        var query = base
        query[kSecReturnData as String] = true
        query[kSecMatchLimit as String] = kSecMatchLimitOne
        var item: CFTypeRef?
        guard SecItemCopyMatching(query as CFDictionary, &item) == errSecSuccess, let data = item as? Data else { return nil }
        return try? BeniOwnerIdentity(json: data)
    }

    private static var base: [String: Any] {
        [kSecClass as String: kSecClassGenericPassword, kSecAttrService as String: service,
         kSecAttrAccount as String: account]
    }

    /// Moves a pairing the installer left in Library into the Keychain (this device only, after first
    /// unlock), then deletes the file. A bad file is deleted too and changes nothing.
    @discardableResult
    static func importDroppedFile() -> Bool {
        guard let library = FileManager.default.urls(for: .libraryDirectory, in: .userDomainMask).first else { return false }
        let file = library.appendingPathComponent(droppedName)
        guard let data = try? Data(contentsOf: file) else { return false }
        defer { try? FileManager.default.removeItem(at: file) }
        guard let identity = try? BeniOwnerIdentity(json: data) else { return false }
        SecItemDelete(base as CFDictionary)
        var add = base
        add[kSecValueData as String] = identity.json
        add[kSecAttrAccessible as String] = kSecAttrAccessibleAfterFirstUnlockThisDeviceOnly
        return SecItemAdd(add as CFDictionary, nil) == errSecSuccess
    }
}

/// Owns the socket, the session, the control loop and everything that shares Beni's link, on one
/// serial queue. The UI sees `publish` (what is so now) and `tell` (what just happened).
final class BeniDirectEngine: @unchecked Sendable {
    struct Snapshot: Sendable {
        var phase = "Not connected"
        var ready = false
        var status = BeniStatus()
        var pictures = 0
        var keyPictures = 0
        var decoded = 0
        var picturesPerSecond = 0.0
        var lastAckGapMs = 0.0
        var datagrams = 0
        var joins = 0
        // the control loop
        var state = BeniPilot.State.looking
        var detail = ""
        var follow: BeniFollow.Phase?
        var hold = ""
        var wheels = SIMD2<Int>(0, 0)
        var words = 0
        var gear = BeniWord.standard
        var fastOff = ""
        var topSpeed: Double?                    // Beni's own setting, m/s, once read
        var lookPaused = false
        // the voice link
        var voice = BeniVoice.State.off
        var voiceDetail = ""
        var hearing = false
    }

    /// Answers and events, in the order they happened.
    enum News: Sendable {
        case actions([String])                  // as FPVActions reads them
        case record([String])                   // as FPVRecording reads them
        case heard(Data)                        // one Opus packet from Beni's microphone
        case speeds(BeniSpeedStore)             // measured while driving, to be kept
    }

    /// What the person chose, kept from one connection to the next.
    struct Choices: Sendable {
        var travelMM = 250.0
        var curve = 2.0
        var gear = BeniWord.standard
        var fast = true
        var voice = BeniVoice.Want()
        var speeds = BeniSpeedStore()
    }

    /// One camera picture, with where the camera pointed when it was taken (hundredths of a degree).
    struct Picture: @unchecked Sendable {
        let id: UInt32
        let buffer: CVPixelBuffer
        let up: Int
        let yaw: Int
    }

    static let port: UInt16 = 9007
    private static let goodbye = 0.15
    private let queue = DispatchQueue(label: "beni.direct", qos: .userInteractive)
    private let decodeQueue = DispatchQueue(label: "beni.direct.decode", qos: .userInteractive)
    private let decoder = HEVCDecoder()
    private let meter = BeniShiftMeter()          // on decodeQueue only
    private let identity: BeniOwnerIdentity
    private let host: String
    private let publish: @Sendable (Snapshot) -> Void
    private let tell: @Sendable (News) -> Void
    private let show: @Sendable (Picture) -> Void
    private var pilot = BeniPilot()
    private var gear = BeniWord.standard
    private var voice = BeniVoice()
    private var horn = BeniHorn()
    private var recorder = BeniRecorder()
    private var topSpeed = BeniTopSpeed()
    private var savedSpeeds = BeniSpeedStore()
    private var told: UInt64 = 0
    private var lastSecond = 0.0
    private var leaving: (@Sendable () -> Void)?
    private var leaveBy = 0.0
    private var pictureID: UInt32 = 0
    private var pending = 0                     // pictures waiting for the decoder
    private var waitForKey = false
    private var keyAskedAt = -10.0
    private var pictureAt: Double?
    private var connection: NWConnection?
    private var session: BeniLinkSession?
    private var timer: DispatchSourceTimer?
    private var frames = BeniVideoFrames()
    private var snap = Snapshot()
    private var wanted = false
    private var openedAt = 0.0
    private var readyAt: Double?
    private var lastReceive = 0.0
    private var retryAt: Double?
    private var lastPublish = 0.0
    private var rateWindow: [Double] = []
    // starting the camera, in order: status query, live video if nothing arrives, key pictures
    private var queryAt: Double?
    private var startSeq: UInt32?
    private var startAt: Double?
    private var videoStatus: UInt64?
    private var stopOwed = false
    private var refreshes = 0
    private var lastRefresh = -10.0
    private var videoSegments = 0

    init(identity: BeniOwnerIdentity, host: String, choices: Choices, publish: @escaping @Sendable (Snapshot) -> Void,
         tell: @escaping @Sendable (News) -> Void, show: @escaping @Sendable (Picture) -> Void) {
        self.identity = identity
        self.host = host
        self.publish = publish
        self.tell = tell
        self.show = show
        pilot.speeds = choices.speeds
        savedSpeeds = choices.speeds
        take(choices)
    }

    private func take(_ c: Choices) {
        pilot.travelMM = c.travelMM
        pilot.curve = c.curve
        pilot.fast = c.fast
        gear = c.gear                            // taken up as soon as the wheels are at zero
        voice.want = c.voice
    }

    private func log(_ line: String) { FPVLog.shared.add(line) }

    // ---- control, from the main actor ------------------------------------------------------

    func begin() { queue.async { self.pilot.begin() } }
    /// Wheels to zero and Beni to level, the session stays open.
    func halt() { queue.async { self.pilot.finish(self.now) } }
    func stand() { queue.async { if self.snap.ready { self.pilot.stand(self.now) } } }
    func sit() { queue.async { if self.snap.ready { self.pilot.sit(self.now) } } }
    func raiseTopSpeed() { queue.async { self.topSpeed.raise() } }
    func letGo() { queue.async { self.pilot.letGo() } }
    /// Settings, gear, top speed and voice. The measured speeds are the engine's own by now.
    func choose(_ c: Choices) { queue.async { self.take(c) } }
    func pose(at: Double, pitchTenths: Int, yawTenths: Int, push: (left: Int, right: Int)?, ask: BeniMoves.Ask?) {
        queue.async {
            self.pilot.pose(at: at, pitchTenths: pitchTenths, yawTenths: yawTenths, push: push, ask: ask, now: self.now)
        }
    }
    /// One packet from the headset's microphone.
    func say(_ opus: Data, talk: UInt64) { queue.async { self.voice.say([UInt8](opus), talk: talk, self.now) } }
    /// One recording request, only while following and only from a state Beni's camera confirmed.
    func record(start: Bool) {
        queue.async { [self] in
            guard let s = session, pilot.state == .running else { return }
            let sent = recorder.request(start: start, now, s)
            log("recording \(start ? "start" : "stop") \(sent ? "asked" : "not possible now")")
        }
    }

    private var now: Double { Double(DispatchTime.now().uptimeNanoseconds) / 1e9 }

    func start() {
        queue.async { [self] in
            guard timer == nil else { return }
            FPVLog.shared.begin()
            wanted = true
            open()
            // 5 ms and strict: the drive word goes out every 20 ms
            let t = DispatchSource.makeTimerSource(flags: .strict, queue: queue)
            t.schedule(deadline: .now(), repeating: .milliseconds(5), leeway: .milliseconds(1))
            t.setEventHandler { [weak self] in self?.tick() }
            t.resume()
            timer = t
        }
    }

    /// Level Beni (or fold it, if a stand is under way), then let go of the session.
    func stop(done: @escaping @Sendable () -> Void) {
        queue.async { [self] in
            pilot.finish(now)
            leaving = done
            leaveBy = now + 7
            if timer == nil { left() }
        }
    }

    private func left() {
        wanted = false
        timer?.cancel()
        timer = nil
        close(reason: "Disconnected")
        if let leaving { queue.asyncAfter(deadline: .now() + Self.goodbye, execute: leaving) }
        leaving = nil
    }

    private func open() {
        let parameters = NWParameters.udp
        parameters.serviceClass = .interactiveVideo
        #if os(visionOS) && !targetEnvironment(simulator)
        parameters.requiredInterfaceType = .wifi      // Beni's hotspot has no internet: never look elsewhere
        #endif
        let c = NWConnection(host: NWEndpoint.Host(host), port: NWEndpoint.Port(rawValue: Self.port)!, using: parameters)
        connection = c
        frames = BeniVideoFrames()
        let s = BeniLinkSession(identity: identity, send: { [weak c] bytes in
            c?.send(content: Data(bytes), completion: .idempotent)
        }, clock: { [unowned self] in self.now })
        s.onPlain = { [unowned self] topic, plain in
            if snap.status.update(topic: topic, plain: plain, at: now) { pilot.observe(snap.status) }
            recorder.observe(topic: topic, plain: plain, at: now)
        }
        s.ucp.onMedia = { [unowned self] sub, body, flags in media(sub, body, flags) }
        session = s
        openedAt = now
        readyAt = nil
        lastReceive = now
        queryAt = nil; startSeq = nil; startAt = nil; videoStatus = nil; stopOwed = false
        refreshes = 0; videoSegments = 0
        waitForKey = true
        horn = BeniHorn()
        recorder = BeniRecorder()
        if !topSpeed.isDone { topSpeed = BeniTopSpeed() }
        snap.status = BeniStatus()
        snap.ready = false
        snap.joins += 1
        snap.phase = "Calling Beni at \(host)…"
        c.stateUpdateHandler = { [weak self, weak c] state in
            guard let self, let c, self.connection === c else { return }      // runs on the queue
            if case .ready = state { self.session?.start() }
            if case let .failed(error) = state { self.lost("Network: \(error)") }
            if case let .waiting(error) = state, Self.denied(error) { self.refused = true }
        }
        c.start(queue: queue)
        receive(on: c)
    }

    /// The system's "no local network for this app" answers.
    private static func denied(_ error: NWError) -> Bool {
        switch error {
        case .dns(let code): return code == -65570 || code == -65555   // PolicyDenied, NoAuth
        case .posix(let code): return code == .EPERM || code == .EACCES
        default: return false
        }
    }
    private var refused = false

    private func receive(on c: NWConnection) {
        c.receiveMessage { [weak self] data, _, _, error in
            guard let self, self.connection === c else { return }
            if let data, !data.isEmpty {
                self.lastReceive = self.now
                self.snap.datagrams += 1
                self.session?.receive(Array(data))
            }
            if error == nil { self.receive(on: c) }
        }
    }

    private func media(_ sub: Int, _ body: [UInt8], _ flags: UInt8) {
        guard session?.isReady == true else { return }
        if sub == UCP.subAudio {
            if let opus = voice.media(body, flags: flags, now) { tell(.heard(Data(opus))) }
            return
        }
        guard sub == UCP.subVideo else { return }
        videoSegments += 1
        guard let unit = frames.push(body, flags: flags, at: now) else { return }
        snap.pictures += 1
        if unit.keyframe { snap.keyPictures += 1 }
        rateWindow.append(now)
        // Every picture is decoded, in order (each builds on the one before). If the decoder falls
        // behind or fails, start again at the next key picture.
        if unit.keyframe { waitForKey = false } else if waitForKey { return askForKey() }
        guard pending < 12 else { waitForKey = true; return askForKey() }
        pending += 1
        let data = Data(unit.data), arrived = now
        decodeQueue.async { [weak self] in
            guard let self else { return }
            let buffer = try? self.decoder.decode(accessUnit: data)
            if buffer == nil { self.decoder.invalidate() }
            let shift = buffer.flatMap { self.meter?.measure($0) }
            if buffer == nil { self.meter?.reset() }
            let picture = buffer.map(Decoded.init)
            self.queue.async { self.decoded(picture, shift, arrived) }
        }
    }

    private struct Decoded: @unchecked Sendable { let buffer: CVPixelBuffer }

    private func decoded(_ picture: Decoded?, _ shift: BeniShift?, _ arrived: Double) {
        pending -= 1
        guard let picture else { waitForKey = true; return askForKey() }
        guard snap.ready else { return }
        snap.decoded += 1
        pictureAt = now
        pictureID &+= 1
        pilot.picture(arrived, shift: shift)
        let camera = pilot.camera(at: arrived)
        show(Picture(id: pictureID, buffer: picture.buffer, up: camera.up, yaw: camera.yaw))
    }

    private func askForKey() {
        guard now - keyAskedAt >= 0.5, let s = session, s.isReady else { return }
        keyAskedAt = now
        _ = try? s.request(BeniVideoRequests.keyPicturePath, data: BeniVideoRequests.keyPictureData,
                           topic: BeniVideoRequests.keyPictureTopic)
    }

    private func tick() {
        guard wanted else { return }
        let t = now
        if leaving != nil && (pilot.quiet || t >= leaveBy) { return left() }
        if let retryAt {
            if t >= retryAt { self.retryAt = nil; open() }
            return
        }
        guard let s = session else { return }
        s.tick()
        if s.isReady {
            if readyAt == nil {
                readyAt = t
                snap.ready = true
                snap.phase = "Connected to Beni"
                refused = false
                log("connected to Beni")
            }
            camera(t, s)
            if pilot.baseGear != gear { pilot.choose(gear: gear, t) }
            if let word = pilot.tick(t, pictureAt: pictureAt, held: s.ucp.heldCount > 0) { s.sendHeartbeat(word) }
            beside(t, s)
        } else if readyAt != nil {
            return lost(s.state == .closed ? "Beni closed the session" : "Beni left the session")
        } else if t - openedAt > 8 {
            return lost(refused
                ? "Local Network is off for BecomeBeni: Settings → Privacy & Security → Local Network."
                : "Beni did not answer. Join Beni's Wi-Fi and close Pilot: Beni takes one owner at a time.")
        }
        if readyAt != nil && t - lastReceive > 3 { return lost("Nothing from Beni for 3 s") }
        rateWindow.removeAll { t - $0 > 1 }
        snap.picturesPerSecond = Double(rateWindow.count)
        let was = snap
        notePilot()
        if was.state != snap.state || was.detail != snap.detail {
            log("beni \(snap.state.rawValue)\(snap.detail.isEmpty ? "" : ": \(snap.detail)")")
        }
        if t - lastPublish >= 0.25 || was.state != snap.state || was.detail != snap.detail || was.follow != snap.follow
            || was.voice != snap.voice || was.gear != snap.gear {
            lastPublish = t
            if snap.ready, let s = session { slowly(t, s) }
            publish(snap)
        }
    }

    /// After the heartbeat: the pilot's answers, the horn and the voice. None can fail the loop.
    private func beside(_ t: Double, _ s: BeniLinkSession) {
        for event in pilot.takeEvents() {
            switch event {
            case .status(let status):
                told += 1
                tell(.actions(["actions", "\(told)", status.rawValue]))
            case .reply(let index, let action, let why):
                tell(.actions(["action", "\(index)", action.rawValue, why?.rawValue ?? "requested"]))
                log("\(action.rawValue) \(why.map { "refused: \($0.rawValue)" } ?? "accepted")")
            case .horn(let index):
                let sent = horn.play(s)
                tell(.actions(["action", "\(index)", FPVAction.horn.rawValue, sent ? "requested" : "unavailable"]))
                log("horn \(sent ? "asked" : "could not be sent")")
            case .note(let text):
                log(text)
            }
        }
        if let line = horn.answer(s) { log(line) }
        voice.update(t, s)
        voice.takeLines().forEach(log)
    }

    /// Four times a second: recording, Beni's own top-speed setting, measured speeds, the log.
    private func slowly(_ t: Double, _ s: BeniLinkSession) {
        let (state, seconds) = recorder.update(t, s)
        if pilot.state == .running {
            told += 1
            tell(.record(["record", "\(told)", state.rawValue, "\(seconds)"]))
        } else {
            recorder.interrupt(s)
        }
        if pilot.wanted && !topSpeed.isDone {
            topSpeed.step(t, atRest: pilot.atRest, s)
            if let cap = topSpeed.cap, pilot.cap != cap { pilot.cap = cap }
            topSpeed.takeLines().forEach(log)
        }
        if pilot.speeds != savedSpeeds {
            savedSpeeds = pilot.speeds
            tell(.speeds(savedSpeeds))
            log("speeds: \(savedSpeeds.summary)")
        }
        if t - lastSecond >= 1 {
            lastSecond = t
            log("\(snap.state.rawValue) · \(snap.status.summary) · wheels \(snap.wheels.x) \(snap.wheels.y)"
                + "\(snap.hold.isEmpty ? "" : " (\(snap.hold))") · gear \(pilot.follow?.gear ?? snap.gear)"
                + " (Beni \(snap.status.speedGear.map(String.init) ?? "?"), avoidance \(snap.status.avoidanceFlags.map(String.init) ?? "?"))"
                + " · \(Int(snap.picturesPerSecond)) pictures/s, \(snap.decoded) shown · words \(snap.words)"
                + " · voice \(voice.state.rawValue) heard \(voice.heard) said \(voice.played) late \(voice.droppedOld)"
                + " · SD \(state.rawValue)")
        }
    }

    private func notePilot() {
        snap.state = pilot.state
        snap.detail = pilot.detail
        snap.follow = pilot.follow?.phase
        snap.hold = pilot.follow?.hold ?? ""
        snap.wheels = SIMD2(pilot.follow?.wheels.throttle ?? 0, pilot.follow?.wheels.turn ?? 0)
        snap.words = pilot.wordsSent
        snap.gear = pilot.baseGear
        snap.fastOff = pilot.fastOff
        snap.topSpeed = topSpeed.cap
        snap.lookPaused = pilot.lookPaused(now)
        snap.voice = voice.state
        snap.voiceDetail = voice.detail
        snap.hearing = voice.hearing(now)
    }

    /// As Beni's own app starts the camera: let an automatic stream arrive for 1.2 s, else ask for live
    /// video; once video runs (or 1.5 s after asking), up to three key-picture requests.
    private func camera(_ t: Double, _ s: BeniLinkSession) {
        guard let ready = readyAt else { return }
        if queryAt == nil {
            queryAt = t
            _ = try? s.request(BeniVideoRequests.statusPath, data: BeniVideoRequests.statusData)
            return
        }
        if videoStatus == nil, let reply = s.responses.values.first(where: { $0.topic == "device/cmd/vt/status_rsp" }),
           let parsed = try? Protobuf.parseMessage(reply.plain) {
            videoStatus = parsed.data[1]?.sint.map { UInt64(max(0, $0)) } ?? 0
        }
        if startSeq == nil && videoSegments == 0 && t - ready >= 1.2 {
            startSeq = try? s.request(BeniVideoRequests.setModePath, data: BeniVideoRequests.setModeData(on: true))
            startAt = t
            stopOwed = videoStatus != 1
        }
        let active = videoSegments > 0 || (startAt.map { t - $0 >= 1.5 } ?? false)
        if active && snap.keyPictures == 0 && refreshes < 3 && t - lastRefresh >= 1.5 {
            _ = try? s.request(BeniVideoRequests.keyPicturePath, data: BeniVideoRequests.keyPictureData,
                               topic: BeniVideoRequests.keyPictureTopic)
            refreshes += 1
            lastRefresh = t
        }
    }

    private func lost(_ reason: String) {
        close(reason: reason)
        guard wanted, leaving == nil else { return }
        retryAt = now + 2
        snap.phase = reason + " Trying again…"
        publish(snap)
    }

    private func close(reason: String) {
        log("link: \(reason)")
        voice.detach(session)
        voice.takeLines().forEach(log)
        if let s = session {
            recorder.interrupt(s)
            if stopOwed && s.isReady {
                _ = try? s.request(BeniVideoRequests.setModePath, data: BeniVideoRequests.setModeData(on: false))
            }
            s.close()
        }
        session = nil
        // the goodbye must be on its way before the socket goes, or Beni keeps this session's place
        if let old = connection { queue.asyncAfter(deadline: .now() + Self.goodbye) { old.cancel() } }
        connection = nil
        pilot.linkLost()
        if pilot.speeds != savedSpeeds {
            savedSpeeds = pilot.speeds
            tell(.speeds(savedSpeeds))
        }
        pictureAt = nil
        notePilot()
        decodeQueue.async { [decoder] in decoder.invalidate() }
        snap.ready = false
        snap.phase = reason
        publish(snap)
    }
}
