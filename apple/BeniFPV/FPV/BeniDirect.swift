import BeniCore
import CoreVideo
import Foundation
import Network
import Observation
import Security
import SwiftUI
import VideoToolbox

// BecomeBeni without the Mac, stages 1 and 2: the headset holds Beni's owner session itself and
// shows Beni's camera and status. READ-ONLY: this path never sends a drive word (heartbeat),
// stand, sit or any move. Its only requests are the Mac camera path's own three (video status,
// live video on/off, a key picture). Driving waits for the SILENCE test (plan stage 0) and its own
// gate, because with the headset connected directly nothing else can stop Beni if the app is
// suspended.

/// The owner identity on the headset. The Mac's installer leaves pair.json in the app container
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

    /// Moves a pairing the Mac left in Library into the Keychain (this device only, after first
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

/// Owns the socket, the session and the camera on one serial queue. Everything the UI sees is
/// published through `publish` on the main actor.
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
    }

    static let port: UInt16 = 9007
    private let queue = DispatchQueue(label: "beni.direct", qos: .userInteractive)
    private let decodeQueue = DispatchQueue(label: "beni.direct.decode", qos: .userInteractive)
    private let decoder = HEVCDecoder()
    private let identity: BeniOwnerIdentity
    private let host: String
    private let publish: @Sendable (Snapshot, CGImage?) -> Void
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
    private var decoding = false
    private var lastPublish = 0.0
    private var lastImageAt = 0.0
    private var rateWindow: [Double] = []
    // the Mac's PreviewStartup, in order: status query, live video if nothing arrives, key pictures
    private var queryAt: Double?
    private var startSeq: UInt32?
    private var startAt: Double?
    private var videoStatus: UInt64?
    private var stopOwed = false
    private var refreshes = 0
    private var lastRefresh = -10.0
    private var videoSegments = 0

    init(identity: BeniOwnerIdentity, host: String, publish: @escaping @Sendable (Snapshot, CGImage?) -> Void) {
        self.identity = identity
        self.host = host
        self.publish = publish
    }

    private var now: Double { Double(DispatchTime.now().uptimeNanoseconds) / 1e9 }

    func start() {
        queue.async { [self] in
            wanted = true
            open()
            let t = DispatchSource.makeTimerSource(queue: queue)
            t.schedule(deadline: .now(), repeating: .milliseconds(10), leeway: .milliseconds(2))
            t.setEventHandler { [weak self] in self?.tick() }
            t.resume()
            timer = t
        }
    }

    func stop() {
        queue.async { [self] in
            wanted = false
            timer?.cancel()
            timer = nil
            close(reason: "Disconnected")
        }
    }

    private func open() {
        let parameters = NWParameters.udp
        parameters.serviceClass = .interactiveVideo
        let c = NWConnection(host: NWEndpoint.Host(host), port: NWEndpoint.Port(rawValue: Self.port)!, using: parameters)
        connection = c
        frames = BeniVideoFrames()
        let s = BeniLinkSession(identity: identity, send: { [weak c] bytes in
            c?.send(content: Data(bytes), completion: .idempotent)
        }, clock: { [unowned self] in self.now })
        s.onPlain = { [unowned self] topic, plain in
            _ = snap.status.update(topic: topic, plain: plain, at: now)
        }
        s.ucp.onMedia = { [unowned self] sub, body, flags in media(sub, body, flags) }
        session = s
        openedAt = now
        readyAt = nil
        lastReceive = now
        queryAt = nil; startSeq = nil; startAt = nil; videoStatus = nil; stopOwed = false
        refreshes = 0; videoSegments = 0
        snap.ready = false
        snap.joins += 1
        snap.phase = "Calling Beni at \(host)…"
        c.stateUpdateHandler = { [weak self] state in
            guard let self else { return }
            if case .ready = state { self.queue.async { self.session?.start() } }
            if case let .failed(error) = state { self.queue.async { self.lost("Network: \(error)") } }
        }
        c.start(queue: queue)
        receive(on: c)
    }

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
        guard sub == UCP.subVideo, session?.isReady == true else { return }
        videoSegments += 1
        guard let unit = frames.push(body, flags: flags, at: now) else { return }
        snap.pictures += 1
        if unit.keyframe { snap.keyPictures += 1 }
        rateWindow.append(now)
        // Newest picture only: a picture still decoding means this one is skipped (and the next
        // one may need a key picture, which the decoder copes with by waiting).
        guard !decoding else { return }
        decoding = true
        let data = Data(unit.data)
        decodeQueue.async { [weak self] in
            guard let self else { return }
            var image: CGImage?
            if let buffer = try? self.decoder.decode(accessUnit: data) {
                var cg: CGImage?
                VTCreateCGImageFromCVPixelBuffer(buffer, options: nil, imageOut: &cg)
                image = cg
            } else {
                self.decoder.invalidate()
            }
            self.queue.async {
                self.decoding = false
                if image != nil { self.snap.decoded += 1 }
                let t = self.now
                if let image, t - self.lastImageAt >= 1.0 / 30 {
                    self.lastImageAt = t
                    self.publish(self.snap, image)
                }
            }
        }
    }

    private func tick() {
        guard wanted, let s = session else { return }
        let t = now
        if let retryAt {
            if t >= retryAt { self.retryAt = nil; open() }
            return
        }
        s.tick()
        if s.isReady {
            if readyAt == nil {
                readyAt = t
                snap.ready = true
                snap.phase = "Connected to Beni directly"
            }
            camera(t, s)
        } else if readyAt != nil {
            return lost(s.state == .closed ? "Beni closed the session" : "Beni left the session")
        } else if t - openedAt > 8 {
            return lost("Beni did not answer. Close Pilot and the Mac's BecomeBeni window: Beni takes one owner at a time.")
        }
        if readyAt != nil && t - lastReceive > 3 { return lost("Nothing from Beni for 3 s") }
        rateWindow.removeAll { t - $0 > 1 }
        snap.picturesPerSecond = Double(rateWindow.count)
        if t - lastPublish >= 0.25 {
            lastPublish = t
            publish(snap, nil)
        }
    }

    /// The Mac's PreviewStartup: let an automatic stream arrive for 1.2 s, else ask for live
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
        guard wanted else { return }
        retryAt = now + 2
        snap.phase = reason + " Trying again…"
        publish(snap, nil)
    }

    private func close(reason: String) {
        if let s = session {
            if stopOwed && s.isReady {
                _ = try? s.request(BeniVideoRequests.setModePath, data: BeniVideoRequests.setModeData(on: false))
            }
            s.close()
        }
        session = nil
        connection?.cancel()
        connection = nil
        decodeQueue.async { [decoder] in decoder.invalidate() }
        snap.ready = false
        snap.phase = reason
        publish(snap, nil)
    }
}

@MainActor @Observable final class BeniDirect {
    static let hotspot = "192.168.7.1"
    private(set) var snapshot = BeniDirectEngine.Snapshot()
    private(set) var image: CGImage?
    private(set) var running = false
    private(set) var problem = ""
    var host = UserDefaults.standard.string(forKey: "beniDirectHost") ?? BeniDirect.hotspot {
        didSet { UserDefaults.standard.set(host, forKey: "beniDirectHost") }
    }
    @ObservationIgnored private var engine: BeniDirectEngine?

    var hasOwner: Bool { BeniOwnerStore.load() != nil }

    func connect() {
        disconnect()
        guard let identity = BeniOwnerStore.load() else {
            problem = "This headset has no Beni pairing yet. Install BecomeBeni from the Mac once: it copies the pairing."
            return
        }
        problem = ""
        let address = host.trimmingCharacters(in: .whitespaces)
        let e = BeniDirectEngine(identity: identity, host: address.isEmpty ? Self.hotspot : address) { [weak self] snap, image in
            Task { @MainActor in
                guard let self else { return }
                self.snapshot = snap
                if let image { self.image = image }
            }
        }
        engine = e
        running = true
        e.start()
    }

    func disconnect() {
        engine?.stop()
        engine = nil
        running = false
    }
}

/// The direct window: Beni's camera, its status, and Connect / Disconnect. Nothing here moves Beni.
struct BeniDirectView: View {
    @Environment(BeniDirect.self) private var direct
    @Environment(\.scenePhase) private var phase

    var body: some View {
        @Bindable var d = direct
        VStack(alignment: .leading, spacing: 12) {
            HStack {
                Label("BENI DIRECT", systemImage: "antenna.radiowaves.left.and.right")
                    .font(.title.bold()).foregroundStyle(Brand.accent)
                Text("no Mac · look only").font(.callout.bold())
                    .padding(.horizontal, 8).padding(.vertical, 3).background(.blue.opacity(0.35), in: Capsule())
            }
            ZStack {
                Rectangle().fill(.black.opacity(0.6))
                if let image = direct.image {
                    Image(decorative: image, scale: 1).resizable().aspectRatio(contentMode: .fit)
                } else {
                    Text(direct.running ? "Waiting for Beni's camera…" : "Not connected").foregroundStyle(.secondary)
                }
            }.aspectRatio(4.0 / 3.0, contentMode: .fit).clipShape(RoundedRectangle(cornerRadius: 16))
            Text(direct.snapshot.phase).font(.callout.bold())
                .foregroundStyle(direct.snapshot.ready ? .mint : .yellow)
            if direct.snapshot.ready {
                Text(direct.snapshot.status.summary).font(.callout)
                Text("\(Int(direct.snapshot.picturesPerSecond)) pictures/s · \(direct.snapshot.pictures) received · "
                     + "\(direct.snapshot.decoded) shown · joins \(direct.snapshot.joins)")
                    .font(.caption).foregroundStyle(.secondary)
            }
            if !direct.problem.isEmpty { Text(direct.problem).foregroundStyle(.orange).font(.callout) }
            HStack {
                TextField("Beni address", text: $d.host).textFieldStyle(.roundedBorder).autocorrectionDisabled()
                    .frame(maxWidth: 220)
                Button("Hotspot") { d.host = BeniDirect.hotspot }.buttonStyle(.bordered)
                Spacer()
                if direct.running {
                    Button("Disconnect") { direct.disconnect() }.buttonStyle(.bordered)
                } else {
                    Button("Connect to Beni") { direct.connect() }.buttonStyle(.borderedProminent).tint(Brand.accent)
                }
            }
            Text("Join this headset to Beni's Wi-Fi (or the Wi-Fi Beni is on). Close Pilot and the Mac's BecomeBeni "
                 + "window first: Beni takes one owner at a time. Driving stays on the Mac until Beni passes the silence test.")
                .font(.caption).foregroundStyle(.secondary)
        }
        .padding(24)
        .onChange(of: phase) { _, now in
            if now == .background { direct.disconnect() }   // suspended: let go of Beni cleanly
        }
        .onDisappear { direct.disconnect() }
    }
}
