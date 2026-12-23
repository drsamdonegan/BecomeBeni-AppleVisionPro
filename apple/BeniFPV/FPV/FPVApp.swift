import BeniCore
import QuartzCore
import RealityKit
import SwiftUI

enum Brand {
    static let name = "BecomeBeni", hud = "BECOMEBENI", symbol = "visionpro"
    static let accent = Color.orange
}

@MainActor @Observable final class Setup {
    var last = ""
    var session = UUID()
    /// One link for the app's life: closing and reopening the immersive view keeps it joined.
    let link: FPVLink
    let voice = FPVVoice()
    let beni = BeniDirect()

    init() {
        BeniOwnerStore.importDroppedFile()         // the pairing the installer left, if any
        link = FPVLink(beni: beni, voice: voice)
        push()
    }
    var inSpace = false
    /// The controls window (a real visionOS window, with Apple's bar to move it) is open.
    var controlsOpen = false
    /// Set by the immersive view while it is open: Begin (and place the picture) and Stop.
    @ObservationIgnored var beginInSpace: (() -> Void)?
    @ObservationIgnored var stopInSpace: (() -> Void)?
    /// Settings, kept on the headset: travel cm (5–60), curve tenths (10–40), room dim
    /// (0 off, 1 semi-dark, 2 dark).
    var travel = Setup.migrated("travel", 25) {
        didSet { UserDefaults.standard.set(travel, forKey: "travel"); push() }
    }
    var curve = Setup.migrated("curve", 20) {
        didSet { UserDefaults.standard.set(curve, forKey: "curve"); push() }
    }
    var dim = Setup.dimmed(UserDefaults.standard.object(forKey: "dim") as? Int) {
        didSet { UserDefaults.standard.set(dim, forKey: "dim") }
    }

    /// Older versions saved -1 for "as the Mac says", which was semi-dark.
    static func dimmed(_ saved: Int?) -> Int { saved.map { (0...2).contains($0) ? $0 : 1 } ?? 1 }

    func push() { link.setDrive(travel: travel, curve: curve) }

    /// Build 33 mixes the hands before the curve: full at 25 cm, curve 2.0. Older saved values
    /// (30 cm, 3.0) are replaced once; a choice made after that is kept.
    static func migrated(_ key: String, _ value: Int) -> Int {
        let d = UserDefaults.standard
        if d.integer(forKey: "driveShape") < 2 {
            d.set(25, forKey: "travel"); d.set(20, forKey: "curve"); d.set(2, forKey: "driveShape")
        }
        return d.object(forKey: key) as? Int ?? value
    }
}

@main
struct BeniFPVApp: App {
    @State private var setup = Setup()

    var body: some SwiftUI.Scene {
        // A plain window: a value-typed window crashed at launch on the headset (SwiftUI force-
        // unwraps a restored window value, and the older app on this bundle saved other windows).
        WindowGroup(id: "fpv-home") {
            FPVMenu().environment(setup)
        }
        .defaultSize(width: 580, height: 600)
        // The FPV controls in a real window, so the window bar can move them out of the way. Opened by Start
        // FPV, placed low beside the person, never restored at launch.
        // A plain id window (as fpv-home: a value-typed window crashed at launch on build 27).
        // Window and restoration control need visionOS 26, past what the CI's SDK builds.
        WindowGroup(id: "fpv-controls") {
            FPVControlsWindow().environment(setup)
        }
        .windowResizability(.contentSize)
        .defaultWindowPlacement { _, _ in WindowPlacement(.utilityPanel) }
        ImmersiveSpace(id: "fpv") {
            FPVTrial().id(setup.session).environment(setup)
        }.immersionStyle(selection: .constant(.mixed), in: .mixed)
    }
}

private struct FPVMenu: View {
    @Environment(Setup.self) private var setup
    @Environment(\.openImmersiveSpace) private var enter
    @Environment(\.dismissWindow) private var dismiss
    @Environment(\.openWindow) private var openWindow
    @State private var busy = false

    private var link: FPVLink { setup.link }

    var body: some View {
        VStack(alignment: .leading, spacing: 15) {
            Label(Brand.hud, systemImage: Brand.symbol).font(.system(size: 52, weight: .heavy))
                .foregroundStyle(Brand.accent)
            Text("Look around to aim Beni. Pinch with both hands and push to drive.")
            Text("Join Beni's Wi-Fi on this headset, then start.").foregroundStyle(.secondary)
            if link.joined || link.finished {
                Text(link.downLine ?? (link.finished ? link.status : "Connected to Beni")).font(.callout.bold())
                    .foregroundStyle(link.linkState == .connected ? .mint : .yellow)
            }
            if link.linkState == .connected {
                HStack(spacing: 8) {
                    Button("Stand") { link.stand() }.buttonStyle(.bordered)
                    Button("Sit") { link.sit() }.buttonStyle(.bordered)
                    BatteryTag(percent: link.battery)
                }
                VoiceBar(voice: setup.voice)
            }
            DisclosureGroup("Settings") {
                @Bindable var s = setup
                Stepper("Full reach \(setup.travel) cm (Fast is at top speed by \(Int(Double(setup.travel)*BeniSport.fullAt)) cm)", value: $s.travel, in: 5...60, step: 5)
                Stepper(String(format: "Speed curve %.1f (higher: gentler start)", Double(setup.curve)/10),
                        value: $s.curve, in: 10...40, step: 5)
                Picker("Room around the picture", selection: $s.dim) {
                    Text("Off").tag(0)
                    Text("Semi-dark").tag(1)
                    Text("Dark").tag(2)
                }
                BeniAddress(beni: setup.beni).disabled(link.joined)
                ShareLink(items: FPVLog.files()) { Label("Share run logs", systemImage: "square.and.arrow.up") }
            }
            if !setup.last.isEmpty { Text(setup.last).foregroundStyle(.mint).font(.callout) }
            Button { start() } label: {
                Text(link.active ? "Resume FPV" : "Start FPV").frame(maxWidth: .infinity)
            }.buttonStyle(.borderedProminent).disabled(busy || link.finished).tint(Brand.accent)
            if link.joined && !setup.inSpace {
                Button { link.end() } label: { Text("Disconnect from Beni").frame(maxWidth: .infinity) }
                    .buttonStyle(.bordered)
            }
        }.padding(28)
        .frame(maxWidth: .infinity, maxHeight: .infinity)
        .background(Brand.accent.opacity(0.18))
    }

    private func start() {
        guard !busy else { return }
        busy = true
        setup.last = ""
        if !setup.inSpace { setup.session = UUID() }
        setup.link.join()
        Task {
            defer { busy = false }
            switch await enter(id: "fpv") {
            case .opened:
                if !setup.controlsOpen { openWindow(id: "fpv-controls") }
                dismiss(id: "fpv-home")
            case .userCancelled: break
            default: setup.last = "Close other immersive spaces first."
            }
        }
    }
}

/// Where Beni is: its own Wi-Fi (the usual), or its address on another network.
private struct BeniAddress: View {
    @Bindable var beni: BeniDirect

    var body: some View {
        HStack {
            Text("Beni at").font(.callout).foregroundStyle(.secondary)
            TextField("Beni address", text: $beni.host).textFieldStyle(.roundedBorder).autocorrectionDisabled()
            Button("Beni's Wi-Fi") { beni.host = BeniDirect.hotspot }
                .buttonStyle(.bordered).disabled(beni.host == BeniDirect.hotspot)
        }
    }
}

/// Listen with a volume, and the microphone: Mic Off / Hold to talk / Open mic, with a red mark
/// while it is live.
/// Talks while pressed: the press state of a real button, so visionOS treats it as a target.
private struct HoldToTalkStyle: ButtonStyle {
    let active: Bool
    let pressed: (Bool) -> Void

    func makeBody(configuration: Configuration) -> some View {
        configuration.label
            .font(.callout.bold())
            .padding(.horizontal, 14).padding(.vertical, 8)
            .background(active || configuration.isPressed ? Color.red.opacity(0.7) : Color.white.opacity(0.22),
                        in: Capsule())
            .contentShape(Capsule())
            .hoverEffect()
            .onChange(of: configuration.isPressed) { _, now in pressed(now) }
    }
}

private struct VoiceBar: View {
    @Bindable var voice: FPVVoice
    @Environment(\.openURL) private var openURL

    var body: some View {
        VStack(spacing: 6) {
            HStack(spacing: 10) {
                Toggle(isOn: $voice.listen) { Label("Listen", systemImage: "ear") }
                    .toggleStyle(.button).tint(voice.listen ? Brand.accent : .gray)
                Slider(value: $voice.volume, in: 0...1).frame(width: 120).disabled(!voice.listen)
                if voice.micLive {
                    Circle().fill(.red).frame(width: 14, height: 14)
                    Text("MIC LIVE").font(.caption.bold()).foregroundStyle(.red)
                }
            }
            HStack(spacing: 6) {
                Button("Mic Off") { voice.setMic(.off) }
                    .buttonStyle(.bordered).tint(voice.mic == .off ? Brand.accent : .gray)
                // A real button (look and pinch-hold, or a direct touch): it talks while pressed.
                // The old drag-gesture text was never a target for look-and-pinch, so it looked
                // and acted disabled.
                Button("Hold to talk") {}
                    .buttonStyle(HoldToTalkStyle(active: voice.mic == .held) { pressed in
                        if pressed { if voice.mic != .held { voice.setMic(.held) } }
                        else if voice.mic == .held { voice.setMic(.off) }
                    })
                Button(voice.mic == .open ? "Close mic" : "Open mic") {
                    voice.setMic(voice.mic == .open ? .off : .open)
                }
                .buttonStyle(.bordered).tint(voice.mic == .open ? .red : .gray)
            }
            Text(voice.micLine).font(.caption.bold())
                .foregroundStyle(voice.micLive ? .red : .secondary)
            if voice.permission != .granted {
                HStack(spacing: 8) {
                    Text(voice.permission == .denied ? "Microphone: not allowed" : "Microphone: not asked yet")
                        .font(.caption.bold()).foregroundStyle(.orange)
                    if voice.permission == .denied {
                        Button("Open Settings") {
                            if let url = URL(string: UIApplication.openSettingsURLString) { openURL(url) }
                        }.font(.caption)
                    } else {
                        Button("Allow") { voice.askPermission() }.font(.caption)
                    }
                }
            } else {
                Text("Microphone: allowed").font(.caption2).foregroundStyle(.secondary)
            }
            let line = voice.notice.isEmpty ? voiceLine : voice.notice
            if !line.isEmpty { Text(line).font(.caption).foregroundStyle(.secondary) }
        }
        .onAppear { voice.refreshPermission() }
    }

    private var voiceLine: String {
        guard voice.listen else { return "" }
        switch voice.state {
        case .on: return voice.hearing ? "Listening to Beni" : "Waiting for Beni's sound…"
        case .starting: return "Turning on Beni's microphone…"
        case .error: return "Voice off: \(voice.detail). Trying again…"
        case .off, .stopping: return "Voice waits for Beni's link"
        }
    }
}

/// Throttle and turn as the control loop makes them (BeniDrive): the hands mixed, then the curve
/// on each axis, so the owner sees how far full is.
enum DriveMix {
    static func axes(_ left: Int, _ right: Int, travel: Int, curve: Double, fast: Bool) -> (throttle: Double, turn: Double) {
        let dead = 8.0
        func cut(_ v: Int) -> Double { let a = max(0, abs(Double(v)) - dead); return v < 0 ? -a : a }
        let l = cut(left), r = cut(right)
        let y = (l + r)/2
        var x = (l - r)/2
        if abs(x) < 0.10*abs(y) { x = 0 }
        let span = max(1, Double(travel) - dead)
        func shaped(_ v: Double) -> Double { v == 0 ? 0 : (v < 0 ? -1 : 1)*pow(min(1, abs(v)/span), curve) }
        return (fast && y > 0 ? BeniSport.share(y/span, curve: curve) : shaped(y), shaped(x))
    }
}

private struct AxisReadout: View {
    let left: Int
    let right: Int
    let travel: Int
    let curve: Double
    let fast: Bool
    let driving: Bool

    var body: some View {
        let a = DriveMix.axes(left, right, travel: travel, curve: curve, fast: fast)
        VStack(alignment: .leading, spacing: 4) {
            bar("SPEED", a.throttle, a.throttle >= 0 ? "FWD" : "BACK")
            bar("TURN", a.turn, a.turn >= 0 ? "RIGHT" : "LEFT")
        }.padding(8).background(.black.opacity(0.25), in: RoundedRectangle(cornerRadius: 12))
    }

    private func bar(_ name: String, _ v: Double, _ side: String) -> some View {
        HStack(spacing: 6) {
            Text(name).font(.caption2.bold()).frame(width: 44, alignment: .leading)
            ZStack(alignment: .leading) {
                Capsule().fill(.black.opacity(0.35)).frame(width: 90, height: 8)
                Capsule().fill(driving ? Brand.accent : .white.opacity(0.4)).frame(width: max(3, abs(v)*90), height: 8)
            }
            Text(v == 0 ? "0%" : "\(side) \(Int((abs(v)*100).rounded()))%").font(.caption2.monospacedDigit())
                .frame(width: 70, alignment: .leading)
        }.foregroundStyle(.white.opacity(0.85))
    }
}

/// A gauge for one hand: its push (full at the travel setting) and a light while it holds.
private struct HandGauge: View {
    let mm: Int
    let held: Bool
    let driving: Bool
    let name: String
    var full = 250

    var body: some View {
        let v = max(-1, min(1, Double(mm)/Double(max(1, full))))
        VStack(spacing: 6) {
            Circle().fill(held ? Brand.accent : .white.opacity(0.15)).frame(width: 18, height: 18)
                .overlay(Circle().stroke(.white.opacity(0.5), lineWidth: 1))
            ZStack {
                RoundedRectangle(cornerRadius: 8).fill(.black.opacity(0.35))
                Rectangle().fill(.white.opacity(0.35)).frame(height: 1)
                RoundedRectangle(cornerRadius: 6).fill(driving ? Brand.accent : .white.opacity(0.4))
                    .frame(width: 26, height: max(4, abs(v)*60)).offset(y: -v*30)
            }.frame(width: 36, height: 130)
            Text(name).font(.caption2.bold()).foregroundStyle(.white.opacity(0.8))
        }.padding(8).background(.black.opacity(0.25), in: RoundedRectangle(cornerRadius: 12))
    }
}

/// Both the movable window and the in-space panel use Beni's camera clock.
private struct RecordButton: View {
    let link: FPVLink

    var body: some View {
        Button(action: link.pressRecord) {
            Label {
                Text(link.recording.title).lineLimit(1).minimumScaleFactor(0.85)
            } icon: {
                Image(systemName: link.recording.recording ? "stop.fill" : "record.circle.fill")
                    .foregroundStyle(.red)
            }
        }
        .buttonStyle(.bordered)
        .tint(.black.opacity(0.5))
        .disabled(!link.canRecord)
        .accessibilityLabel(link.recording.recording ? "Stop recording to SD card" : "Record to SD card")
    }
}

private struct RecordStatus: View {
    let link: FPVLink

    var body: some View {
        if link.linkState == .connected {
            HStack(spacing: 8) {
                if link.recording.recording {
                    Label("SD  " + link.recording.duration, systemImage: "circle.fill")
                        .monospacedDigit().bold()
                        .foregroundStyle(.white)
                        .padding(.horizontal, 10).padding(.vertical, 4)
                        .background(Color.red.opacity(0.8), in: Capsule())
                }
                if let hint = link.recording.hint {
                    Text(hint).multilineTextAlignment(.center)
                }
            }
            .font(.caption)
        }
    }
}

/// The FPV controls: in the controls window, and (smaller) in the space if that window is closed.
private struct FPVControlsBody: View {
    @Environment(Setup.self) private var setup
    let handStatus: String
    private var link: FPVLink { setup.link }

    var body: some View {
        VStack(spacing: 10) {
            HStack {
                Text(Brand.hud).font(.title.bold()).foregroundStyle(Brand.accent)
                BatteryTag(percent: link.battery)
                if link.active && !link.actions.open {
                    Text(String(format: "Your nod  %+.1f°", Double(link.angle)/10)).font(.callout.monospacedDigit())
                }
            }
            if link.actions.open {
                HStack {
                    Text("Moves").font(.headline)
                    if setup.voice.micLive { tag("MIC LIVE", .red) }
                }
            } else if !link.following || !link.active {
                Text(link.status).font(.headline).multilineTextAlignment(.center)
            }
            if let down = link.downLine {
                Text(down).font(.callout.bold()).foregroundStyle(.yellow).multilineTextAlignment(.center)
            }
            if link.linkState == .connected && [.running, .paused, .standingUp].contains(link.beniState) {
                Button("Sit Beni down") { press("sit") { link.sit() } }.buttonStyle(.bordered)
            }
            if link.beniState == .sitting {
                Button("Stand Beni up") { press("stand") { link.stand() } }
                    .buttonStyle(.borderedProminent).tint(Brand.accent)
            }
            if link.actions.open {
                FPVMoves(actions: link.actions)
            } else if link.active && link.following {
                Text(link.actions.busy ? "Waiting for Beni to recover…" : link.driving ? "DRIVING" :
                       "Pinch both hands and push to drive. Release for moves.")
                    .font(.callout.bold()).foregroundStyle(link.driving ? Brand.accent : .white)
                HStack(spacing: 6) {
                    Text("Avoid obstacles").font(.caption).foregroundStyle(.secondary)
                    ForEach(FPVLink.gearNames.indices, id: \.self) { g in
                        Button(FPVLink.gearNames[g]) { press("gear") { link.askGear(g) } }
                            .buttonStyle(.bordered).tint(link.gear == g ? Brand.accent : .gray)
                            .disabled(link.driving || link.actions.busy)
                    }
                    if link.gear != link.askedGear { tag("Changes when the wheels stop", .yellow) }
                }
                SpeedRow(link: link, press: press)
                HStack(spacing: 8) {
                    if link.lookPaused { tag("Head turn paused", .yellow) }
                    if link.reconnecting { tag("Reconnecting…", .red) }
                }
            }
            if (link.active || link.linkState == .connected) && !link.actions.open {
                VoiceBar(voice: setup.voice)
                NoiseRow(voice: setup.voice, press: press)
            }
            if !link.actions.message.isEmpty {
                Text(link.actions.message).font(.callout.bold()).foregroundStyle(.white)
            }
            if !handStatus.isEmpty { Text(handStatus).font(.caption).foregroundStyle(.yellow) }
            if !link.pictureNote.isEmpty {
                Text(link.pictureNote).font(.callout.bold()).foregroundStyle(Brand.accent)
            }
            if setup.inSpace {
                if link.active && link.following { RecordStatus(link: link) }
                HStack {
                    if !link.active && !link.finished {
                        Button("Begin") { press("begin") { setup.beginInSpace?() } }
                            .buttonStyle(.borderedProminent).disabled(!link.ready).tint(Brand.accent)
                    }
                    if link.active && link.following {
                        RecordButton(link: link)
                        if link.actions.open {
                            Button(link.actions.status == "dance" ? "End dance" : "Back to drive") {
                                link.actions.close()
                            }
                        } else {
                            Button("Horn", systemImage: "speaker.wave.2.fill") {
                                link.actions.horn(now: CACurrentMediaTime())
                            }.disabled(!link.actions.hornReady)
                            Button("Moves", systemImage: "figure.dance") { link.openMoves() }
                                .tint(Brand.accent).foregroundStyle(.black)
                                .disabled(!link.actions.available || link.actions.waiting || link.actions.busy)
                        }
                        Spacer(minLength: 12)
                    }
                    Button(link.finished ? "Close" : "Stop", role: .destructive) {
                        press("stop") { setup.stopInSpace?() }
                    }.buttonStyle(.borderedProminent).tint(.red).foregroundStyle(.white)
                }
            }
        }
    }

    /// Every press is done at once; one made while the hands hold a drive is noted for the report.
    private func press(_ name: String, _ action: () -> Void) {
        if link.driving { link.note("button \(name) during drive hold") }
        action()
    }

    private func tag(_ text: String, _ color: Color) -> some View {
        Text(text).font(.caption.bold()).padding(.horizontal, 8).padding(.vertical, 3)
            .background(color.opacity(0.3), in: Capsule())
    }
}

/// The controls window: Apple's window bar under it moves it anywhere. It stays open through
/// pauses, reconnects and Stop, so it keeps the place the owner gave it; while FPV is not running
/// it offers Start FPV. Closing it while stopped brings the menu back.
private struct FPVControlsWindow: View {
    @Environment(Setup.self) private var setup
    @Environment(\.openImmersiveSpace) private var enter
    @Environment(\.openWindow) private var openWindow
    @Environment(\.dismissWindow) private var dismissWindow
    @Environment(\.scenePhase) private var phase
    @State private var busy = false
    private var link: FPVLink { setup.link }

    var body: some View {
        VStack(spacing: 12) {
            FPVControlsBody(handStatus: "")
            if !setup.inSpace {
                Button { start() } label: {
                    Text(link.active ? "Resume FPV" : "Start FPV")
                        .frame(maxWidth: .infinity)
                }.buttonStyle(.borderedProminent).disabled(busy || link.finished).tint(Brand.accent)
            }
            Button("Menu") { openWindow(id: "fpv-home") }.buttonStyle(.bordered)
        }
        .padding(18).frame(width: 520)
        .background(Brand.accent.opacity(0.18))
        .onAppear {
            setup.controlsOpen = true
            link.note("controls window opened")
        }
        .onDisappear {
            setup.controlsOpen = false
            link.actions.close()
            link.note("controls window closed")
            if !setup.inSpace { openWindow(id: "fpv-home") }   // the app always keeps a window
        }
        .onChange(of: phase) { _, value in link.note("controls window \(value)") }
    }

    private func start() {
        guard !busy else { return }
        busy = true
        setup.last = ""
        if !setup.inSpace { setup.session = UUID() }
        setup.link.join()
        Task {
            defer { busy = false }
            if case .opened = await enter(id: "fpv") { dismissWindow(id: "fpv-home") }
        }
    }
}

private struct FPVTrial: View {
    @Environment(Setup.self) private var setup
    @Environment(\.openWindow) private var open
    @Environment(\.dismissImmersiveSpace) private var leave
    @Environment(\.scenePhase) private var phase
    @State private var head = HeadPose()
    @State private var panel = Entity()
    @State private var grab = FPVTrial.grabBar()
    private var link: FPVLink { setup.link }
    @State private var view = FPVPanel()
    @State private var walls = pinchWalls()
    @State private var click = FPVClick()
    @State private var handStatus = ""
    @GestureState private var wallPinch: [PinchEvents.Seen] = []
    @State private var subscription: EventSubscription?
    @State private var closing = false
    @State private var start: Transform?          // head position and heading when the view opened
    @State private var moved = false              // the owner moved the in-space panel by its bar
    @State private var dragFrom: SIMD3<Float>?

    /// The in-space panel's own bar: pinch and drag it to move the panel (never a drive pinch).
    static func grabBar() -> ModelEntity {
        let bar = ModelEntity(mesh: .generateBox(width: 0.16, height: 0.016, depth: 0.008, cornerRadius: 0.008),
                              materials: [UnlitMaterial(color: .init(white: 1, alpha: 0.65))])
        bar.name = "panel-grab"
        bar.components.set(CollisionComponent(shapes: [.generateBox(size: [0.22, 0.06, 0.03])]))
        bar.components.set(InputTargetComponent())
        bar.components.set(HoverEffectComponent())
        return bar
    }

    var body: some View {
        RealityView { content, attachments in
            if let hud = attachments.entity(for: "controls") {
                hud.name = "panel-hud"
                panel.addChild(hud)
                panel.addChild(grab)
                content.add(panel)
                content.add(view.anchor)
                content.add(walls)
                if let l = attachments.entity(for: "gauge-left"), let r = attachments.entity(for: "gauge-right"),
                   let h = attachments.entity(for: "hint") {
                    view.attachGauges(left: l, right: r, hint: h)
                }
                subscription = content.subscribe(to: SceneEvents.Update.self) { _ in
                    link.handTick()
                    view.update(link)
                    placePanel()
                }
            }
        } attachments: {
            Attachment(id: "controls") { compact }
            Attachment(id: "gauge-left") {
                VStack(spacing: 8) {
                    HandGauge(mm: link.hands.mm[0], held: link.hands.hand(.left).held, driving: link.driving,
                              name: "LEFT", full: setup.travel*10)
                    AxisReadout(left: link.hands.mm[0], right: link.hands.mm[1], travel: setup.travel*10,
                                curve: Double(setup.curve)/10, fast: link.fast && link.fastOff.isEmpty,
                                driving: link.driving)
                }
            }
            Attachment(id: "gauge-right") {
                HandGauge(mm: link.hands.mm[1], held: link.hands.hand(.right).held, driving: link.driving,
                          name: "RIGHT", full: setup.travel*10)
            }
            Attachment(id: "hint") {
                if link.following && !link.driving && !link.actions.open && !link.actions.busy {
                    Text(link.hands.heldCount == 1 ? "Pinch both hands to drive" : " ")
                        .font(.title3.bold()).foregroundStyle(.white)
                        .padding(.horizontal, 14).padding(.vertical, 6)
                        .background(.black.opacity(link.hands.heldCount == 1 ? 0.4 : 0), in: Capsule())
                }
            }
        }
        // The drive's system pinch: only pinches on the invisible walls count. Pinches on the
        // panels, their bar or any window never drive.
        .gesture(
            SpatialEventGesture()
                .targetedToAnyEntity()
                .updating($wallPinch) { value, state, _ in
                    state = value.entity.name.hasPrefix("pinch-wall") ? seen(value.gestureValue) : []
                }
        )
        .simultaneousGesture(
            DragGesture(minimumDistance: 0)
                .targetedToEntity(grab)
                .onChanged { value in
                    let at = value.convert(value.location3D, from: .local, to: .scene)
                    if dragFrom == nil { dragFrom = panel.position(relativeTo: nil) - at }
                    moved = true
                    let p = at + (dragFrom ?? .zero)
                    panel.setPosition(p, relativeTo: nil)
                    if let h = head.transform()?.columns.3 {       // keep facing the owner
                        panel.setOrientation(simd_quatf(angle: atan2(h.x - p.x, h.z - p.z), axis: [0, 1, 0]),
                                             relativeTo: nil)
                    }
                }
                .onEnded { _ in
                    dragFrom = nil
                    link.note("in-space panel moved")
                }
        )
        .onChange(of: wallPinch) { _, _ in link.pinchEvents(wallPinch) }
        .preferredSurroundingsEffect(link.showingCamera
                                     ? [nil, SurroundingsEffect.semiDark, .dark][setup.dim] : nil)
        .task {
            link.onClick = { [click] engaged in click.play(engaged) }
            let handTask = Task { @MainActor in
                await FPVHandInput.run(head: head, link: link) { start in
                    switch start {
                    case .running: handStatus = ""
                    case .denied: handStatus = "Hand tracking is off: only Apple's pinch drives. Allow it in Settings."
                    case .unsupported: handStatus = "Hand tracking unavailable: only Apple's pinch drives."
                    }
                }
            }
            defer { handTask.cancel() }
            for _ in 0..<100 {
                if let initial = head.transform() {
                    // Position and heading only (no pitch or roll): the panel never tips with
                    // where the owner happened to look.
                    let p = initial.columns.3
                    start = Transform(scale: .one,
                                      rotation: simd_quatf(angle: -NodGeometry.heading(initial), axis: [0, 1, 0]),
                                      translation: [p.x, p.y, p.z])
                    break
                }
                guard !Task.isCancelled, !closing else { return }
                try? await Task.sleep(nanoseconds: 30_000_000)
            }
            guard !Task.isCancelled, !closing else { return }
            link.readForward = { [head] in head.forward() }
            link.submit = { [view] id, buffer in view.submit(id: id, buffer) }
            setup.beginInSpace = { [head, view] in
                link.begin()
                if link.active, let pose = head.transform() { view.place(pose) }
            }
            setup.stopInSpace = {
                finish()
                Task { await leave() }
            }
            setup.inSpace = true
            link.note("space opened")
            link.resume()
            // Resume FPV: the run carried on while the view was closed; put the picture back in
            // front of the head, as Begin does.
            if link.active, let pose = head.transform() { view.place(pose) }
            while !Task.isCancelled && !closing { try? await Task.sleep(nanoseconds: 500_000_000) }
        }
        .onChange(of: phase, initial: true) { _, value in
            link.foreground = value == .active
            link.note("space \(value)")
            // Inactive or background: a pause, never an end. Back to active: carry on.
            if value == .active { link.resume() } else { link.pause() }
        }
        .onChange(of: link.finished) { _, finished in
            if finished { view.hide() }
        }
        .onChange(of: link.runsEnded) { _, _ in view.hide() }
        .onDisappear { leaveSpace() }
    }

    /// The small in-space panel: only while the controls window is closed. Below the picture once
    /// it shows (never over it), low in front before that; wherever the owner drags its bar after.
    private func placePanel() {
        let showing = !setup.controlsOpen
        if grab.isEnabled != showing { grab.isEnabled = showing }
        guard showing, !moved else { return }
        var spot: Transform?
        if let under = view.underPicture() {
            spot = under
        } else if let s = start {
            var t = s
            t.translation += s.rotation.act([0, -0.42, -1.1])
            spot = t
        }
        guard let spot else { return }
        panel.setTransformMatrix(spot.matrix, relativeTo: nil)
        if let hud = panel.findEntity(named: "panel-hud") {
            let bounds = hud.visualBounds(relativeTo: panel)
            if !bounds.isEmpty { grab.position = [0, bounds.min.y - 0.025, 0] }
        }
    }

    @ViewBuilder private var compact: some View {
        if !setup.controlsOpen {
            VStack(spacing: 8) {
                Text(link.status).font(.callout.bold()).multilineTextAlignment(.center)
                if let down = link.downLine, down != link.status {
                    Text(down).font(.caption.bold()).foregroundStyle(.yellow)
                }
                if link.beniState == .sitting {
                    Button("Stand Beni up") { link.stand() }.buttonStyle(.borderedProminent).tint(Brand.accent)
                }
                Text(setup.voice.micLine).font(.caption.bold())
                    .foregroundStyle(setup.voice.micLive ? .red : .secondary)
                if link.active && link.following { RecordStatus(link: link) }
                HStack {
                    if link.active && link.following { RecordButton(link: link) }
                    if !link.active && !link.finished {
                        Button("Begin") { setup.beginInSpace?() }
                            .buttonStyle(.borderedProminent).disabled(!link.ready).tint(Brand.accent)
                    }
                    Button("Controls") { open(id: "fpv-controls") }.buttonStyle(.bordered)
                    Button(link.finished ? "Close" : "Stop", role: .destructive) { setup.stopInSpace?() }
                        .buttonStyle(.borderedProminent).tint(.red).foregroundStyle(.white)
                }
                if !handStatus.isEmpty { Text(handStatus).font(.caption).foregroundStyle(.yellow) }
            }
            .padding(12).frame(width: 380)
            .background(Brand.accent.opacity(0.22), in: RoundedRectangle(cornerRadius: 20))
            .glassBackgroundEffect()
        }
    }

    /// Stop: the one end from the headset.
    private func finish(reason: String = "user") {
        guard !closing else { return }
        link.end(reason: reason)
        leaveSpace()
    }

    /// The immersive view closed (Stop, the Digital Crown, or visionOS): the link pauses and stays
    /// joined, so Resume FPV carries on. The controls
    /// window, if open, stays where the owner left it and offers Start FPV; otherwise the menu.
    private func leaveSpace() {
        guard !closing else { return }
        closing = true
        link.note("space closed")
        if !link.finished { link.pause() }
        subscription?.cancel()
        subscription = nil
        view.hide()
        head.stop()
        setup.inSpace = false
        setup.beginInSpace = nil
        setup.stopInSpace = nil
        setup.last = link.finished ? "" : link.active ? "Paused. Choose Resume FPV to carry on." : ""
        if !setup.controlsOpen { open(id: "fpv-home") }
    }
}


/// Beni noise: how much of Beni's own fan the headset takes out of what Beni hears.
private struct NoiseRow: View {
    let voice: FPVVoice
    let press: (String, () -> Void) -> Void

    var body: some View {
        HStack(spacing: 6) {
            Text("Beni noise").font(.caption).foregroundStyle(.secondary)
            ForEach(FPVNoiseLevel.allCases, id: \.self) { level in
                Button(level.title) { press("noise") { voice.noise = level } }
                    .buttonStyle(.bordered).tint(voice.noise == level ? Brand.accent : .gray)
            }
            if voice.listen && voice.noise != .off && voice.noiseFailed {
                Text("Filter not running").font(.caption).foregroundStyle(.yellow)
            }
        }
    }
}

/// Top speed: Normal stays in Beni's slow gear; Fast drives forward pushes in its sport gear, full at
/// 80% of the reach (backward unchanged).
private struct SpeedRow: View {
    let link: FPVLink
    let press: (String, () -> Void) -> Void

    var body: some View {
        VStack(alignment: .leading, spacing: 4) {
            HStack(spacing: 6) {
                Text("Top speed").font(.caption).foregroundStyle(.secondary)
                ForEach([false, true], id: \.self) { fast in
                    Button(fast ? "Fast" : "Normal") { press("speed") { link.askFast(fast) } }
                        .buttonStyle(.bordered).tint(link.fast == fast ? Brand.accent : .gray)
                        .disabled(link.driving)
                }
            }
            if link.fast && !link.fastOff.isEmpty {
                Text(link.fastOff == "refused" ? "Fast is off: Beni did not switch to its sport gear."
                                                 : "Fast is off this run: Beni tipped while in Sport.")
                    .font(.caption).foregroundStyle(.yellow)
            }
            if link.fast, let limit = link.topSpeed, limit < Double(BeniTopSpeed.ceiling) {
                HStack(spacing: 6) {
                    Text(String(format: "Beni's own limit: %.1f m/s", limit)).font(.caption).foregroundStyle(.secondary)
                    Button("Raise to 8") { press("raise") { link.raiseTopSpeed() } }
                        .buttonStyle(.bordered).disabled(link.driving)
                }
            }
        }
    }
}

private struct BatteryTag: View {
    let percent: Int?

    var body: some View {
        if let percent {
            Label("Beni \(percent)%", systemImage: percent < 30 ? "battery.25percent" : "battery.100percent")
                .font(.caption.bold()).padding(.horizontal, 8).padding(.vertical, 3)
                .background((percent < 30 ? Color.yellow : .mint).opacity(0.3), in: Capsule())
        }
    }
}
