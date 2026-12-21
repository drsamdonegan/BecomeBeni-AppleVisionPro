import ARKit
import AVFoundation
import BeniCore
import Foundation
import RealityKit
import SwiftUI

/// ARKit hand tracking beside world tracking (one ARKitSession, so hands and head share the
/// same world space). Each update gives the link one hand's palm position and thumb-to-index gap.
/// While a pinch hides the finger tips, ARKit's estimated joints are used as long as the hand
/// itself is tracked; the contact thresholds have hysteresis for that.
@MainActor enum FPVHandInput {
    enum Start { case running, denied, unsupported }

    static func run(head: HeadPose, link: FPVLink, started: (Start) -> Void) async {
        guard HandTrackingProvider.isSupported else {
            await head.start()
            started(.unsupported)
            return
        }
        let provider = HandTrackingProvider()
        let ok = await head.start(with: provider)
        guard ok else { started(.denied); return }
        started(.running)
        for await update in provider.anchorUpdates {
            if Task.isCancelled { return }
            let anchor = update.anchor
            let side: FPVHands.Side = anchor.chirality == .right ? .right : .left
            guard update.event != .removed, anchor.isTracked, let skeleton = anchor.handSkeleton else {
                link.handReading(side, position: nil, gap: nil)
                continue
            }
            func point(_ name: HandSkeleton.JointName) -> SIMD3<Float> {
                let p = (anchor.originFromAnchorTransform * skeleton.joint(name).anchorFromJointTransform).columns.3
                return [p.x, p.y, p.z]
            }
            let palm = FPVHands.palm(wrist: point(.wrist), knuckle: point(.middleFingerKnuckle))
            let gap = FPVHands.gap(thumb: point(.thumbTip),
                                   index: [point(.indexFingerTip), point(.indexFingerIntermediateTip),
                                           point(.indexFingerIntermediateBase)])
            link.handReading(side, position: palm, gap: palm == nil ? nil : gap)
        }
    }
}

/// Six separate invisible walls around the wearer (2.5 m out), each its own entity with its own
/// collision and input target, so Apple's pinch is recognised wherever the wearer looks
/// (Apple developer forums thread 743623). The buttons are nearer and keep their own pinches.
@MainActor func pinchWalls() -> Entity {
    let root = Entity()
    root.name = "pinch-walls"
    let d: Float = 2.5, h: Float = 3.2, t: Float = 0.1
    let walls: [(SIMD3<Float>, SIMD3<Float>)] = [
        ([2*d, h, t], [0, h/2, -d]), ([t, h, 2*d], [-d, h/2, 0]), ([t, h, 2*d], [d, h/2, 0]),
        ([2*d, t, 2*d], [0, -t/2, 0]), ([2*d, t, 2*d], [0, h, 0]), ([2*d, h, t], [0, h/2, d]),
    ]
    for (i, (size, at)) in walls.enumerated() {
        let wall = Entity()
        wall.name = "pinch-wall-\(i)"
        wall.position = at
        wall.components.set(CollisionComponent(shapes: [.generateBox(size: size)], isStatic: true))
        wall.components.set(InputTargetComponent(allowedInputTypes: .indirect))
        root.addChild(wall)
    }
    return root
}

/// One SpatialEventGesture event as the hand model counts it.
func seen(_ events: SpatialEventCollection) -> [PinchEvents.Seen] {
    events.map { e in
        let hand: Int
        switch e.chirality {
        case .left: hand = 0
        case .right: hand = 1
        default: hand = 2
        }
        let phase: Int
        switch e.phase {
        case .active: phase = 0
        case .ended: phase = 1
        default: phase = 2
        }
        return PinchEvents.Seen(id: e.id.hashValue, hand: hand, phase: phase, hasPose: e.inputDevicePose != nil)
    }
}

/// A soft click when the drive engages (higher) and releases (lower).
@MainActor final class FPVClick {
    private var on: AVAudioPlayer?
    private var off: AVAudioPlayer?

    init() {
        on = Self.player(frequency: 1800)
        off = Self.player(frequency: 900)
    }

    func play(_ engaged: Bool) {
        let p = engaged ? on : off
        p?.currentTime = 0
        p?.play()
    }

    private static func player(frequency: Double) -> AVAudioPlayer? {
        let rate = 44100.0, count = Int(rate * 0.025)
        var samples = [Int16](repeating: 0, count: count)
        for i in 0..<count {
            let t = Double(i) / rate
            samples[i] = Int16(sin(2 * .pi * frequency * t) * exp(-t * 180) * 9000)
        }
        var wav = Data()
        func u32(_ v: UInt32) { withUnsafeBytes(of: v.littleEndian) { wav.append(contentsOf: $0) } }
        func u16(_ v: UInt16) { withUnsafeBytes(of: v.littleEndian) { wav.append(contentsOf: $0) } }
        wav.append(contentsOf: Array("RIFF".utf8)); u32(UInt32(36 + count*2))
        wav.append(contentsOf: Array("WAVEfmt ".utf8)); u32(16); u16(1); u16(1)
        u32(UInt32(rate)); u32(UInt32(rate)*2); u16(2); u16(16)
        wav.append(contentsOf: Array("data".utf8)); u32(UInt32(count*2))
        samples.withUnsafeBytes { wav.append(contentsOf: $0) }
        let player = try? AVAudioPlayer(data: wav)
        player?.volume = 0.5
        player?.prepareToPlay()
        return player
    }
}
