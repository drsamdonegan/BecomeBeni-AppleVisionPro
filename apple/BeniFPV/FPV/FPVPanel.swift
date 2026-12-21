import CoreGraphics
import Foundation
import Metal
import RealityKit

/// Beni Nod's camera panel for Headset View. Fixed in the room where the head was at Begin,
/// straight ahead at 2 m, at the picture's true angular size, and pitched by the camera pitch
/// Beni had when each picture was taken, so the scene stays still while Beni catches up.
/// Two textures: a picture and its pitch go on the panel together, on the same scene tick.
/// Beni Nod 7: the edges fade out over a soft border (an opacity mask), so the picture sits in
/// the room instead of looking like a screen. Its true angular size is unchanged.
@MainActor final class FPVPanel {
    let anchor = Entity()
    private let pivot = Entity()
    private let screen = ModelEntity()
    private let decoder = DispatchQueue(label: "fpv.jpeg", qos: .userInitiated)
    private var queue: MTLCommandQueue?
    private var textures: [LowLevelTexture] = []
    private var models: [ModelComponent] = []
    private var size = NodGeometry.panel(focal: 213.4)
    private var slot = 0
    private var busy = false
    private var ready: (slot: Int, frame: PanPicture)?
    private var lastShown: ContinuousClock.Instant?
    private var placed = false
    private var lastUp = 0
    private var lastYaw = 0
    private var dimmed = false
    private var edge: TextureResource?

    /// Opacity mask in the panel's own UV space: 1 in the middle, easing to 0 over the outer
    /// `feather` of each side (smoothstep), the corners rounded by the product of the two.
    static func edgeMask(width: Int = 256, height: Int = 192, feather: Double = 0.12) -> CGImage? {
        var bytes = [UInt8](repeating: 0, count: width*height)
        func ease(_ t: Double) -> Double {
            let x = max(0, min(1, t/feather))
            return x*x*(3 - 2*x)
        }
        for y in 0..<height {
            let v = (Double(y) + 0.5)/Double(height)
            let fy = ease(min(v, 1 - v))
            for x in 0..<width {
                let u = (Double(x) + 0.5)/Double(width)
                bytes[y*width + x] = UInt8((ease(min(u, 1 - u))*fy*255).rounded())
            }
        }
        guard let provider = CGDataProvider(data: Data(bytes) as CFData) else { return nil }
        return CGImage(width: width, height: height, bitsPerComponent: 8, bitsPerPixel: 8,
                       bytesPerRow: width, space: CGColorSpaceCreateDeviceGray(),
                       bitmapInfo: CGBitmapInfo(rawValue: CGImageAlphaInfo.none.rawValue),
                       provider: provider, decode: nil, shouldInterpolate: true, intent: .defaultIntent)
    }

    private var gauges: [Entity] = []      // left gauge, right gauge, hint: at the picture's bottom
    private var gaugeSize: SIMD2<Float> = .zero

    init() {
        anchor.isEnabled = false
        anchor.addChild(pivot)
        pivot.addChild(screen)
        screen.position = [0, 0, -NodGeometry.distance]
    }

    /// The drive gauges ride on the picture: one at each bottom corner, the hint between them.
    func attachGauges(left: Entity, right: Entity, hint: Entity) {
        gauges = [left, right, hint]
        for g in gauges { screen.addChild(g) }
        placeGauges()
    }

    private func placeGauges() {
        guard gauges.count == 3, gaugeSize != size else { return }
        gaugeSize = size
        let x = size.x/2 - 0.14, y = -size.y/2 + 0.16
        gauges[0].position = [-x, y, 0.02]
        gauges[1].position = [x, y, 0.02]
        gauges[2].position = [0, -size.y/2 + 0.06, 0.02]
    }

    /// Where the small in-space panel goes while the picture shows: centred under the picture's
    /// bottom edge (below the gauges), a little nearer, so it can never cover the picture.
    func underPicture() -> Transform? {
        guard placed, anchor.isEnabled else { return nil }
        var t = anchor.transform
        t.translation += t.rotation.act([0, -size.y/2 - 0.22, -NodGeometry.distance + 0.05])
        return t
    }

    /// Called once at Begin with the head pose: position and heading only, no pitch or roll.
    func place(_ head: simd_float4x4) {
        let p = head.columns.3
        anchor.transform = Transform(scale: .one,
                                     rotation: simd_quatf(angle: -NodGeometry.heading(head), axis: [0, 1, 0]),
                                     translation: [p.x, p.y, p.z])
        placed = true
    }

    private func prepare() throws {
        var descriptor = LowLevelTexture.Descriptor()
        descriptor.textureType = .type2D
        descriptor.pixelFormat = .bgra8Unorm_srgb
        descriptor.width = PanJPEG.width
        descriptor.height = PanJPEG.height
        descriptor.depth = 1
        descriptor.mipmapLevelCount = 1
        descriptor.textureUsage = [.shaderRead, .shaderWrite]
        var surfaces: [LowLevelTexture] = [], built: [ModelComponent] = []
        for _ in 0..<2 {
            let surface = try LowLevelTexture(descriptor: descriptor)
            var material = UnlitMaterial()
            material.color = .init(tint: .white, texture: .init(try TextureResource(from: surface)))
            if edge == nil, let mask = Self.edgeMask() {
                edge = try? TextureResource(image: mask, options: .init(semantic: .raw))
            }
            if let edge {
                material.blending = .transparent(opacity: .init(scale: 1, texture: .init(edge)))
            }
            surfaces.append(surface)
            built.append(ModelComponent(mesh: .generatePlane(width: size.x, height: size.y),
                                        materials: [material]))
        }
        if queue == nil { queue = MTLCreateSystemDefaultDevice()?.makeCommandQueue() }
        textures = surfaces
        models = built
    }

    func submit(_ frame: PanPicture) {
        guard !busy else { return }
        busy = true
        decoder.async { [weak self] in
            let pixels = PanJPEG.decode(frame.jpeg)
            DispatchQueue.main.async {
                guard let self else { return }
                guard let pixels, self.upload(frame, pixels: pixels) else {
                    self.busy = false
                    return
                }
            }
        }
    }

    private func upload(_ frame: PanPicture, pixels: Data) -> Bool {
        if textures.isEmpty { try? prepare() }
        let target = slot
        guard frame.received.duration(to: .now) < .milliseconds(250), textures.count == 2,
              let queue, let commands = queue.makeCommandBuffer(),
              let staging = pixels.withUnsafeBytes({ buffer -> MTLBuffer? in
                  guard let bytes = buffer.baseAddress else { return nil }
                  return queue.device.makeBuffer(bytes: bytes, length: buffer.count, options: .storageModeShared)
              }) else { return false }
        let destination = textures[target].replace(using: commands)
        guard let blit = commands.makeBlitCommandEncoder() else { return false }
        blit.copy(from: staging, sourceOffset: 0, sourceBytesPerRow: PanJPEG.stride,
                  sourceBytesPerImage: pixels.count,
                  sourceSize: MTLSize(width: PanJPEG.width, height: PanJPEG.height, depth: 1),
                  to: destination, destinationSlice: 0, destinationLevel: 0,
                  destinationOrigin: MTLOrigin(x: 0, y: 0, z: 0))
        blit.endEncoding()
        commands.addCompletedHandler { [weak self] result in
            let copied = result.status == .completed
            Task { @MainActor in
                guard let self else { return }
                if copied { self.ready = (target, frame) } else { self.busy = false }
            }
        }
        commands.commit()
        return true
    }

    /// Every scene tick: put a finished picture and its camera pitch on the panel together.
    func update(_ link: FPVLink) {
        guard link.showingCamera, placed else { hide(); return }
        if let focal = link.focal {
            let wanted = NodGeometry.panel(focal: focal)
            if wanted != size && !busy && ready == nil {
                size = wanted
                textures = []
                models = []
            }
        }
        placeGauges()
        if let (shownSlot, frame) = ready {
            ready = nil
            if shownSlot < models.count {
                let tag = link.tag(for: frame.id)
                let up = tag?.up ?? lastUp
                let yaw = tag?.yaw ?? lastYaw
                lastUp = up
                lastYaw = yaw
                screen.model = models[shownSlot]
                // Headset View tags have no yaw (0): pitch only, as before.
                pivot.orientation = NodGeometry.orientation(up: up, yaw: yaw)
                anchor.isEnabled = true
                lastShown = .now
                link.noteShown(frame.id)
                slot = 1 - shownSlot
            }
            busy = false
        }
        // Plain Headset Nod sends no pictures or tags: then nothing is shown or said.
        guard link.focal != nil else { return }
        let stale = lastShown.map { $0.duration(to: .now) > .seconds(1) } ?? true
        let dim = stale || link.noticeRecent
        if dim != dimmed {
            dimmed = dim
            screen.components.set(OpacityComponent(opacity: dim ? 0.3 : 1))
        }
        link.setPictureNote(dim ? "No picture" : "")
    }

    func hide() {
        if anchor.isEnabled { anchor.isEnabled = false }
    }
}
