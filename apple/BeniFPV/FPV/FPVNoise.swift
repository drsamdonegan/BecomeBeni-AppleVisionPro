import AVFoundation
import Foundation

/// Beni noise: how much of Beni's own fan is taken out of what Beni hears. The same filter and the
/// same levels as the Mac had: Apple's voice isolation, Low 85% cleaned, High 100%.
enum FPVNoiseLevel: String, CaseIterable {
    case off, low, high

    var title: String { rawValue.capitalized }
    var wet: Float { self == .high ? 100 : 85 }
}

/// One 20 ms frame at a time through Apple's voice isolation (AUSoundIsolation), called directly.
/// Everything that can go wrong throws or returns nil: the caller then plays Beni as it is.
final class FPVIsolation {
    private static let frame: AVAudioFrameCount = 960
    private let unit: AUAudioUnit
    private let render: AURenderBlock
    private let mix: AUParameter?
    private let output: AVAudioPCMBuffer
    private var time = AudioTimeStamp()

    init() throws {
        let kind = AudioComponentDescription(componentType: kAudioUnitType_Effect,
            componentSubType: kAudioUnitSubType_AUSoundIsolation, componentManufacturer: kAudioUnitManufacturer_Apple,
            componentFlags: 0, componentFlagsMask: 0)
        unit = try AUAudioUnit(componentDescription: kind)
        guard unit.inputBusses.count > 0, unit.outputBusses.count > 0,
              let out = AVAudioPCMBuffer(pcmFormat: VoiceCodec.pcm, frameCapacity: Self.frame) else {
            throw VoiceCodec.Failure.unavailable
        }
        try unit.inputBusses[0].setFormat(VoiceCodec.pcm)
        try unit.outputBusses[0].setFormat(VoiceCodec.pcm)
        unit.inputBusses[0].isEnabled = true
        unit.maximumFramesToRender = Self.frame
        let all = unit.parameterTree?.allParameters ?? []
        mix = all.first { $0.displayName.lowercased().contains("wet") }
        // Sound to Isolate: voice (the unit's own default, 1)
        all.first { $0.displayName.lowercased().contains("isolate") }?.value = 1
        try unit.allocateRenderResources()
        render = unit.renderBlock
        output = out
        time.mFlags = .sampleTimeValid
    }

    deinit { unit.deallocateRenderResources() }

    /// The cleaned frame, in a buffer of its own.
    func clean(_ input: AVAudioPCMBuffer, wet: Float) -> AVAudioPCMBuffer? {
        guard input.frameLength == Self.frame, let from = input.floatChannelData?[0] else { return nil }
        mix?.value = wet
        output.frameLength = Self.frame
        var flags = AudioUnitRenderActionFlags()
        let status = render(&flags, &time, Self.frame, 0, output.mutableAudioBufferList) { _, _, count, _, list in
            let buffers = UnsafeMutableAudioBufferListPointer(list)
            guard count <= Self.frame, let first = buffers.first else { return kAudio_ParamError }
            if let to = first.mData {
                to.assumingMemoryBound(to: Float.self).update(from: from, count: Int(count))
            } else {
                buffers[0].mData = UnsafeMutableRawPointer(from)
            }
            buffers[0].mDataByteSize = count * 4
            return noErr
        }
        time.mSampleTime += Double(Self.frame)
        guard status == noErr, let copy = AVAudioPCMBuffer(pcmFormat: VoiceCodec.pcm, frameCapacity: Self.frame),
              let to = copy.floatChannelData?[0],
              let made = UnsafeMutableAudioBufferListPointer(output.mutableAudioBufferList)[0].mData else { return nil }
        to.update(from: made.assumingMemoryBound(to: Float.self), count: Int(Self.frame))
        copy.frameLength = Self.frame
        return copy
    }
}

/// Decodes and cleans Beni's sound on a queue of its own, never on the main or the control queue.
final class FPVNoise: @unchecked Sendable {
    struct Sound: @unchecked Sendable { let pcm: AVAudioPCMBuffer }

    private let queue = DispatchQueue(label: "beni.noise", qos: .userInitiated)
    private var decoder: VoiceCodec.Decoder?
    private var isolation: FPVIsolation?
    private var startAgainAt = 0.0

    /// Gets the filter ready before the first sound (it takes a tenth of a second to start).
    func warmUp() { queue.async { self.open() } }

    private func open() {
        let now = ProcessInfo.processInfo.systemUptime
        guard isolation == nil, now >= startAgainAt else { return }
        startAgainAt = now + 10
        decoder = try? VoiceCodec.Decoder()
        guard let made = try? FPVIsolation(), let quiet = AVAudioPCMBuffer(pcmFormat: VoiceCodec.pcm, frameCapacity: 960) else { return }
        quiet.frameLength = 960
        for i in 0..<960 { quiet.floatChannelData?[0][i] = 0 }
        _ = made.clean(quiet, wet: 100)
        isolation = made
    }

    /// `done` gets nil when this frame could not be cleaned: play the original.
    func clean(_ opus: Data, wet: Float, done: @escaping @Sendable (Sound?) -> Void) {
        queue.async { [self] in
            open()
            guard let decoder, let isolation, let raw = try? decoder.decode(opus), let whole = Self.padded(raw),
                  let clean = isolation.clean(whole, wet: wet) else { return done(nil) }
            done(Sound(pcm: clean))
        }
    }

    /// Start again with a fresh filter (it failed several times in a row).
    func restart() { queue.async { self.isolation = nil } }

    /// The decoder's first frame is short: silence before it makes it 20 ms.
    static func padded(_ b: AVAudioPCMBuffer) -> AVAudioPCMBuffer? {
        let size = AVAudioFrameCount(VoiceCodec.frameCount)
        if b.frameLength == size { return b }
        guard b.frameLength < size, b.frameCapacity >= size, let p = b.floatChannelData?[0] else { return nil }
        let n = Int(b.frameLength), gap = Int(size) - n
        memmove(p + gap, p, n * MemoryLayout<Float>.stride)
        for i in 0..<gap { p[i] = 0 }
        b.frameLength = size
        return b
    }
}
