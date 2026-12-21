import AVFoundation
import Synchronization

/// The paired intercom carries one 20 ms mono Opus packet per message, without an Ogg container.
enum VoiceCodec {
    enum Failure: Error { case unavailable, inputFormat, conversion, malformedPacket }
    static let frameCount: UInt32 = 960
    static let maxBytes = 960
    static let pcm = AVAudioFormat(standardFormatWithSampleRate: 48_000, channels: 1)!
    static let opus: AVAudioFormat = {
        var description = AudioStreamBasicDescription(mSampleRate: 48_000, mFormatID: kAudioFormatOpus,
            mFormatFlags: 0, mBytesPerPacket: 0, mFramesPerPacket: frameCount, mBytesPerFrame: 0,
            mChannelsPerFrame: 1, mBitsPerChannel: 0, mReserved: 0)
        return AVAudioFormat(streamDescription: &description)!
    }()

    /// Validate packet duration before handing remote bytes to Apple's decoder.
    /// Opus TOC, RFC 6716 §3.1 and §3.2. The first table is in 48 kHz samples.
    static func isVoicePacket(_ packet: Data) -> Bool {
        guard packet.count <= maxBytes, let toc = packet.first, toc & 4 == 0 else { return false }
        let config = Int(toc >> 3)
        let samples: Int
        switch config {
        case 0..<12: samples = [480, 960, 1920, 2880][config & 3]
        case 12..<16: samples = [480, 960][config & 1]
        default: samples = [120, 240, 480, 960][config & 3]
        }
        let frames: Int
        switch toc & 3 {
        case 0: frames = 1
        case 1, 2: frames = 2
        default:
            guard let count = packet.dropFirst().first else { return false }
            frames = Int(count & 63)
        }
        return samples * frames == frameCount
    }

    private static func convert(_ codec: AVAudioConverter, _ input: AVAudioBuffer,
                                _ output: AVAudioBuffer) throws {
        var available = true
        var error: NSError?
        let result = codec.convert(to: output, error: &error) { _, status in
            guard available else { status.pointee = .noDataNow; return nil }
            available = false
            status.pointee = .haveData
            return input
        }
        guard error == nil, !available, result == .haveData || result == .inputRanDry else {
            throw Failure.conversion
        }
    }

    final class Encoder {
        let input: AVAudioPCMBuffer
        private let codec: AVAudioConverter

        init(sampleRate: Double) throws {
            // Use the selected mic's actual rate, including narrow-band Bluetooth routes.
            guard (8_000...192_000).contains(sampleRate), sampleRate.truncatingRemainder(dividingBy: 50) == 0,
                  let format = AVAudioFormat(standardFormatWithSampleRate: sampleRate, channels: 1),
                  let input = AVAudioPCMBuffer(pcmFormat: format, frameCapacity: UInt32(sampleRate / 50)),
                  let codec = AVAudioConverter(from: format, to: opus) else { throw Failure.inputFormat }
            codec.primeMethod = .none
            codec.bitRate = 32_000
            input.frameLength = input.frameCapacity
            self.input = input
            self.codec = codec
        }

        func encode() throws -> Data {
            let output = AVAudioCompressedBuffer(format: opus, packetCapacity: 1,
                maximumPacketSize: codec.maximumOutputPacketSize)
            try convert(codec, input, output)
            guard output.packetCount == 1, (1...maxBytes).contains(Int(output.byteLength)) else {
                throw Failure.conversion
            }
            return Data(bytes: output.data, count: Int(output.byteLength))
        }
    }

    final class Decoder {
        private let codec: AVAudioConverter

        init() throws {
            guard let codec = AVAudioConverter(from: opus, to: pcm) else { throw Failure.unavailable }
            self.codec = codec
        }

        func decode(_ packet: Data) throws -> AVAudioPCMBuffer {
            guard isVoicePacket(packet) else { throw Failure.malformedPacket }
            let input = AVAudioCompressedBuffer(format: opus, packetCapacity: 1, maximumPacketSize: maxBytes)
            packet.copyBytes(to: input.data.assumingMemoryBound(to: UInt8.self), count: packet.count)
            input.packetCount = 1
            input.byteLength = UInt32(packet.count)
            input.packetDescriptions?[0] = AudioStreamPacketDescription(mStartOffset: 0,
                mVariableFramesInPacket: frameCount, mDataByteSize: input.byteLength)
            guard let output = AVAudioPCMBuffer(pcmFormat: pcm, frameCapacity: frameCount) else {
                throw Failure.unavailable
            }
            try convert(codec, input, output)
            // The first buffer can contain fewer than 960 samples because of decoder priming.
            guard output.frameLength > 0 else { throw Failure.conversion }
            return output
        }
    }
}

/// Single producer (the input render callback), single consumer (the encoder).
/// The real-time side only copies samples into preallocated storage and publishes the write index.
final class VoiceSamples: @unchecked Sendable {
    private let capacity: Int
    private let samples: UnsafeMutablePointer<Float>
    private let written = Atomic<Int>(0)
    private let read = Atomic<Int>(0)
    private let overrun = Atomic<Bool>(false)

    init(frameSize: Int) {
        capacity = frameSize * 8
        samples = .allocate(capacity: capacity)
        samples.initialize(repeating: 0, count: capacity)
    }

    deinit { samples.deallocate() }

    func append(_ input: UnsafePointer<Float>, count: Int, stride: Int) {
        let start = written.load(ordering: .relaxed)
        guard count <= capacity - (start - read.load(ordering: .acquiring)) else {
            overrun.store(true, ordering: .releasing)
            return
        }
        let offset = start % capacity
        let first = min(count, capacity - offset)
        if stride == 1 {
            (samples + offset).update(from: input, count: first)
            if first < count { samples.update(from: input + first, count: count - first) }
        } else {
            for i in 0..<count { samples[(offset + i) % capacity] = input[i * stride] }
        }
        written.store(start + count, ordering: .releasing)
    }

    func take(into output: AVAudioPCMBuffer) -> Bool {
        let end = written.load(ordering: .acquiring)
        let start = read.load(ordering: .relaxed)
        let count = Int(output.frameLength)
        // Never catch up an old conversation in a burst after a long scheduler stall.
        if overrun.exchange(false, ordering: .acquiringAndReleasing) || end - start > 4 * count {
            read.store(end, ordering: .releasing)
            return false
        }
        guard end - start >= count, let buffer = output.floatChannelData?[0] else { return false }
        let offset = start % capacity
        let first = min(count, capacity - offset)
        buffer.update(from: samples + offset, count: first)
        if first < count { (buffer + first).update(from: samples, count: count - first) }
        read.store(start + count, ordering: .releasing)
        return true
    }
}
