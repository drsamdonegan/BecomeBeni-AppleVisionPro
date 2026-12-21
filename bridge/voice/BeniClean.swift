// beni-clean: takes the fan out of Beni's microphone on the Mac, frame by frame.
//
// stdin, per frame:  u8 level (1 low: 85% wet, 2 high: 100% wet), u16 big-endian length, Opus (20 ms,
//                    48 kHz mono, as Beni sends it)
// stdout, per frame: u16 length (0: this frame could not be cleaned, send the original), Opus,
//                    f32 dBFS before, f32 dBFS after, f32 ms spent on this frame (all big-endian)
//
// Apple only: Opus decode and encode through AVAudioConverter, and Apple's voice isolation
// (AUSoundIsolation, as in FaceTime's Voice Isolation) in an AVAudioEngine manual render.
// --wav BEFORE AFTER also writes the decoded audio before and after (the offline tool).
// --check makes noisy synthetic speech, cleans it and prints the noise drop.
import AVFoundation
import Foundation

let rate = 48_000.0
let frame: AVAudioFrameCount = 960
let pcm = AVAudioFormat(standardFormatWithSampleRate: rate, channels: 1)!
let opus: AVAudioFormat = {
    var d = AudioStreamBasicDescription(mSampleRate: rate, mFormatID: kAudioFormatOpus, mFormatFlags: 0,
        mBytesPerPacket: 0, mFramesPerPacket: frame, mBytesPerFrame: 0, mChannelsPerFrame: 1,
        mBitsPerChannel: 0, mReserved: 0)
    return AVAudioFormat(streamDescription: &d)!
}()

func fail(_ text: String) -> Never {
    FileHandle.standardError.write(Data("beni-clean: \(text)\n".utf8))
    exit(1)
}

func convert(_ codec: AVAudioConverter, _ input: AVAudioBuffer, _ output: AVAudioBuffer) -> Bool {
    var given = false
    var error: NSError?
    let status = codec.convert(to: output, error: &error) { _, s in
        if given { s.pointee = .noDataNow; return nil }
        given = true
        s.pointee = .haveData
        return input
    }
    return error == nil && (status == .haveData || status == .inputRanDry)
}

final class Codec {
    let decoder = AVAudioConverter(from: opus, to: pcm)!
    let encoder: AVAudioConverter = {
        let c = AVAudioConverter(from: pcm, to: opus)!
        c.primeMethod = .none
        c.bitRate = 48_000
        return c
    }()

    func decode(_ packet: Data) -> AVAudioPCMBuffer? {
        guard !packet.isEmpty, packet.count <= 1500 else { return nil }
        let input = AVAudioCompressedBuffer(format: opus, packetCapacity: 1, maximumPacketSize: 1500)
        packet.copyBytes(to: input.data.assumingMemoryBound(to: UInt8.self), count: packet.count)
        input.packetCount = 1
        input.byteLength = UInt32(packet.count)
        input.packetDescriptions?[0] = AudioStreamPacketDescription(mStartOffset: 0,
            mVariableFramesInPacket: frame, mDataByteSize: input.byteLength)
        let out = AVAudioPCMBuffer(pcmFormat: pcm, frameCapacity: frame)!
        guard convert(decoder, input, out), out.frameLength > 0 else { return nil }
        if out.frameLength < frame {          // decoder priming: pad the first frame to 20 ms
            let p = out.floatChannelData![0]
            let n = Int(out.frameLength)
            let pad = Int(frame) - n
            memmove(p + pad, p, n * 4)
            for i in 0..<pad { p[i] = 0 }
            out.frameLength = frame
        }
        return out
    }

    func encode(_ buffer: AVAudioPCMBuffer) -> Data? {
        let out = AVAudioCompressedBuffer(format: opus, packetCapacity: 1,
                                          maximumPacketSize: max(encoder.maximumOutputPacketSize, 1500))
        guard convert(encoder, buffer, out), out.packetCount == 1, out.byteLength > 0 else { return nil }
        return Data(bytes: out.data, count: Int(out.byteLength))
    }
}

/// Voice isolation in a manual render: a source node plays the current 20 ms, the effect cleans it.
final class Isolation {
    let engine = AVAudioEngine()
    let effect: AVAudioUnitEffect
    var current: AVAudioPCMBuffer?
    let output = AVAudioPCMBuffer(pcmFormat: pcm, frameCapacity: frame)!
    var mix: AUParameter?

    init() throws {
        let desc = AudioComponentDescription(componentType: kAudioUnitType_Effect,
            componentSubType: kAudioUnitSubType_AUSoundIsolation, componentManufacturer: kAudioUnitManufacturer_Apple,
            componentFlags: 0, componentFlagsMask: 0)
        effect = AVAudioUnitEffect(audioComponentDescription: desc)
        try engine.enableManualRenderingMode(.offline, format: pcm, maximumFrameCount: frame)
        let source = AVAudioSourceNode(format: pcm) { [unowned self] _, _, count, list in
            let abl = UnsafeMutableAudioBufferListPointer(list)
            let out = abl[0].mData!.assumingMemoryBound(to: Float.self)
            let n = Int(count)
            if let b = self.current, let p = b.floatChannelData?[0] {
                let have = min(n, Int(b.frameLength))
                out.update(from: p, count: have)
                for i in have..<n { out[i] = 0 }
            } else {
                for i in 0..<n { out[i] = 0 }
            }
            return noErr
        }
        engine.attach(source)
        engine.attach(effect)
        engine.connect(source, to: effect, format: pcm)
        engine.connect(effect, to: engine.mainMixerNode, format: pcm)
        let params = effect.auAudioUnit.parameterTree?.allParameters ?? []
        mix = params.first { $0.displayName.lowercased().contains("wet") }
        // Sound to Isolate: voice (the unit's own default, 1)
        if let kind = params.first(where: { $0.displayName.lowercased().contains("isolate") }) { kind.value = 1 }
        try engine.start()
    }

    var latency: Double { effect.auAudioUnit.latency }

    func clean(_ input: AVAudioPCMBuffer, wet: Float) -> AVAudioPCMBuffer? {
        mix?.value = wet
        current = input
        output.frameLength = 0
        guard (try? engine.renderOffline(frame, to: output)) == .success, output.frameLength == frame else {
            return nil
        }
        return output
    }
}

func dbfs(_ b: AVAudioPCMBuffer) -> Float {
    guard let p = b.floatChannelData?[0], b.frameLength > 0 else { return -120 }
    var sum: Float = 0
    for i in 0..<Int(b.frameLength) { sum += p[i] * p[i] }
    let rms = (sum / Float(b.frameLength)).squareRoot()
    return rms > 0 ? max(-120, 20 * log10(rms)) : -120
}

final class Wav {
    let handle: FileHandle
    var bytes = 0
    init(_ path: String) {
        FileManager.default.createFile(atPath: path, contents: nil)
        guard let h = FileHandle(forWritingAtPath: path) else { fail("cannot write \(path)") }
        handle = h
        handle.write(Data(count: 44))
    }
    func add(_ b: AVAudioPCMBuffer) {
        var d = Data(capacity: Int(b.frameLength) * 2)
        let p = b.floatChannelData![0]
        for i in 0..<Int(b.frameLength) {
            var v = Int16(max(-1, min(1, p[i])) * 32767).littleEndian
            withUnsafeBytes(of: &v) { d.append(contentsOf: $0) }
        }
        handle.write(d)
        bytes += d.count
    }
    func close() {
        func le32(_ v: Int) -> Data { var x = UInt32(v).littleEndian; return Data(bytes: &x, count: 4) }
        func le16(_ v: Int) -> Data { var x = UInt16(v).littleEndian; return Data(bytes: &x, count: 2) }
        var h = Data("RIFF".utf8) + le32(36 + bytes) + Data("WAVEfmt ".utf8) + le32(16) + le16(1) + le16(1)
        h += le32(48_000) + le32(96_000) + le16(2) + le16(16) + Data("data".utf8) + le32(bytes)
        handle.seek(toFileOffset: 0)
        handle.write(h)
        handle.closeFile()
    }
}

func copy(_ b: AVAudioPCMBuffer) -> AVAudioPCMBuffer {
    let c = AVAudioPCMBuffer(pcmFormat: pcm, frameCapacity: frame)!
    c.frameLength = b.frameLength
    c.floatChannelData![0].update(from: b.floatChannelData![0], count: Int(b.frameLength))
    return c
}


// ---- the self-check: real synthetic speech (macOS say) over a fan ----------------------------------
func speech() -> [Float] {
    let path = NSTemporaryDirectory() + "beni-clean-check-\(getpid()).caf"
    let say = Process()
    say.executableURL = URL(fileURLWithPath: "/usr/bin/say")
    say.arguments = ["-o", path, "--data-format=LEF32@48000",
                     "Beni, turn left at the kitchen and then stop by the door. Can you hear me clearly now?"]
    try? say.run()
    say.waitUntilExit()
    defer { try? FileManager.default.removeItem(atPath: path) }
    guard say.terminationStatus == 0, let file = try? AVAudioFile(forReading: URL(fileURLWithPath: path)),
          let b = AVAudioPCMBuffer(pcmFormat: file.processingFormat, frameCapacity: AVAudioFrameCount(file.length)),
          (try? file.read(into: b)) != nil, let p = b.floatChannelData?[0] else { fail("no speech to test with") }
    return Array(UnsafeBufferPointer(start: p, count: Int(b.frameLength)))
}

func check() {
    let codec = Codec()
    guard let iso = try? Isolation() else { fail("voice isolation unavailable") }
    let words = speech()
    let lead = 48_000 * 2                                 // 2 s of fan, the speech, 1 s of fan
    let total = (lead + words.count + 48_000) / Int(frame)
    var seed: UInt32 = 7
    func noise() -> Float { seed = seed &* 1664525 &+ 1013904223; return Float(Int32(bitPattern: seed)) / Float(Int32.max) }
    var hum: Float = 0
    var dry: [Float] = [], wet: [Float] = [], ms: [Double] = []
    var floorBefore: [Float] = [], floorAfter: [Float] = []
    for n in 0..<total {
        let b = AVAudioPCMBuffer(pcmFormat: pcm, frameCapacity: frame)!
        b.frameLength = frame
        let p = b.floatChannelData![0]
        for i in 0..<Int(frame) {
            let k = n * Int(frame) + i
            let t = Float(k) / 48_000
            hum = 0.97 * hum + 0.03 * noise()
            var v = 0.05 * hum + 0.015 * noise() + 0.02 * sin(2 * .pi * 120 * t)    // the fan
            if k >= lead && k - lead < words.count { v += 0.5 * words[k - lead] }
            p[i] = v
        }
        guard let packet = codec.encode(b), let decoded = codec.decode(packet) else { fail("codec") }
        dry += Array(UnsafeBufferPointer(start: decoded.floatChannelData![0], count: Int(frame)))
        let start = DispatchTime.now().uptimeNanoseconds
        guard let out = iso.clean(decoded, wet: 100) else { fail("render") }
        ms.append(Double(DispatchTime.now().uptimeNanoseconds - start) / 1e6)
        wet += Array(UnsafeBufferPointer(start: out.floatChannelData![0], count: Int(frame)))
        if n > 25 && n * Int(frame) < lead - 4800 { floorBefore.append(dbfs(decoded)); floorAfter.append(dbfs(out)) }
    }
    func level(_ x: ArraySlice<Float>) -> Float {
        let rms = (x.reduce(0) { $0 + $1 * $1 } / Float(max(1, x.count))).squareRoot()
        return rms > 0 ? 20 * log10(rms) : -120
    }
    let delay = Int(iso.latency * 48_000)
    let speechBefore = level(dry[lead..<(lead + words.count)])
    let speechAfter = level(wet[(lead + delay)..<min(wet.count, lead + delay + words.count)])
    let before = floorBefore.sorted()[floorBefore.count / 2], after = floorAfter.sorted()[floorAfter.count / 2]
    let sorted = ms.sorted()
    print(String(format: "fan floor before %.1f dBFS, after %.1f dBFS, drop %.1f dB", before, after, before - after))
    print(String(format: "speech before %.1f dBFS, after %.1f dBFS (kept %.1f dB)", speechBefore, speechAfter,
                 speechAfter - speechBefore))
    print(String(format: "render median %.2f ms, max %.2f ms; voice isolation delay %.1f ms",
                 sorted[sorted.count / 2], sorted.last!, iso.latency * 1000))
}

// ---- the stream ---------------------------------------------------------------------------------
let args = CommandLine.arguments
if args.contains("--check") { check(); exit(0) }
var wavs: (Wav, Wav)?
if let i = args.firstIndex(of: "--wav"), i + 2 < args.count { wavs = (Wav(args[i + 1]), Wav(args[i + 2])) }

setvbuf(stdout, nil, _IOFBF, 1 << 16)
let codec = Codec()
let iso: Isolation
do { iso = try Isolation() } catch { fail("voice isolation unavailable: \(error)") }
FileHandle.standardError.write(Data("beni-clean ready latency \(iso.latency)\n".utf8))

func readExactly(_ n: Int) -> Data? {
    var out = Data()
    while out.count < n {
        let chunk = FileHandle.standardInput.readData(ofLength: n - out.count)
        if chunk.isEmpty { return nil }
        out.append(chunk)
    }
    return out
}

func be32(_ f: Float) -> Data { var x = f.bitPattern.bigEndian; return Data(bytes: &x, count: 4) }

while let head = readExactly(3) {
    let level = head[0]
    let length = Int(head[1]) << 8 | Int(head[2])
    guard length <= 1500, let packet = readExactly(length) else { break }
    let start = DispatchTime.now().uptimeNanoseconds
    var reply = Data([0, 0])
    var before: Float = -120, after: Float = -120
    if let decoded = codec.decode(packet) {
        before = dbfs(decoded)
        let dry = copy(decoded)
        let wet: Float = level >= 2 ? 100 : 85        // Low: 85% cleaned (was 60%)
        if let cleaned = iso.clean(decoded, wet: wet) {
            after = dbfs(cleaned)
            if let w = wavs { w.0.add(dry); w.1.add(cleaned) }
            if let encoded = codec.encode(cleaned), encoded.count < 65_536 {
                reply = Data([UInt8(encoded.count >> 8), UInt8(encoded.count & 255)]) + encoded
            }
        }
    }
    let ms = Float(Double(DispatchTime.now().uptimeNanoseconds - start) / 1e6)
    reply += be32(before) + be32(after) + be32(ms)
    reply.withUnsafeBytes { _ = fwrite($0.baseAddress, 1, reply.count, stdout) }
    fflush(stdout)
}
wavs?.0.close()
wavs?.1.close()
