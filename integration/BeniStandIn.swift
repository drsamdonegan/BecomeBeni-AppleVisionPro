import AVFoundation
@testable import BeniCore
import CryptoKit
import Foundation
import Network

/// A stand-in Beni on this computer's UDP port 9007, for checking the headset's own link with no
/// robot: the device side of the owner session, status, camera, SD card, horn, voice and settings.
/// It speaks with a pairing made up for the test and never touches a network beyond this computer.
final class BeniStandIn: @unchecked Sendable {
    struct Word { let at: Double, value: UInt64 }

    let queue = DispatchQueue(label: "standin")
    let identity: BeniOwnerIdentity
    private let deviceKey = Curve25519.KeyAgreement.PrivateKey()
    // what arrived, for the checks
    private(set) var words: [Word] = []
    private(set) var requests: [String] = []
    private(set) var talkFrames = 0
    private(set) var badTalk = 0
    private(set) var left = false
    private(set) var micOn = false
    private(set) var recording = false
    private var recordedAt = 0.0

    private var listener: NWListener!
    private var peer: NWConnection?
    private var ucp: UcpEndpoint?
    private var parser = MZU.Parser()
    private var keymap: [UInt64: String] = [:]
    private var channel: BeniSecureChannel?
    private var pendingChannel: BeniSecureChannel?
    private var ready = false
    private var sn: UInt32 = 1
    private var timer: DispatchSourceTimer?
    private var step = 0
    private let pictures: [[UInt8]]
    private var picture = 0
    private let sound: VoiceCodec.Encoder
    private var phase: Float = 0

    static var now: Double { Double(DispatchTime.now().uptimeNanoseconds) / 1e9 }

    init(pictures data: Data) throws {
        identity = try BeniOwnerIdentity(privateKey: Array(Curve25519.KeyAgreement.PrivateKey().rawRepresentation),
                                         pairID: BeniLinkSession.systemRandom(16),
                                         devicePublicKey: Array(deviceKey.publicKey.rawRepresentation))
        pictures = Self.units([UInt8](data))
        sound = try VoiceCodec.Encoder(sampleRate: 48_000)
        let parameters = NWParameters.udp
        parameters.requiredLocalEndpoint = .hostPort(host: "127.0.0.1", port: 9007)
        listener = try NWListener(using: parameters)
        listener.newConnectionHandler = { [weak self] c in self?.take(c) }
        listener.start(queue: queue)
        let t = DispatchSource.makeTimerSource(queue: queue)
        t.schedule(deadline: .now(), repeating: .milliseconds(10), leeway: .milliseconds(1))
        t.setEventHandler { [weak self] in self?.tick() }
        t.resume()
        timer = t
    }

    /// Access units: a new one starts at each parameter set or first slice of a picture.
    static func units(_ b: [UInt8]) -> [[UInt8]] {
        var starts: [Int] = [], i = 0
        while i + 4 < b.count {
            if b[i] == 0 && b[i + 1] == 0 && b[i + 2] == 1 { starts.append(i); i += 3 } else { i += 1 }
        }
        var out: [[UInt8]] = [], now: [UInt8] = [], hasSlice = false
        for (n, s) in starts.enumerated() {
            let nal = Array(b[(s + 3)..<(n + 1 < starts.count ? starts[n + 1] : b.count)])
            let type = (nal[0] >> 1) & 0x3F
            if hasSlice && (type >= 32 || nal[2] & 0x80 != 0) { out.append(now); now = []; hasSlice = false }
            now += [0, 0, 0, 1] + nal
            if type < 32 { hasSlice = true }
        }
        if hasSlice { out.append(now) }
        return out
    }

    private func take(_ c: NWConnection) {
        peer?.cancel()
        peer = c
        left = false
        ready = false
        channel = nil
        parser = MZU.Parser()
        keymap = [:]
        let u = UcpEndpoint(send: { [weak c] bytes in c?.send(content: Data(bytes), completion: .idempotent) },
                            clock: { Self.now })
        u.onStream = { [unowned self] in stream($0) }
        u.onHB = { [unowned self] body in
            guard body.count == 8 else { return }
            words.append(Word(at: Self.now, value: body.enumerated().reduce(UInt64(0)) { $0 | UInt64($1.element) << (8 * UInt64($1.offset)) }))
        }
        ucp = u
        c.start(queue: queue)
        receive(c)
    }

    private func receive(_ c: NWConnection) {
        c.receiveMessage { [weak self] data, _, _, error in
            guard let self, self.peer === c else { return }
            if let data {
                let d = [UInt8](data)
                if d == UCP.sync {
                    if self.ucp?.connected != true { self.ucp?.receive(UCP.ack) }
                    c.send(content: Data(UCP.ack), completion: .idempotent)
                } else {
                    if d == UCP.leave { self.left = true; self.ready = false }
                    self.ucp?.receive(d)
                }
            }
            if error == nil { self.receive(c) }
        }
    }

    private func zsend(_ batch: [UInt8]) { ucp?.write(MZU.data(gen: 1, batch: batch)) }
    private func put(_ topic: String, _ payload: [UInt8]) {
        zsend(Zenoh.frame(sn: sn, Zenoh.put(key: topic, payload: payload)))
        sn += 1
    }

    private func publish(_ topic: String, seq: UInt32 = 0, _ data: [UInt8]) {
        guard ready, let channel,
              let record = try? channel.seal(Protobuf.wrapRequest(seq: seq, data: data), aadSuffix: BeniEnvelope.aadSuffix(topic))
        else { return }
        put(topic, BeniEnvelope.sealed(record))
    }

    private func stream(_ data: [UInt8]) {
        for item in parser.feed(data) where item.type == MZU.dataType {
            for m in (try? Zenoh.parseBatch(item.batch ?? [], keymap: &keymap)) ?? [] {
                switch m {
                case .initSyn: zsend([Zenoh.tInit | Zenoh.fA, Zenoh.proto, 0x01, 0x07] + zbytes([1, 2, 3]))
                case .openSyn: zsend([Zenoh.tOpen | Zenoh.fA] + zint(10_000) + zint(0))
                case let .put(key, _, payload): try? sample(key, payload)
                default: break
                }
            }
        }
    }

    private func sample(_ topic: String, _ payload: [UInt8]) throws {
        let envelope = try BeniEnvelope.parse(payload)
        if topic == BeniLinkSession.securityTopicApp {
            switch envelope {
            case .control(let body):
                let c = try BeniSecure.controlDecode(body)
                let nonce = BeniLinkSession.systemRandom(32), sid = BeniLinkSession.systemRandom(8)
                let devPub = Array(deviceKey.publicKey.rawRepresentation)
                let k = try BeniSecure.derive(ch: BeniSecure.chZenoh, privateKey: deviceKey, pairID: c.pairID, reqID: c.reqID,
                                              appPub: identity.publicKey, devPub: devPub, appNonce: c.payload, devNonce: nonce,
                                              sessionID: sid, peerPub: identity.publicKey)
                channel = BeniSecureChannel(ch: BeniSecure.chZenoh, role: 1, pairID: c.pairID, reqID: c.reqID,
                                            sessionID: sid, th: k.th, kApp: k.kApp, kDev: k.kDev)
                put(BeniLinkSession.securityTopicDevice, BeniEnvelope.control(try BeniSecure.controlEncode(
                    type: BeniSecure.helloDevice, pairID: c.pairID, reqID: c.reqID, payload: nonce + sid)))
            case .sealed(let record):
                guard let channel else { return }
                let c = try BeniSecure.controlDecode(try channel.open(record, aadSuffix: BeniEnvelope.aadSuffix(topic)))
                guard c.payload == channel.th else { return }
                let reply = try BeniSecure.controlEncode(type: BeniSecure.confirmDevice, pairID: c.pairID, reqID: c.reqID, payload: channel.th)
                put(BeniLinkSession.securityTopicDevice, BeniEnvelope.sealed(
                    try channel.seal(reply, aadSuffix: BeniEnvelope.aadSuffix(BeniLinkSession.securityTopicDevice))))
                ready = true
            }
            return
        }
        guard case .sealed(let record) = envelope, let channel else { return }
        let m = try Protobuf.parseMessage(try channel.open(record, aadSuffix: BeniEnvelope.aadSuffix(topic)))
        if topic == "app/data/audio/playback_data" {
            if let opus = m.data[8]?.data, BeniOpus.isFrame(opus) { talkFrames += 1 } else { badTalk += 1 }
            return
        }
        requests.append(topic)
        if topic.contains("audio/op") {
            micOn = m.data[1]?.uint == 0
            publish("device/cmd/audio/op_rsp", seq: m.seq, Protobuf.u32(1, 0))
        } else if topic.contains("speaker/play") {
            publish("device/cmd/speaker/play_rsp", seq: m.seq, Protobuf.u32(1, 0))
        } else if topic.contains("camera/record") {
            let start = m.data[1]?.uint == 1
            publish("device/cmd/camera/record_rsp", seq: m.seq, Protobuf.u32(1, start ? 1 : 2)
                    + Protobuf.u32(2, m.data[2]?.uint ?? 0) + Protobuf.u32(3, 0) + Protobuf.u32(4, start ? 2 : 0))
            recording = start
            recordedAt = Self.now
        } else if topic.contains("parameter/query") {
            publish("device/cmd/parameter/query_rsp", seq: m.seq, Protobuf.u32(3, 0) + Protobuf.f32(5, 2))
        } else if topic.contains("vt/status") {
            publish("device/cmd/vt/status_rsp", seq: m.seq, Protobuf.u32(1, 2))
        }
    }

    private static func zigzag(_ v: Int) -> UInt64 { UInt64(bitPattern: Int64((v << 1) ^ (v >> 63))) }

    private func tick() {
        ucp?.tick()
        guard ready else { return }
        step += 1
        if step % 5 == 0 {
            let u = Protobuf.u32
            publish(BeniStatus.robotTopic, u(1, 3) + u(2, 0) + u(5, Self.zigzag(0)) + u(6, 0) + u(7, 0) + u(8, 200) + u(9, 2) + u(10, 0))
        }
        if step % 20 == 0 {
            let u = Protobuf.u32
            publish(BeniStatus.modeTopic, u(1, 1) + u(2, 0) + u(4, 0) + u(5, 0) + Protobuf.bytes(7, [0, 0, 0, UInt8((words.last?.value ?? 0) >> 54 & 3)] + [UInt8](repeating: 0, count: 10)) + u(8, 0) + u(9, 0))
        }
        if step % 50 == 0 {
            let u = Protobuf.u32
            publish(BeniStatus.powerTopic, u(1, 84) + u(2, 0) + u(3, 0))
            publish(BeniRecorder.cameraTopic, u(26, recording ? 1 : 0) + u(27, 2) + u(19, recording ? UInt64(Self.now - recordedAt) : 0))
            publish(BeniRecorder.storageTopic, u(3, 1_000_000) + u(4, 60_000_000) + u(5, 1) + u(6, 1) + u(10, 0) + u(12, 0) + u(13, 0))
        }
        if step % 3 == 0, !pictures.isEmpty {
            media(UCP.subVideo, pictures[picture])
            picture = (picture + 1) % pictures.count
        }
        if micOn && step % 2 == 0, let p = sound.input.floatChannelData?[0] {
            for i in 0..<960 { p[i] = 0.2 * sin(phase); phase += 2 * .pi * 440 / 48_000 }
            phase = phase.truncatingRemainder(dividingBy: 2 * .pi)
            if let opus = try? sound.encode() { media(UCP.subAudio, [UInt8](opus)) }
        }
    }

    private func media(_ sub: Int, _ data: [UInt8]) {
        for i in stride(from: 0, to: data.count, by: UCP.mss) {
            let end = min(i + UCP.mss, data.count)
            ucp?.send(UCP.segment(Array(data[i..<end]), flags: UInt8(sub << 2) | (end < data.count ? UCP.fMore : 0),
                                  sn: 0, una: ucp?.rcvNxt ?? 0, ts: 0))
        }
    }
}
