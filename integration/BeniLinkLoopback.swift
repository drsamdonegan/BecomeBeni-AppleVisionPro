import BeniCore
import CoreGraphics
import Foundation

// The headset's whole link (BeniEngine: session, control loop, camera, horn, moves, recording and
// voice) against a stand-in Beni on this computer. With --serve it only runs the stand-in, for the
// app in the simulator, and writes the made-up pairing to the path given.
@main struct BeniLinkLoopback {
    final class Seen: @unchecked Sendable {
        private let lock = NSLock()
        private var snapshot = BeniDirectEngine.Snapshot(), all: [[String]] = [], sound = 0, shown = 0
        func put(_ s: BeniDirectEngine.Snapshot) { lock.withLock { snapshot = s } }
        func put(_ n: BeniDirectEngine.News) {
            lock.withLock {
                switch n {
                case .actions(let f), .record(let f): all.append(f)
                case .heard(let d): if VoiceCodec.isVoicePacket(d) { sound += 1 }
                case .speeds: break
                }
            }
        }
        func picture() { lock.withLock { shown += 1 } }
        var now: BeniDirectEngine.Snapshot { lock.withLock { snapshot } }
        var news: [[String]] { lock.withLock { all } }
        var heard: Int { lock.withLock { sound } }
        var pictures: Int { lock.withLock { shown } }
        var move: String { lock.withLock { all.last { $0[0] == "actions" }?[2] ?? "" } }
        var card: String { lock.withLock { all.last { $0[0] == "record" }?[2] ?? "" } }
    }

    static func main() async throws {
        setvbuf(stdout, nil, _IOLBF, 0)
        let args = CommandLine.arguments
        let beni = try BeniStandIn(pictures: try Data(contentsOf: URL(fileURLWithPath: args[1])))
        if let i = args.firstIndex(of: "--serve") {
            try beni.identity.json.write(to: URL(fileURLWithPath: args[i + 1]))
            print("stand-in Beni on 127.0.0.1:9007")
            var told = 0
            while true {
                try await Task.sleep(for: .seconds(1))
                let (r, w, t) = beni.queue.sync { (beni.requests, beni.words.count, beni.talkFrames) }
                for line in r.dropFirst(told) { print(line) }
                told = r.count
                print("words \(w) talk \(t)")
            }
        }
        let seen = Seen()
        var c = BeniDirectEngine.Choices()
        let engine = BeniDirectEngine(identity: beni.identity, host: "127.0.0.1", choices: c, publish: { seen.put($0) },
                                      tell: { seen.put($0) }, show: { _ in seen.picture() })
        var failures = 0, index: UInt64 = 0, push: (left: Int, right: Int)?, ask: FPVAction??, once: FPVAction?

        func say(_ ok: Bool, _ what: String) { print("\(ok ? "ok  " : "FAIL") \(what)"); if !ok { failures += 1 } }
        /// The head pose every 11 ms, as the headset's frames give it, until `done` or the time is up.
        func run(_ seconds: Double, until done: () -> Bool = { false }) async -> Bool {
            let end = BeniStandIn.now + seconds
            while BeniStandIn.now < end {
                index += 1
                var a: BeniMoves.Ask?
                if let one = once { a = .init(index: index, action: one); once = nil }
                else if let menu = ask { a = .init(index: index, action: menu) }
                engine.pose(at: BeniStandIn.now, pitchTenths: 0, yawTenths: 0, push: a == nil ? push : nil, ask: a)
                try? await Task.sleep(for: .milliseconds(11))
                if done() { return true }
            }
            return false
        }
        func words(since t: Double) -> [BeniStandIn.Word] { beni.queue.sync { beni.words.filter { $0.at >= t } } }
        func wheels(_ w: UInt64) -> [Int] { [Int(w & 0x7FF) - 1000, Int(w >> 11 & 0x7FF) - 1000] }

        engine.start()
        say(await run(5) { seen.now.ready }, "secure session with the stand-in")
        say(words(since: 0).isEmpty, "nothing sent that could move Beni before Begin")
        engine.begin()
        say(await run(8) { seen.now.state == .running }, "following after Begin (\(seen.now.detail))")
        say(await run(2) { seen.pictures > 20 }, "pictures decoded: \(seen.pictures)")

        once = .horn
        say(await run(1) { seen.news.contains { $0.count == 4 && $0[2] == "horn" && $0[3] == "requested" } }, "horn answered")
        _ = await run(0.2)
        say(beni.queue.sync { beni.requests.filter { $0.contains("speaker/play") }.count } == 1, "one horn request reached Beni")

        say(await run(3) { seen.card == "ready" }, "SD card ready (\(seen.card))")
        engine.record(start: true)
        say(await run(3) { seen.card == "recording" }, "recording to SD")
        engine.record(start: false)
        say(await run(3) { seen.card == "ready" }, "recording ended")

        c.voice = .init(listen: true)
        engine.choose(c)
        say(await run(3) { seen.heard > 25 }, "Beni's sound arrives: \(seen.heard) packets")
        c.voice = .init(listen: true, mic: .open, talk: 1)
        engine.choose(c)
        _ = await run(0.2)
        let mic = try VoiceCodec.Encoder(sampleRate: 48_000)
        for _ in 0..<50 { engine.say(try mic.encode(), talk: 1); _ = await run(0.02) }
        _ = await run(0.3)
        let (said, bad) = beni.queue.sync { (beni.talkFrames, beni.badTalk) }
        say(said >= 35 && bad == 0, "talk reaches Beni's speaker: \(said) of 50 packets")

        push = (120, 120)
        var t = BeniStandIn.now
        _ = await run(1)
        say(words(since: t).contains { wheels($0.value)[0] > 0 }, "a push drives")
        push = nil
        engine.letGo()
        _ = await run(0.04)
        t = BeniStandIn.now
        _ = await run(0.5)
        say(words(since: t).count > 20 && words(since: t).allSatisfy { wheels($0.value) == [0, 0] }, "wheels at zero right after the hands let go")

        for move in [FPVAction.jump, .left] {
            ask = .some(nil)
            say(await run(8) { seen.move == "ready" }, "Moves ready for \(move.title) (\(seen.move))")
            t = BeniStandIn.now
            once = move
            _ = await run(1)
            let bits = words(since: t).map { $0.value >> 50 & 0xF }.filter { $0 != 0 }
            let want: UInt64 = move == .jump ? 1 : 6
            say(bits.count == (move == .jump ? 10 : 9) && Set(bits) == [want], "\(move.title): \(bits.count) heartbeats, bits \(Set(bits))")
        }
        say(await run(8) { seen.move == "ready" }, "ready again after the flip")
        t = BeniStandIn.now
        once = .dance
        _ = await run(3.2)
        say(Set(words(since: t).map(\.value)).count > 10 && words(since: t).allSatisfy { $0.value >> 50 & 0x1F == 0 }, "dance moves the head only")
        ask = nil
        c.gear = 0
        engine.choose(c)
        say(await run(5) { seen.now.gear == 0 }, "Obstacle avoidance off")
        say(words(since: 0).allSatisfy { $0.value & (1 << 54 | 1 << 58 | 1 << 62) == 0 }, "the gear is 0 or 2, bits 58 and 62 never set")
        say(words(since: 0).contains { $0.value >> 54 & 3 == 2 && wheels($0.value)[0] > 0 }, "a push drives in Beni's sport gear")
        let gaps = zip(words(since: 0), words(since: 0).dropFirst()).map { $1.at - $0.at }.sorted()
        print(String(format: "     heartbeat gap median %.1f ms, longest %.1f ms", gaps[gaps.count / 2] * 1000, gaps.last! * 1000))

        t = BeniStandIn.now
        await withCheckedContinuation { go in engine.stop { go.resume() } }
        try await Task.sleep(for: .milliseconds(200))
        let (left, micOn) = beni.queue.sync { (beni.left, beni.micOn) }
        say(words(since: t).count > 20 && words(since: t).allSatisfy { wheels($0.value) == [0, 0] }, "Stop levels Beni first")
        say(!micOn, "Stop turns Beni's microphone off")
        say(left, "Stop closes the session")
        print(failures == 0 ? "PASS" : "\(failures) FAILED")
        exit(failures == 0 ? 0 : 1)
    }
}
