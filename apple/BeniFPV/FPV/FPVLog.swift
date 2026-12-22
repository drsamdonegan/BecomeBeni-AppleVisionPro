import Foundation

/// The run log, on the headset: one text file per connection to Beni, the newest ten kept, shared
/// from Settings in the menu. It never holds pairing keys, sound or pictures. Writing happens on a
/// queue of its own, so nothing here can hold up driving.
final class FPVLog: @unchecked Sendable {
    static let shared = FPVLog()
    private static let kept = 10, limit = 8_000_000

    private let queue = DispatchQueue(label: "beni.log", qos: .utility)
    private var handle: FileHandle?
    private var written = 0
    private var early: [String] = []            // lines from before the first connection
    private let clock: DateFormatter = {
        let f = DateFormatter()
        f.locale = Locale(identifier: "en_US_POSIX")
        f.dateFormat = "HH:mm:ss.SSS"
        return f
    }()

    private static var folder: URL? {
        FileManager.default.urls(for: .applicationSupportDirectory, in: .userDomainMask).first?
            .appendingPathComponent("Runs", isDirectory: true)
    }

    /// The saved logs, newest first.
    static func files() -> [URL] {
        guard let folder, let all = try? FileManager.default.contentsOfDirectory(at: folder, includingPropertiesForKeys: nil)
        else { return [] }
        return all.filter { $0.lastPathComponent.hasPrefix("beni-fpv-") && $0.pathExtension == "txt" }
            .sorted { $0.lastPathComponent > $1.lastPathComponent }
    }

    /// A new file, with the app's version at the top.
    func begin() {
        queue.async { [self] in
            guard let folder = Self.folder else { return }
            try? handle?.close()
            handle = nil
            written = 0
            try? FileManager.default.createDirectory(at: folder, withIntermediateDirectories: true)
            for old in Self.files().dropFirst(Self.kept - 1) { try? FileManager.default.removeItem(at: old) }
            let name = DateFormatter()
            name.locale = Locale(identifier: "en_US_POSIX")
            name.dateFormat = "yyyy-MM-dd-HHmmss"
            let file = folder.appendingPathComponent("beni-fpv-\(name.string(from: .now)).txt")
            guard FileManager.default.createFile(atPath: file.path, contents: nil) else { return }
            handle = try? FileHandle(forWritingTo: file)
            let build = Bundle.main.object(forInfoDictionaryKey: "CFBundleVersion") as? String ?? "?"
            put("BecomeBeni build \(build)")
            early.forEach(put)
            early = []
        }
    }

    func add(_ line: String) {
        let at = Date.now
        queue.async { [self] in
            let text = "\(clock.string(from: at)) \(line)"
            if handle == nil { early = Array((early + [text]).suffix(50)) } else { put(text) }
        }
    }

    private func put(_ text: String) {
        guard let handle, written < Self.limit else { return }
        let data = Data((text + "\n").utf8)
        written += data.count
        try? handle.write(contentsOf: data)
    }
}
