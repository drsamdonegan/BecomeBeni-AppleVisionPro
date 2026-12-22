#if canImport(Accelerate) && canImport(CoreVideo)
import Accelerate
import CoreVideo
import Foundation

/// Measures how far each picture moved against the one before, by phase correlation of its left
/// and right halves (a port of the Mac's video_measure.HalfShift). Both halves moving the same way
/// is a turn or a tilt; the halves moving apart is Beni driving forward.
///
/// Pictures are measured at 384x288, the size the degrees per pixel were measured at, on their
/// middle 256 rows (the transform wants 256; the Mac used all 288). One thread at a time.
public final class BeniShiftMeter {
    public static let width = 384, height = 288
    static let rows = 256, half = 192

    private struct Spectrum { var re: [Float], im: [Float] }

    private let rowForward: vDSP_DFT_Setup, rowInverse: vDSP_DFT_Setup
    private let columnForward: vDSP_DFT_Setup, columnInverse: vDSP_DFT_Setup
    private let window: [Float]
    private var previous: [Spectrum]?
    private var small = [UInt8](repeating: 0, count: width * height * 4)

    public init?() {
        func plan(_ n: Int, _ direction: vDSP_DFT_Direction) -> vDSP_DFT_Setup? {
            vDSP_DFT_zop_CreateSetup(nil, vDSP_Length(n), direction)
        }
        guard let a = plan(Self.half, .FORWARD), let b = plan(Self.half, .INVERSE),
              let c = plan(Self.rows, .FORWARD), let d = plan(Self.rows, .INVERSE) else { return nil }
        (rowForward, rowInverse, columnForward, columnInverse) = (a, b, c, d)
        func hann(_ n: Int) -> [Float] {
            (0..<n).map { Float(0.5 - 0.5 * cos(2 * Double.pi * Double($0) / Double(n - 1))) }
        }
        let y = hann(Self.rows), x = hann(Self.half)
        window = y.flatMap { v in x.map { $0 * v } }
    }

    deinit {
        for setup in [rowForward, rowInverse, columnForward, columnInverse] { vDSP_DFT_DestroySetup(setup) }
    }

    /// The next picture starts a new chain (after a decode error or a gap).
    public func reset() { previous = nil }

    /// A decoded BGRA picture of any size, or nil for the first of a chain.
    public func measure(_ buffer: CVPixelBuffer) -> BeniShift? {
        guard CVPixelBufferGetPixelFormatType(buffer) == kCVPixelFormatType_32BGRA,
              CVPixelBufferLockBaseAddress(buffer, .readOnly) == kCVReturnSuccess else { reset(); return nil }
        defer { CVPixelBufferUnlockBaseAddress(buffer, .readOnly) }
        guard let base = CVPixelBufferGetBaseAddress(buffer) else { reset(); return nil }
        var from = vImage_Buffer(data: base, height: vImagePixelCount(CVPixelBufferGetHeight(buffer)),
                                 width: vImagePixelCount(CVPixelBufferGetWidth(buffer)),
                                 rowBytes: CVPixelBufferGetBytesPerRow(buffer))
        let scaled = small.withUnsafeMutableBytes { raw -> Bool in
            var to = vImage_Buffer(data: raw.baseAddress, height: vImagePixelCount(Self.height),
                                   width: vImagePixelCount(Self.width), rowBytes: Self.width * 4)
            return vImageScale_ARGB8888(&from, &to, nil, vImage_Flags(kvImageNoFlags)) == kvImageNoError
        }
        guard scaled else { reset(); return nil }
        // Brightness from blue, green, red (BT.601, as the Mac's grey pictures).
        var luma = [Float](repeating: 0, count: Self.width * Self.height)
        small.withUnsafeBufferPointer { p in
            var channel = [Float](repeating: 0, count: luma.count)
            for (offset, weight) in [(0, Float(0.114)), (1, 0.587), (2, 0.299)] {
                guard let start = p.baseAddress else { return }
                vDSP_vfltu8(start + offset, 4, &channel, 1, vDSP_Length(channel.count))
                var w = weight
                luma.withUnsafeMutableBufferPointer { l in
                    guard let out = l.baseAddress else { return }
                    vDSP_vsma(channel, 1, &w, out, 1, out, 1, vDSP_Length(l.count))
                }
            }
        }
        return measure(luma: luma)
    }

    /// 384x288 brightness values, row by row.
    func measure(luma: [Float]) -> BeniShift? {
        guard luma.count == Self.width * Self.height else { reset(); return nil }
        let now = [0, Self.half].map { spectrum(luma, column: $0) }
        defer { previous = now }
        guard let previous else { return nil }
        let l = correlate(previous[0], now[0]), r = correlate(previous[1], now[1])
        return BeniShift(dx: (l.dx + r.dx) / 2, dy: (l.dy + r.dy) / 2, expand: (r.dx - l.dx) / 2,
                         quality: min(l.quality, r.quality))
    }

    private func spectrum(_ luma: [Float], column: Int) -> Spectrum {
        let n = Self.rows * Self.half, top = (Self.height - Self.rows) / 2
        var part = [Float](repeating: 0, count: n)
        for y in 0..<Self.rows {
            let from = (y + top) * Self.width + column
            part.replaceSubrange(y * Self.half..<(y + 1) * Self.half, with: luma[from..<from + Self.half])
        }
        var mean: Float = 0
        vDSP_meanv(part, 1, &mean, vDSP_Length(n))
        var minus = -mean
        var level = [Float](repeating: 0, count: n), seen = level
        vDSP_vsadd(part, 1, &minus, &level, 1, vDSP_Length(n))
        vDSP_vmul(level, 1, window, 1, &seen, 1, vDSP_Length(n))
        return transform(Spectrum(re: seen, im: [Float](repeating: 0, count: n)), rowForward, columnForward,
                         rows: Self.rows, columns: Self.half)
    }

    /// Two-dimensional transform: every row, turned on its side, every row again. The result is on
    /// its side (columns x rows); running it once more the other way puts it back.
    private func transform(_ s: Spectrum, _ first: vDSP_DFT_Setup, _ second: vDSP_DFT_Setup,
                           rows: Int, columns: Int) -> Spectrum {
        func each(_ s: Spectrum, _ setup: vDSP_DFT_Setup, count: Int, length: Int) -> Spectrum {
            var out = Spectrum(re: [Float](repeating: 0, count: count * length),
                               im: [Float](repeating: 0, count: count * length))
            s.re.withUnsafeBufferPointer { re in s.im.withUnsafeBufferPointer { im in
                out.re.withUnsafeMutableBufferPointer { ore in out.im.withUnsafeMutableBufferPointer { oim in
                    guard let a = re.baseAddress, let b = im.baseAddress,
                          let c = ore.baseAddress, let d = oim.baseAddress else { return }
                    for i in 0..<count {
                        let at = i * length
                        vDSP_DFT_Execute(setup, a + at, b + at, c + at, d + at)
                    }
                } }
            } }
            return out
        }
        func turned(_ s: Spectrum) -> Spectrum {
            var out = s
            vDSP_mtrans(s.re, 1, &out.re, 1, vDSP_Length(columns), vDSP_Length(rows))
            vDSP_mtrans(s.im, 1, &out.im, 1, vDSP_Length(columns), vDSP_Length(rows))
            return out
        }
        return each(turned(each(s, first, count: rows, length: columns)), second, count: columns, length: rows)
    }

    /// The peak of the normalised cross spectrum: how far b's picture moved against a's.
    private func correlate(_ a: Spectrum, _ b: Spectrum) -> (dx: Double, dy: Double, quality: Double) {
        let n = a.re.count, w = Self.half, h = Self.rows
        var cross = Spectrum(re: [Float](repeating: 0, count: n), im: [Float](repeating: 0, count: n))
        for i in 0..<n {
            let re = b.re[i] * a.re[i] + b.im[i] * a.im[i], im = b.im[i] * a.re[i] - b.re[i] * a.im[i]
            let size = max((re * re + im * im).squareRoot(), 1e-9)
            cross.re[i] = re / size
            cross.im[i] = im / size
        }
        // On its side going in, upright coming out.
        let back = transform(cross, columnInverse, rowInverse, rows: w, columns: h).re
        var peak: Float = 0, at: vDSP_Length = 0
        vDSP_maxvi(back, 1, &peak, &at, vDSP_Length(n))
        let y = Int(at) / w, x = Int(at) % w
        func value(_ y: Int, _ x: Int) -> Double { Double(back[(y + h) % h * w + (x + w) % w]) }
        func sub(_ before: Double, _ here: Double, _ after: Double) -> Double {
            let d = before - 2 * here + after
            return abs(d) < 1e-12 ? 0 : 0.5 * (before - after) / d
        }
        var dx = Double(x) + sub(value(y, x - 1), value(y, x), value(y, x + 1))
        var dy = Double(y) + sub(value(y - 1, x), value(y, x), value(y + 1, x))
        if dx > Double(w) / 2 { dx -= Double(w) }
        if dy > Double(h) / 2 { dy -= Double(h) }
        return (dx, dy, Double(peak) / Double(n))
    }
}
#endif
