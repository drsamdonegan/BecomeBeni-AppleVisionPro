#if canImport(VideoToolbox)
import CoreVideo
import XCTest
@testable import BeniCore

/// Decodes the recorded fixture through the real hardware decoder, fed the
/// same way the app is: fragment -> reassemble -> decode.
final class DecoderTests: XCTestCase {
    private func fixture() throws -> Data {
        let root = URL(fileURLWithPath: #filePath)
            .deletingLastPathComponent().deletingLastPathComponent()
            .deletingLastPathComponent().deletingLastPathComponent().deletingLastPathComponent()
        let url = root.appendingPathComponent("fixtures/testsrc_640x480_30fps.h265")
        guard FileManager.default.fileExists(atPath: url.path) else {
            throw XCTSkip("fixture clip missing at \(url.path)")
        }
        return try Data(contentsOf: url)
    }

    /// Groups NAL units into access units the same way bridge/benibridge/h265.py does.
    private func accessUnits(_ stream: Data) -> [Data] {
        var units: [Data] = []
        var current = Data()
        var seenVCL = false
        for nal in AnnexB.splitNALs(stream) {
            let type = AnnexB.nalType(nal)
            let firstSlice = AnnexB.isVCL(type) && nal.count > 2 && nal[nal.startIndex + 2] & 0x80 != 0
            let startsNew = seenVCL && ([32, 33, 34, 35, 39].contains(type) || firstSlice)
            if startsNew {
                units.append(current)
                current = Data()
                seenVCL = false
            }
            current.append(contentsOf: [0, 0, 0, 1])
            current.append(nal)
            if AnnexB.isVCL(type) { seenVCL = true }
        }
        if seenVCL { units.append(current) }
        return units
    }

    func testDecodesEveryFrameOfFixture() throws {
        let units = accessUnits(try fixture())
        XCTAssertEqual(units.count, 120)

        var reassembler = VideoReassembler()
        let decoder = HEVCDecoder()
        var decoded = 0
        for (i, unit) in units.enumerated() {
            let key = AnnexB.parseAccessUnit(unit).isKeyframe
            XCTAssertEqual(key, i % 30 == 0, "keyframe every 30 frames")
            for frag in VideoFragment.fragment(frameNo: UInt32(i + 1), data: unit, keyframe: key, bridgeRxUs: 0) {
                guard let frame = reassembler.push(frag) else { continue }
                let image = try decoder.decode(accessUnit: frame.data)
                XCTAssertEqual(CVPixelBufferGetWidth(image), 640)
                XCTAssertEqual(CVPixelBufferGetHeight(image), 480)
                XCTAssertEqual(CVPixelBufferGetPixelFormatType(image), kCVPixelFormatType_32BGRA)
                decoded += 1
            }
        }
        XCTAssertEqual(decoded, 120)
        XCTAssertEqual(decoder.width, 640)
        XCTAssertEqual(decoder.height, 480)
    }

    func testDeltaFrameBeforeKeyframeThrows() throws {
        let units = accessUnits(try fixture())
        let decoder = HEVCDecoder()
        XCTAssertThrowsError(try decoder.decode(accessUnit: units[1])) { error in
            XCTAssertEqual(error as? HEVCDecoder.DecodeError, .noParameterSets)
        }
    }

    func testRecoversAfterInvalidate() throws {
        let units = accessUnits(try fixture())
        let decoder = HEVCDecoder()
        _ = try decoder.decode(accessUnit: units[0])
        decoder.invalidate()
        XCTAssertThrowsError(try decoder.decode(accessUnit: units[1]))
        XCTAssertNoThrow(try decoder.decode(accessUnit: units[30]))
    }
}
#endif
