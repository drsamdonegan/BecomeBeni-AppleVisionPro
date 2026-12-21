#if canImport(VideoToolbox)
import CoreMedia
import CoreVideo
import Foundation
import VideoToolbox

/// Hardware H.265 decoder tuned for delay: one frame in, one frame out, no reordering.
///
/// Feed it access units from `VideoReassembler`. It rebuilds its session when
/// the parameter sets change (for example on a resolution switch). Not
/// thread-safe: call it from one queue.
public final class HEVCDecoder {
    public enum DecodeError: Error, Equatable {
        case noParameterSets
        case formatDescription(OSStatus)
        case session(OSStatus)
        case blockBuffer(OSStatus)
        case sampleBuffer(OSStatus)
        case decode(OSStatus)
        case noImage
    }

    public private(set) var width = 0
    public private(set) var height = 0

    private var parameterSets: AnnexB.ParameterSets?
    private var format: CMVideoFormatDescription?
    private var session: VTDecompressionSession?
    private let pixelFormat: OSType

    /// `pixelFormat` defaults to BGRA so the frame can be copied straight into a Metal texture.
    public init(pixelFormat: OSType = kCVPixelFormatType_32BGRA) {
        self.pixelFormat = pixelFormat
    }

    deinit {
        invalidate()
    }

    public func invalidate() {
        if let s = session {
            VTDecompressionSessionInvalidate(s)
        }
        session = nil
        format = nil
        parameterSets = nil
    }

    /// Decodes one Annex-B access unit and returns the picture.
    public func decode(accessUnit: Data) throws -> CVPixelBuffer {
        let au = AnnexB.parseAccessUnit(accessUnit)
        if let sets = au.parameterSets, sets != parameterSets {
            try configure(sets)
        }
        guard let session, let format else { throw DecodeError.noParameterSets }
        guard !au.sampleData.isEmpty else { throw DecodeError.noImage }

        let sample = try makeSampleBuffer(au.sampleData, format: format)
        var image: CVPixelBuffer?
        var callbackStatus: OSStatus = noErr
        var info = VTDecodeInfoFlags()
        // No async flag: the handler runs before this call returns.
        let status = VTDecompressionSessionDecodeFrame(
            session, sampleBuffer: sample, flags: [], infoFlagsOut: &info
        ) { st, _, buffer, _, _ in
            callbackStatus = st
            image = buffer
        }
        guard status == noErr else { throw DecodeError.decode(status) }
        guard callbackStatus == noErr else { throw DecodeError.decode(callbackStatus) }
        guard let image else { throw DecodeError.noImage }
        return image
    }

    private func configure(_ sets: AnnexB.ParameterSets) throws {
        if let s = session {
            VTDecompressionSessionInvalidate(s)
            session = nil
        }
        let fmt = try HEVCDecoder.makeFormat(sets)
        let dims = CMVideoFormatDescriptionGetDimensions(fmt)

        let attrs: [CFString: Any] = [
            kCVPixelBufferPixelFormatTypeKey: pixelFormat,
            kCVPixelBufferMetalCompatibilityKey: true,
            kCVPixelBufferIOSurfacePropertiesKey: [String: Any](),
        ]
        var newSession: VTDecompressionSession?
        let status = VTDecompressionSessionCreate(
            allocator: kCFAllocatorDefault,
            formatDescription: fmt,
            decoderSpecification: nil,
            imageBufferAttributes: attrs as CFDictionary,
            outputCallback: nil,
            decompressionSessionOut: &newSession)
        guard status == noErr, let newSession else { throw DecodeError.session(status) }
        VTSessionSetProperty(newSession, key: kVTDecompressionPropertyKey_RealTime, value: kCFBooleanTrue)

        session = newSession
        format = fmt
        parameterSets = sets
        width = Int(dims.width)
        height = Int(dims.height)
    }

    private static func makeFormat(_ sets: AnnexB.ParameterSets) throws -> CMVideoFormatDescription {
        let blobs = [[UInt8](sets.vps), [UInt8](sets.sps), [UInt8](sets.pps)]
        // Copy into stable heap buffers so the pointers stay valid for the call.
        let pointers: [UnsafeMutablePointer<UInt8>] = blobs.map { blob in
            let p = UnsafeMutablePointer<UInt8>.allocate(capacity: max(1, blob.count))
            p.initialize(from: blob, count: blob.count)
            return p
        }
        defer { pointers.forEach { $0.deallocate() } }
        let constPointers = pointers.map { UnsafePointer<UInt8>($0) }
        let sizes = blobs.map { $0.count }

        var fmt: CMFormatDescription?
        let status = CMVideoFormatDescriptionCreateFromHEVCParameterSets(
            allocator: kCFAllocatorDefault,
            parameterSetCount: 3,
            parameterSetPointers: constPointers,
            parameterSetSizes: sizes,
            nalUnitHeaderLength: 4,
            extensions: nil,
            formatDescriptionOut: &fmt)
        guard status == noErr, let fmt else { throw DecodeError.formatDescription(status) }
        return fmt
    }

    private func makeSampleBuffer(_ data: Data, format: CMVideoFormatDescription) throws -> CMSampleBuffer {
        var block: CMBlockBuffer?
        var status = CMBlockBufferCreateWithMemoryBlock(
            allocator: kCFAllocatorDefault,
            memoryBlock: nil,
            blockLength: data.count,
            blockAllocator: kCFAllocatorDefault,
            customBlockSource: nil,
            offsetToData: 0,
            dataLength: data.count,
            flags: kCMBlockBufferAssureMemoryNowFlag,
            blockBufferOut: &block)
        guard status == kCMBlockBufferNoErr, let block else { throw DecodeError.blockBuffer(status) }
        status = data.withUnsafeBytes { raw -> OSStatus in
            guard let base = raw.baseAddress else { return kCMBlockBufferBadPointerParameterErr }
            return CMBlockBufferReplaceDataBytes(
                with: base, blockBuffer: block, offsetIntoDestination: 0, dataLength: data.count)
        }
        guard status == kCMBlockBufferNoErr else { throw DecodeError.blockBuffer(status) }

        var sample: CMSampleBuffer?
        var size = data.count
        status = CMSampleBufferCreateReady(
            allocator: kCFAllocatorDefault,
            dataBuffer: block,
            formatDescription: format,
            sampleCount: 1,
            sampleTimingEntryCount: 0,
            sampleTimingArray: nil,
            sampleSizeEntryCount: 1,
            sampleSizeArray: &size,
            sampleBufferOut: &sample)
        guard status == noErr, let sample else { throw DecodeError.sampleBuffer(status) }
        return sample
    }
}
#endif
