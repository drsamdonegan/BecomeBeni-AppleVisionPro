import Foundation

/// Rebuilds H.265 access units from UDP fragments.
///
/// Rules (same as the Python reference in wire.py):
///  * a frame is delivered only when every fragment arrived;
///  * a newer frame starting abandons an incomplete older one;
///  * after any abandoned or skipped frame, nothing is delivered until the next
///    keyframe, because the decoder would show garbage.
public struct VideoReassembler {
    public struct Frame: Equatable {
        public let data: Data
        public let keyframe: Bool
        public let frameNo: UInt32
        public let bridgeRxUs: UInt64
        public let requestReceipt: Bool
    }

    public private(set) var waitingForKeyframe = true
    public private(set) var dropped = 0

    private var frameNo: UInt32?
    private var parts: [UInt16: Data] = [:]
    private var count: UInt16 = 0
    private var keyframe = false
    private var bridgeRxUs: UInt64 = 0
    private var requestReceipt = false
    private var lastDelivered: UInt32?

    public init() {}

    public mutating func push(_ frag: VideoFragment) -> Frame? {
        if let current = frameNo, frag.frameNo != current {
            if counterIsOlder(frag.frameNo, than: current) { return nil }
            abandon()
        }
        if let last = lastDelivered, !counterIsOlder(last, than: frag.frameNo) {
            return nil
        }
        if frameNo == nil {
            frameNo = frag.frameNo
            parts = [:]
            count = frag.fragCount
            keyframe = frag.keyframe
            bridgeRxUs = frag.bridgeRxUs
            requestReceipt = frag.requestReceipt
        }
        guard frag.fragCount == count, frag.bridgeRxUs == bridgeRxUs,
              frag.requestReceipt == requestReceipt, frag.keyframe == keyframe else {
            abandon()
            return nil
        }
        parts[frag.fragIndex] = frag.payload
        guard parts.count == Int(count), let number = frameNo else { return nil }

        var data = Data()
        for i in 0..<count {
            guard let part = parts[i] else { abandon(); return nil }
            data.append(part)
        }
        let isKey = keyframe
        let rx = bridgeRxUs
        frameNo = nil
        parts = [:]

        let gap = lastDelivered.map { number != $0 &+ 1 } ?? false
        lastDelivered = number
        if gap && !isKey { waitingForKeyframe = true }
        if waitingForKeyframe {
            guard isKey else {
                dropped += 1
                return nil
            }
            waitingForKeyframe = false
        }
        return Frame(data: data, keyframe: isKey, frameNo: number, bridgeRxUs: rx,
                     requestReceipt: requestReceipt)
    }

    /// Call when the decoder fails, so the stream restarts cleanly on a keyframe.
    public mutating func resync() {
        waitingForKeyframe = true
    }

    private mutating func abandon() {
        frameNo = nil
        parts = [:]
        dropped += 1
        waitingForKeyframe = true
    }
}
