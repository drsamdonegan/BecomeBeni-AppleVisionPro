import Foundation

/// H.265 Annex-B parsing: start-code splitting, parameter sets, and conversion
/// to the length-prefixed form VideoToolbox wants.
public enum AnnexB {
    public static let nalVPS: UInt8 = 32
    public static let nalSPS: UInt8 = 33
    public static let nalPPS: UInt8 = 34
    public static let nalAUD: UInt8 = 35

    public static func nalType(_ nal: Data) -> UInt8 {
        guard let first = nal.first else { return 63 }
        return (first >> 1) & 0x3F
    }

    public static func isVCL(_ type: UInt8) -> Bool { type < 32 }
    public static func isIRAP(_ type: UInt8) -> Bool { type >= 16 && type <= 23 }

    /// Splits an Annex-B byte stream into NAL units without start codes.
    public static func splitNALs(_ stream: Data) -> [Data] {
        let bytes = [UInt8](stream)
        let n = bytes.count
        var nals: [Data] = []
        var starts: [(code: Int, payload: Int)] = []
        var i = 0
        while i + 2 < n {
            if bytes[i] == 0 && bytes[i + 1] == 0 && bytes[i + 2] == 1 {
                starts.append((i, i + 3))
                i += 3
            } else {
                i += 1
            }
        }
        for (k, s) in starts.enumerated() {
            var end = k + 1 < starts.count ? starts[k + 1].code : n
            if k + 1 < starts.count {
                // Strip the zero bytes that belong to the next (4-byte) start code.
                while end > s.payload && bytes[end - 1] == 0 { end -= 1 }
            }
            if end > s.payload {
                nals.append(Data(bytes[s.payload..<end]))
            }
        }
        return nals
    }

    public struct ParameterSets: Equatable, Sendable {
        public var vps: Data
        public var sps: Data
        public var pps: Data
        public init(vps: Data, sps: Data, pps: Data) {
            self.vps = vps
            self.sps = sps
            self.pps = pps
        }
    }

    public struct AccessUnit: Equatable {
        /// VPS, SPS and PPS if this access unit carried all three.
        public var parameterSets: ParameterSets?
        /// Slice and SEI NAL units, each prefixed by a 4-byte big-endian length.
        public var sampleData: Data
        public var isKeyframe: Bool
    }

    /// Parses one access unit (as delivered by `VideoReassembler`).
    public static func parseAccessUnit(_ annexB: Data) -> AccessUnit {
        var vps: Data?
        var sps: Data?
        var pps: Data?
        var sample = Data()
        var key = false
        for nal in splitNALs(annexB) {
            let type = nalType(nal)
            switch type {
            case nalVPS: vps = nal
            case nalSPS: sps = nal
            case nalPPS: pps = nal
            case nalAUD: continue
            default:
                if isVCL(type) && isIRAP(type) { key = true }
                var length = UInt32(nal.count).bigEndian
                withUnsafeBytes(of: &length) { sample.append(contentsOf: $0) }
                sample.append(nal)
            }
        }
        var sets: ParameterSets?
        if let v = vps, let s = sps, let p = pps {
            sets = ParameterSets(vps: v, sps: s, pps: p)
        }
        return AccessUnit(parameterSets: sets, sampleData: sample, isKeyframe: key)
    }
}
