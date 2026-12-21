import ARKit
import Foundation
import QuartzCore
import simd

/// Head pose from ARKit. Only works while an immersive space is open.
final class HeadPose: @unchecked Sendable {
    private let lock = NSLock()
    private var session: ARKitSession?
    private var tracking: WorldTrackingProvider?

    /// A stopped provider cannot be run again, so each start makes new ones.
    func start() async {
        _ = await start(with: nil)
    }

    /// Run the optional provider in the same coordinate system as the head.
    /// If access is denied, keep world tracking for the camera alone.
    func start(with additional: (any DataProvider)?) async -> Bool {
        guard WorldTrackingProvider.isSupported, !Task.isCancelled else { return false }
        let newSession = ARKitSession()
        let newTracking = WorldTrackingProvider()
        let old = lock.withLock {
            let previous = session
            session = newSession
            tracking = newTracking
            return previous
        }
        old?.stop()
        do {
            var providers: [any DataProvider] = [newTracking]
            if let additional {
                let permissions = type(of: additional).requiredAuthorizations
                let result = await newSession.requestAuthorization(for: permissions)
                guard !Task.isCancelled, lock.withLock({ session === newSession }) else {
                    stop(ifCurrent: newSession)
                    return false
                }
                if permissions.allSatisfy({ result[$0] == .allowed }) { providers.append(additional) }
            }
            try await newSession.run(providers)
            if Task.isCancelled {
                stop(ifCurrent: newSession)
                return false
            }
            return additional == nil || providers.count == 2
        } catch {
            stop(ifCurrent: newSession)
            print("HeadPose: ARKit session failed: \(error)")
            return false
        }
    }

    func stop() {
        stop(ifCurrent: nil)
    }

    private func stop(ifCurrent expected: ARKitSession?) {
        let old = lock.withLock { () -> ARKitSession? in
            if let expected, session !== expected { return nil }
            let old = session
            session = nil
            tracking = nil
            return old
        }
        old?.stop()
    }

    /// World transform of the headset right now, or nil if tracking is not available.
    func transform() -> simd_float4x4? {
        lock.lock()
        let provider = tracking
        lock.unlock()
        guard let provider, provider.state == .running,
              let anchor = provider.queryDeviceAnchor(atTimestamp: CACurrentMediaTime()),
              anchor.isTracked else { return nil }
        return anchor.originFromAnchorTransform
    }

    /// Unit vector the head is facing, in world space.
    func forward() -> SIMD3<Double>? {
        guard let t = transform() else { return nil }
        let z = t.columns.2
        let forward = SIMD3<Double>(Double(-z.x), Double(-z.y), Double(-z.z))
        guard (0.99...1.01).contains(simd_length_squared(forward)) else { return nil }
        return forward
    }
}
