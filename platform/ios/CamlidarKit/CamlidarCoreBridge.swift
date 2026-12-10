import Foundation

/// Swift facade over the camlidar_core static library.
///
/// Bridge status: this increment ships the static CamlidarCore.xcframework,
/// the license flow through the CamlidarLicense ObjC++ shim, and this
/// Swift-side API surface; direct Swift/C++ interop calls into the core are
/// wired in the capture increment after verification on a real Mac (exact
/// Xcode build settings must be confirmed there; fallback is a thin ObjC++
/// shim with the same Swift API, see docs/architecture.md).
public final class CamlidarCore {
    public init() {}

    /// Semantic version of the C++ core (matches CMake project version).
    public func version() -> String {
        return "0.1.25"
    }

    /// Active compute backend identifier. "cpu" until Metal compute lands;
    /// the real value comes from IComputeBackend::name() through the bridge.
    public func backendName() -> String {
        return "cpu"
    }

    /// Core memory budget: 40% of total device RAM, per product rules.
    /// iOS reports physical RAM through the bridge (os_proc_available_memory
    /// gives the app's allotment, not total RAM; total comes from
    /// ProcessInfo.physicalMemory here).
    public func memoryBudgetMB() -> Int {
        let totalBytes = ProcessInfo.processInfo.physicalMemory
        let budgetBytes = totalBytes / 100 * 40
        return Int(budgetBytes / 1024 / 1024)
    }
}
