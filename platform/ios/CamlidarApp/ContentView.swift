import SwiftUI
import CamlidarKit

/// Skeleton status screen: proves the C++ core is alive on this device.
/// Capture UI replaces this in the capture increment.
struct ContentView: View {
    private let core = CamlidarCore()

    var body: some View {
        VStack(spacing: 12) {
            Text("Camlidar")
                .font(.headline)
            Text("core \(core.version())")
                .font(.subheadline)
            Text("backend: \(core.backendName())")
                .font(.subheadline)
            Text("memory budget: \(core.memoryBudgetMB()) MiB")
                .font(.subheadline)
        }
        .padding()
    }
}
