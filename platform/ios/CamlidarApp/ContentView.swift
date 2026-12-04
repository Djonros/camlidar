import SwiftUI
import CamlidarKit
import UniformTypeIdentifiers

/// Skeleton status screen plus the license section (docs/monetization.md):
/// device code to email the owner, import of the emailed .license file via
/// the system file picker, and the current entitlement state. Capture UI
/// replaces this in the capture increment.
struct ContentView: View {
    @StateObject private var core = StatusModel()
    @StateObject private var licenses = LicenseManager()
    @State private var showingImporter = false

    var body: some View {
        VStack(spacing: 12) {
            Text("Camlidar")
                .font(.headline)
            Text("core \(core.version)")
                .font(.subheadline)
            Text("backend: \(core.backendName)")
                .font(.subheadline)
            Text("memory budget: \(core.memoryBudgetMB) MiB")
                .font(.subheadline)

            Text("License")
                .font(.title3)
                .padding(.top, 12)
            Text(licenses.statusText)
                .font(.subheadline)
            Text("your device code:")
                .font(.caption)
            Text(licenses.displayCode)
                .font(.body.monospaced())
                .textSelection(.enabled)
            Button("Import license file…") {
                showingImporter = true
            }
            if let message = licenses.message {
                Text(message)
                    .font(.caption)
                    .foregroundStyle(.secondary)
            }
        }
        .padding()
        .fileImporter(
            isPresented: $showingImporter,
            allowedContentTypes: [.data, .item],
            allowsMultipleSelection: false
        ) { result in
            switch result {
            case .success(let urls):
                guard let url = urls.first else { return }
                let secured = url.startAccessingSecurityScopedResource()
                defer { if secured { url.stopAccessingSecurityScopedResource() } }
                if let data = try? Data(contentsOf: url) {
                    licenses.message = licenses.importLicense(data: data)
                } else {
                    licenses.message = "cannot read file"
                }
            case .failure:
                break
            }
        }
    }
}

/// Swift-side snapshot of the static core status values.
@MainActor
final class StatusModel: ObservableObject {
    @Published let version: String
    @Published let backendName: String
    @Published let memoryBudgetMB: Int

    init() {
        let bridge = CamlidarCore()
        version = bridge.version()
        backendName = bridge.backendName()
        memoryBudgetMB = bridge.memoryBudgetMB()
    }
}
