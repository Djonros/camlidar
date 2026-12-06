import SwiftUI
import CamlidarKit
import UniformTypeIdentifiers
import UIKit

/// The "email the owner" step of the license flow (docs/monetization.md):
/// recipient, subject and the ready-made request body the buyer only sends.
enum LicenseInvite {
    static let ownerEmail = "djonros@gmail.com"
    static let subject = "Camlidar license request"

    static func body(deviceCode: String, deviceDescription: String) -> String {
        return "Hello,\n\n" +
            "please send me a Camlidar license.\n\n" +
            "My device code:\n\(deviceCode)\n\n" +
            "Device: \(deviceDescription)\n\n" +
            "Thank you."
    }
}

/// Guided three-step license flow (docs/monetization.md): copy the device
/// code, email it to the owner (mailto with prefilled subject and body),
/// import the emailed .license via the system file picker or "Open in
/// Camlidar". Capture UI replaces this in the capture increment.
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

            Text("How to activate:")
                .font(.subheadline.weight(.semibold))
                .padding(.top, 4)
            Text("1. Copy your device code.")
                .font(.subheadline)
            Text("2. Email it to us - the button below opens a ready email.")
                .font(.subheadline)
            Text("3. Open the received .license file here.")
                .font(.subheadline)

            Text(licenses.displayCode)
                .font(.body.monospaced())
                .textSelection(.enabled)
            Button("Copy device code") {
                UIPasteboard.general.string = licenses.displayCode
                licenses.message = "device code copied"
            }
            Button("Email the code to us…") {
                openMailApp()
            }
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
                importFile(at: url)
            case .failure:
                break
            }
        }
        // The emailed .license opens straight in the app (Files/Mail
        // "Open in Camlidar"); the declared document type is in project.yml.
        .onOpenURL { url in
            importFile(at: url)
        }
    }

    private func importFile(at url: URL) {
        let secured = url.startAccessingSecurityScopedResource()
        defer { if secured { url.stopAccessingSecurityScopedResource() } }
        if let data = try? Data(contentsOf: url) {
            licenses.message = licenses.importLicense(data: data)
        } else {
            licenses.message = "cannot read file"
        }
    }

    private func openMailApp() {
        let device = "\(UIDevice.current.model) " +
            "(\(UIDevice.current.systemName) \(UIDevice.current.systemVersion))"
        var components = URLComponents()
        components.scheme = "mailto"
        components.path = LicenseInvite.ownerEmail
        components.queryItems = [
            URLQueryItem(name: "subject", value: LicenseInvite.subject),
            URLQueryItem(
                name: "body",
                value: LicenseInvite.body(
                    deviceCode: licenses.displayCode,
                    deviceDescription: device
                )
            ),
        ]
        // mailto is exempt from LSApplicationQueriesSchemes, so canOpenURL
        // also covers third-party mail clients (Gmail, Outlook); when it is
        // false no mail app exists and the buyer needs the raw address.
        guard let url = components.url,
              UIApplication.shared.canOpenURL(url) else {
            licenses.message = "no email app found - email the code to " +
                "\(LicenseInvite.ownerEmail)"
            return
        }
        UIApplication.shared.open(url)
    }
}

/// Swift-side snapshot of the static core status values.
@MainActor
final class StatusModel: ObservableObject {
    @Published var version: String
    @Published var backendName: String
    @Published var memoryBudgetMB: Int

    init() {
        let bridge = CamlidarCore()
        version = bridge.version()
        backendName = bridge.backendName()
        memoryBudgetMB = bridge.memoryBudgetMB()
    }
}
