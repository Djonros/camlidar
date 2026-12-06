import SwiftUI
import CamlidarKit
import UniformTypeIdentifiers
import UIKit

/// The "email the owner" step of the license flow (docs/monetization.md):
/// recipient, subject and the ready-made request body the buyer only sends.
/// Mirrors the Android LicenseInvite: the English subject stays the owner's
/// mail-filter key, Russian buyers get the Russian subject.
enum LicenseInvite {
    static let ownerEmail = "djonros@gmail.com"
    static let subject = "Camlidar license request"
    static let subjectRu = "Запрос лицензии Camlidar"

    static func subject(_ lang: L10n.Lang) -> String {
        switch lang {
        case .ru: return subjectRu
        case .en: return subject
        }
    }

    static func body(lang: L10n.Lang, deviceCode: String, deviceDescription: String) -> String {
        return L10n.strings(lang).licenseRequestBody(deviceCode, deviceDescription)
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
    // App-wide language choice (RU/EN), persisted in UserDefaults (L10n).
    @State private var lang: L10n.Lang = L10n.load()

    var body: some View {
        let s = L10n.strings(lang)
        VStack(spacing: 12) {
            Text("Camlidar")
                .font(.headline)
            Text(L10n.sub(s.coreLabel, core.version))
                .font(.subheadline)
            Text(L10n.sub(s.backendLabel, core.backendName))
                .font(.subheadline)
            Text(L10n.sub(s.memoryLabel, String(core.memoryBudgetMB)))
                .font(.subheadline)

            Text(s.licenseTitle)
                .font(.title3)
                .padding(.top, 12)
            Text(licenses.statusText)
                .font(.subheadline)

            Text(s.howToActivate)
                .font(.subheadline.weight(.semibold))
                .padding(.top, 4)
            Text(s.step1CopyCode)
                .font(.subheadline)
            Text(s.step2Email)
                .font(.subheadline)
            Text(s.step3Import)
                .font(.subheadline)

            Text(licenses.displayCode)
                .font(.body.monospaced())
                .textSelection(.enabled)
            Button(s.copyDeviceCode) {
                UIPasteboard.general.string = licenses.displayCode
                licenses.message = s.deviceCodeCopied
            }
            Button(s.emailTheCode) {
                openMailApp()
            }
            Button(s.importLicenseFile) {
                showingImporter = true
            }
            if let message = licenses.message {
                Text(message)
                    .font(.caption)
                    .foregroundStyle(.secondary)
            }

            // Language toggle (RU/EN): switching recomposes every L10n
            // string in place; the choice persists via L10n.save.
            Text(s.languageLabel)
                .font(.subheadline.weight(.semibold))
                .padding(.top, 8)
            Picker(s.languageLabel, selection: $lang) {
                Text("English").tag(L10n.Lang.en)
                Text("Русский").tag(L10n.Lang.ru)
            }
            .pickerStyle(.segmented)
            .padding(.horizontal, 40)
            .onChange(of: lang) { newValue in
                L10n.save(newValue)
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
            licenses.message = L10n.strings(L10n.load()).cannotReadFile
        }
    }

    private func openMailApp() {
        let device = "\(UIDevice.current.model) " +
            "(\(UIDevice.current.systemName) \(UIDevice.current.systemVersion))"
        var components = URLComponents()
        components.scheme = "mailto"
        components.path = LicenseInvite.ownerEmail
        let s = L10n.strings(lang)
        components.queryItems = [
            URLQueryItem(name: "subject", value: LicenseInvite.subject(lang)),
            URLQueryItem(
                name: "body",
                value: LicenseInvite.body(
                    lang: lang,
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
            licenses.message = L10n.sub(
                s.noEmailApp,
                LicenseInvite.ownerEmail
            )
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
