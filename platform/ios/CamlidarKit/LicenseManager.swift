import Foundation

/// Swift wrapper over the CamlidarLicense ObjC++ shim: the email-a-.license
/// flow from docs/monetization.md. All methods hop to the main actor because
/// Entitlement is a single-threaded singleton (see Entitlement.h).
@MainActor
public final class LicenseManager: ObservableObject {
    @Published public private(set) var statusText: String = ""
    @Published public var message: String?

    public init() {
        CamlidarLicense.restoreAtStartup()
        refreshStatus()
    }

    /// Grouped device code to send to the license owner.
    public var displayCode: String {
        return CamlidarLicense.displayCode()
    }

    /// Imports emailed .license bytes; returns a user-facing message in the
    /// stored app language (L10n.load).
    public func importLicense(data: Data) -> String {
        let rc = CamlidarLicense.installWireBytes(data)
        let message: String
        let s = L10n.strings(L10n.load())
        switch rc {
        case 0:
            message = s.licenseInstalled
        case 1:
            message = s.notLicenseFile
        default:
            message = s.licenseRejected
        }
        refreshStatus()
        return message
    }

    public var hasLicense: Bool {
        return CamlidarLicense.hasLicense()
    }

    /// 0 when export would currently be allowed.
    public var checkExport: Int32 {
        return CamlidarLicense.checkExport()
    }

    private func refreshStatus() {
        let s = L10n.strings(L10n.load())
        if !CamlidarLicense.hasLicense() {
            statusText = s.noLicense
            return
        }
        let info = CamlidarLicense.info()
        let product: String
        switch info[1].intValue {
        case 0: product = s.productOneTime
        case 1: product = s.productSubscription
        default: product = s.productUnknown
        }
        let expiry: String
        if info[3].int64Value == 0 {
            expiry = s.noExpiry
        } else {
            let date = Date(timeIntervalSince1970: info[3].doubleValue)
            let formatter = DateFormatter()
            formatter.calendar = Calendar(identifier: .iso8601)
            formatter.locale = Locale(identifier: "en_US_POSIX")
            formatter.timeZone = TimeZone(secondsFromGMT: 0)
            formatter.dateFormat = "yyyy-MM-dd"
            expiry = L10n.sub(s.untilExpiry, formatter.string(from: date))
        }
        statusText = L10n.sub2(s.licensedLine, product, expiry)
    }
}
