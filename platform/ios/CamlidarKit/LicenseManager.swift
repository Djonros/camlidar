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

    /// Imports emailed .license bytes; returns a user-facing message.
    public func importLicense(data: Data) -> String {
        let rc = CamlidarLicense.installWireBytes(data)
        let message: String
        switch rc {
        case 0:
            message = "license installed, export unlocked"
        case 1:
            message = "not a Camlidar license file"
        default:
            message = "license rejected (wrong device, expired, or invalid)"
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
        if !CamlidarLicense.hasLicense() {
            statusText = "no license - export locked"
            return
        }
        let info = CamlidarLicense.info()
        let product: String
        switch info[1].intValue {
        case 0: product = "one-time"
        case 1: product = "subscription"
        default: product = "unknown"
        }
        let expiry: String
        if info[3].int64Value == 0 {
            expiry = "no expiry"
        } else {
            let date = Date(timeIntervalSince1970: info[3].doubleValue)
            let formatter = DateFormatter()
            formatter.calendar = Calendar(identifier: .iso8601)
            formatter.locale = Locale(identifier: "en_US_POSIX")
            formatter.timeZone = TimeZone(secondsFromGMT: 0)
            formatter.dateFormat = "yyyy-MM-dd"
            expiry = "until \(formatter.string(from: date))"
        }
        statusText = "licensed: \(product), \(expiry)"
    }
}
