import Foundation

/// Two-language support (RU/EN per owner decision), mirroring the Android
/// L10n.kt table. English is the source language; the choice persists in
/// UserDefaults (key "lang"); the system locale only sets the first-run
/// default. CamlidarKit owns the table because LicenseManager (status and
/// import messages) and the app target both need it.
public enum L10n {
    public enum Lang: String, CaseIterable {
        case en
        case ru
    }

    private static let defaultsKey = "lang"

    public static func load() -> Lang {
        if let stored = UserDefaults.standard.string(forKey: defaultsKey),
           let lang = Lang(rawValue: stored) {
            return lang
        }
        if Locale.preferredLanguages.first?.hasPrefix("ru") == true {
            return .ru
        }
        return .en
    }

    public static func save(_ lang: Lang) {
        UserDefaults.standard.set(lang.rawValue, forKey: defaultsKey)
    }



    public struct Strings {
        public let languageLabel: String
        public let coreLabel: String
        public let backendLabel: String
        public let memoryLabel: String
        public let licenseTitle: String
        public let noLicense: String
        public let licensedLine: String
        public let productOneTime: String
        public let productSubscription: String
        public let productUnknown: String
        public let noExpiry: String
        public let untilExpiry: String
        public let howToActivate: String
        public let step1CopyCode: String
        public let step2Email: String
        public let step3Import: String
        public let copyDeviceCode: String
        public let deviceCodeCopied: String
        public let emailTheCode: String
        public let noEmailApp: String
        public let importLicenseFile: String
        public let checkForUpdates: String
        public let licenseInstalled: String
        public let notLicenseFile: String
        public let licenseRejected: String
        public let cannotReadFile: String
        public let licenseRequestSubject: String
        public let licenseRequestBody: (String, String) -> String
    }
    public static func strings(_ lang: Lang) -> Strings {
        switch lang {
        case .ru:
            return Strings(
                languageLabel: "Язык",
                coreLabel: "ядро %s",
                backendLabel: "бэкенд: %s",
                memoryLabel: "память: %s МиБ",
                licenseTitle: "Лицензия",
                noLicense: "лицензии нет — экспорт закрыт",
                licensedLine: "лицензировано: %s, %s",
                productOneTime: "разовая",
                productSubscription: "подписка",
                productUnknown: "неизвестно",
                noExpiry: "без срока",
                untilExpiry: "до %s",
                howToActivate: "Как активировать:",
                step1CopyCode: "1. Скопируйте код устройства.",
                step2Email: "2. Отправьте его нам — кнопка ниже открывает готовое письмо.",
                step3Import: "3. Откройте полученный файл .license здесь.",
                copyDeviceCode: "Копировать код устройства",
                deviceCodeCopied: "код устройства скопирован",
                emailTheCode: "Отправить код письмом…",
                noEmailApp: "почтовое приложение не найдено — отправьте код на %s",
                importLicenseFile: "Импортировать файл лицензии…",
                checkForUpdates: "Проверить обновления",
                licenseInstalled: "лицензия установлена, экспорт разблокирован",
                notLicenseFile: "это не файл лицензии Camlidar",
                licenseRejected: "лицензия отклонена (другое устройство, истёк срок или недействительна)",
                cannotReadFile: "не удалось прочитать файл",
                licenseRequestSubject: "Запрос лицензии Camlidar",
                licenseRequestBody: { code, dev in
                    "Здравствуйте!\n\n" +
                        "прошу выслать мне лицензию Camlidar.\n\n" +
                        "Мой код устройства:\n\(code)\n\n" +
                        "Устройство: \(dev)\n\n" +
                        "Спасибо."
                }
            )
        case .en:
            return Strings(
                languageLabel: "Language",
                coreLabel: "core %s",
                backendLabel: "backend: %s",
                memoryLabel: "memory budget: %s MiB",
                licenseTitle: "License",
                noLicense: "no license - export locked",
                licensedLine: "licensed: %s, %s",
                productOneTime: "one-time",
                productSubscription: "subscription",
                productUnknown: "unknown",
                noExpiry: "no expiry",
                untilExpiry: "until %s",
                howToActivate: "How to activate:",
                step1CopyCode: "1. Copy your device code.",
                step2Email: "2. Email it to us - the button below opens a ready email.",
                step3Import: "3. Open the received .license file here.",
                copyDeviceCode: "Copy device code",
                deviceCodeCopied: "device code copied",
                emailTheCode: "Email the code to us…",
                noEmailApp: "no email app found - email the code to %s",
                importLicenseFile: "Import license file…",
                checkForUpdates: "Check for updates",
                licenseInstalled: "license installed, export unlocked",
                notLicenseFile: "not a Camlidar license file",
                licenseRejected: "license rejected (wrong device, expired, or invalid)",
                cannotReadFile: "cannot read file",
                licenseRequestSubject: "Camlidar license request",
                licenseRequestBody: { code, dev in
                    "Hello,\n\n" +
                        "please send me a Camlidar license.\n\n" +
                        "My device code:\n\(code)\n\n" +
                        "Device: \(dev)\n\n" +
                        "Thank you."
                }
            )
        }
    }

    public static func sub(_ template: String, _ arg: String) -> String {
        guard let first = template.range(of: "%s") else { return template }
        return template.replacingCharacters(in: first, with: arg)
    }

    public static func sub2(_ template: String, _ a: String, _ b: String) -> String {
        sub(sub(template, a), b)
    }
}