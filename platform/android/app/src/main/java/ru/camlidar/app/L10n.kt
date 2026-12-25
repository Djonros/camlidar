package ru.camlidar.app

import android.content.Context

/**
 * Two-language support (RU/EN per owner decision): a single table of all
 * user-facing strings. English is the source language; Russian is the
 * second. The choice is stored in app-private prefs (key [KEY_LANG],
 * values "en"/"ru"); the system locale only sets the first-run default.
 *
 * Framework-free so JVM unit tests can pin both languages' text.
 */
object L10n {
    enum class Lang(val code: String) { EN("en"), RU("ru") }

    const val PREFS = "app_prefs"
    const val KEY_LANG = "lang"

    fun load(context: android.content.Context): Lang {
        val prefs = context.getSharedPreferences(PREFS, Context.MODE_PRIVATE)
        val stored = prefs.getString(KEY_LANG, null)
        if (stored != null) {
            return fromCode(stored)
        }
        val sys = java.util.Locale.getDefault().language
        return if (sys == "ru") Lang.RU else Lang.EN
    }

    fun save(context: android.content.Context, lang: Lang) {
        context.getSharedPreferences(PREFS, Context.MODE_PRIVATE)
            .edit().putString(KEY_LANG, lang.code).apply()
    }

    fun fromCode(code: String): Lang = when (code) {
        Lang.RU.code -> Lang.RU
        else -> Lang.EN
    }

    /**
     * All user-facing strings, one field per message; EN and RU are both
     * complete. Placeholder-bearing fields keep the literal "%s" marker;
     * callers substitute with [sub].
     */
    data class Strings(
        val languageLabel: String,
        val coreLabel: String,
        val backendLabel: String,
        val memoryLabel: String,
        val licenseTitle: String,
        val noLicense: String,
        val licensedLine: String,
        val productOneTime: String,
        val productSubscription: String,
        val productUnknown: String,
        val noExpiry: String,
        val untilExpiry: String,
        val howToActivate: String,
        val step1CopyCode: String,
        val step2Email: String,
        val step3Import: String,
        val copyDeviceCode: String,
        val deviceCodeCopied: String,
        val emailTheCode: String,
        val noEmailApp: String,
        val importLicenseFile: String,
        val checkForUpdates: String,
        val checkingForUpdates: String,
        val latestVersion: String,
        val updateCheckFailed: String,
        val downloadFailed: String,
        val installingUpdate: String,
        val cannotReadFile: String,
        val licenseInstalled: String,
        val notLicenseFile: String,
        val licenseRejected: String,
        val licenseRequestSubject: String,
        val licenseRequestBody: (deviceCode: String, deviceDescription: String) -> String,
        val scanTitle: String,
        val scanCameraNeeded: String,
        val scanGrantCamera: String,
        val scanHintIdle: String,
        val scanHintArmed: String,
        val scanHintPaused: String,
        val scanStart: String,
        val scanPause: String,
        val scanResume: String,
        val scanStop: String,
        val scanCancel: String,
        val scanTrackingOk: String,
        val scanTrackingLost: String,
        val scanStatsLine: String,
        val scanGateLine: String,
        val scanDepthRaw: String,
        val scanDepthAuto: String,
        val scanReset: String,
        val scanExportPly: String,
        val scanExportObj: String,
        val scanExportStl: String,
        val scanExportNeedsLicense: String,
        val scanExportFailed: String,
        val scanExportPreparing: String,
        val scanExportSaved: String,
        val scanExportCopyFailed: String,
        val scanBack: String,
        val scanKeyframeTrack: String,
        val scanExportCmlscan: String,
        val scanKeyframeEmpty: String,
        val scanVolumeRecenter: String,
        val scanVolumeSmaller: String,
        val scanVolumeLarger: String,
        val scanVolumeInfo: String,
        val scanReprocess: String,
        val scanReprocessRunning: String,
        val scanReprocessDone: String,
        val scanReprocessPartial: String,
        val scanTurntable: String,
        val scanTurntableHint: String,
        val scanObjectMode: String,
        val scanObjectModeHint: String,
        val scanObjectSeeded: String,
        val scanProfileTitle: String,
        val scanProfileAuto: String,
        val scanProfileSmall: String,
        val scanProfileMedium: String,
        val scanProfileLarge: String,
        val scanProfileResolvedAuto: String,
        val scanProfileApplying: String,
        val scanProfileApplied: String,
        val scanProfileFailed: String,
        val scanLightingLow: String,
        val scanLightingHint: String,
        val scanDistanceLine: String,
        val scanDistanceNear: String,
        val scanDistanceFar: String,
        val scanDistanceOk: String,
        val scanDistanceUnknown: String,
        val viewerTitle: String,
        val viewerStatsLine: String,
        val viewerEmpty: String,
        val viewerPoints: String,
        val viewerMesh: String,
        val viewerHint: String,
        val viewerExportPly: String,
        val viewerExportObj: String,
        val viewerExportStl: String,
        val editMode: String,
        val editCrop: String,
        val editCropHint: String,
        val editCropArmed: String,
        val editRadius: String,
        val editRecenter: String,
        val editScale: String,
        val editReset: String,
        val editInfo: String,
    )

    fun strings(lang: Lang): Strings = when (lang) {
        Lang.RU -> Strings(
            languageLabel = "Язык",
            coreLabel = "ядро %s",
            backendLabel = "бэкенд: %s",
            memoryLabel = "память: %s МиБ",
            licenseTitle = "Лицензия",
            noLicense = "лицензии нет — экспорт закрыт",
            licensedLine = "лицензировано: %s, %s",
            productOneTime = "разовая",
            productSubscription = "подписка",
            productUnknown = "неизвестно",
            noExpiry = "без срока",
            untilExpiry = "до %s",
            howToActivate = "Как активировать:",
            step1CopyCode = "1. Скопируйте код устройства.",
            step2Email = "2. Отправьте его нам — кнопка ниже открывает готовое письмо.",
            step3Import = "3. Откройте полученный файл .license здесь.",
            copyDeviceCode = "Копировать код устройства",
            deviceCodeCopied = "код устройства скопирован",
            emailTheCode = "Отправить код письмом…",
            noEmailApp = "почтовое приложение не найдено — отправьте код на %s",
            importLicenseFile = "Импортировать файл лицензии…",
            checkForUpdates = "Проверить обновления",
            checkingForUpdates = "проверяем обновления…",
            latestVersion = "у вас последняя версия (%s)",
            updateCheckFailed = "проверка обновлений не удалась (нет сети?)",
            downloadFailed = "загрузка не удалась — повторите или скачайте APK с GitHub",
            installingUpdate = "устанавливается %s — подтвердите в установщике",
            cannotReadFile = "не удалось прочитать файл",
            licenseInstalled = "лицензия установлена, экспорт разблокирован",
            notLicenseFile = "это не файл лицензии Camlidar",
            licenseRejected = "лицензия отклонена (другое устройство, истёк срок или недействительна)",
            licenseRequestSubject = "Запрос лицензии Camlidar",
            licenseRequestBody = { deviceCode, deviceDescription ->
                "Здравствуйте!\n\n" +
                    "прошу выслать мне лицензию Camlidar.\n\n" +
                    "Мой код устройства:\n$deviceCode\n\n" +
                    "Устройство: $deviceDescription\n\n" +
                    "Спасибо."
            },
            scanTitle = "Сканирование",
            scanCameraNeeded = "для сканирования нужен доступ к камере",
            scanGrantCamera = "Разрешить камеру",
            scanHintIdle = "наведите на объект и нажмите «Начать»",
            scanHintArmed = "сканирование начнётся, как только наведёте на объект",
            scanHintPaused = "пауза — облако сохранено, можно экспортировать",
            scanStart = "Начать",
            scanPause = "Пауза",
            scanResume = "Продолжить",
            scanStop = "Стоп",
            scanCancel = "Отмена",
            scanTrackingOk = "трекинг: активен — медленно обходите объект",
            scanTrackingLost = "трекинг потерян — двигайте телефон плавно",
            scanStatsLine = "кадров: %s, точек: %s, треугольников: %s, глубина: %s",
            scanGateLine = "снято шумовым фильтром: %s‰ (≈%s%)",
            scanDepthRaw = "raw",
            scanDepthAuto = "auto",
            scanReset = "Сбросить скан",
            scanExportPly = "Экспорт PLY (по лицензии)",
            scanExportObj = "Экспорт OBJ (по лицензии)",
            scanExportStl = "Экспорт STL (по лицензии)",
        scanKeyframeTrack = "Кейфреймы (RGB+позы): %s",
        scanExportCmlscan = "Экспорт .cmlscan (кейфреймы)",
        scanKeyframeEmpty = "Кейфреймы не собраны: включите переключатель кейфреймов до записи",
            scanExportNeedsLicense = "экспорт закрыт — нужна лицензия",
            scanExportFailed = "экспорт не удался",
            scanExportPreparing = "готовим файл экспорта…",
            scanExportSaved = "файл сохранён",
            scanExportCopyFailed = "не удалось сохранить файл",
            scanBack = "Назад",
            scanVolumeRecenter = "Перецентровать",
            scanVolumeSmaller = "−",
            scanVolumeLarger = "+",
            scanVolumeInfo = "r = %s м · %s м",
            scanReprocess = "Пересчитать",
            scanReprocessRunning = "пересчитываем облако…",
            scanReprocessDone = "облако пересчитано",
            scanReprocessPartial = "пересчёт недоступен — кадры не поместились в память",
            scanTurntable = "Карусель",
            scanTurntableHint = "карусель: телефон неподвижен, вращайте объект",
            scanObjectMode = "Только объект",
            scanObjectModeHint = "объект: коснитесь объекта на экране — отсканируется только он",
            scanObjectSeeded = "объект выбран — переместите камеру вокруг него",
            scanProfileTitle = "объект:",
            scanProfileAuto = "Авто",
            scanProfileSmall = "Малый",
            scanProfileMedium = "Средний",
            scanProfileLarge = "Крупный",
            scanProfileResolvedAuto = "авто: %s",
            scanProfileApplying = "применяем профиль и пересчитываем…",
            scanProfileApplied = "профиль применён",
            scanProfileFailed = "не удалось применить профиль",
            scanLightingLow = "Мало света",
            scanLightingHint = "ниже порог уверенности, больше сглаживание",
            scanDistanceLine = "дистанция: %s м · %s (%s–%s м)",
            scanDistanceNear = "ближе",
            scanDistanceFar = "дальше",
            scanDistanceOk = "норма",
            scanDistanceUnknown = "нет данных",
            viewerTitle = "Просмотр",
            viewerStatsLine = "точек: %s, треугольников: %s",
            viewerEmpty = "нечего показывать — сделайте скан",
            viewerPoints = "точки",
            viewerMesh = "меш",
            viewerHint = "палец — вращение, щипок — масштаб",
            viewerExportPly = "PLY",
            viewerExportObj = "OBJ",
            viewerExportStl = "STL",
            editMode = "Правка",
            editCrop = "Вырезать сферой",
            editCropHint = "нажмите на модель — центр сферы",
            editCropArmed = "укажите центр сферы на модели",
            editRadius = "радиус: %s м",
            editRecenter = "Центрировать",
            editScale = "масштаб: %s×",
            editReset = "Сбросить правки",
            editInfo = "вырезано: %s, точек: %s",
        )
        Lang.EN -> Strings(
            languageLabel = "Language",
            coreLabel = "core %s",
            backendLabel = "backend: %s",
            memoryLabel = "memory budget: %s MiB",
            licenseTitle = "License",
            noLicense = "no license - export locked",
            licensedLine = "licensed: %s, %s",
            productOneTime = "one-time",
            productSubscription = "subscription",
            productUnknown = "unknown",
            noExpiry = "no expiry",
            untilExpiry = "until %s",
            howToActivate = "How to activate:",
            step1CopyCode = "1. Copy your device code.",
            step2Email = "2. Email it to us - the button below opens a ready email.",
            step3Import = "3. Open the received .license file here.",
            copyDeviceCode = "Copy device code",
            deviceCodeCopied = "device code copied",
            emailTheCode = "Email the code to us…",
            noEmailApp = "no email app found - email the code to %s",
            importLicenseFile = "Import license file…",
            checkForUpdates = "Check for updates",
            checkingForUpdates = "checking for updates…",
            latestVersion = "you are on the latest version (%s)",
            updateCheckFailed = "update check failed (no network?)",
            downloadFailed = "download failed - try again or get the APK from GitHub",
            installingUpdate = "installing %s - confirm in the installer",
            cannotReadFile = "cannot read file",
            licenseInstalled = "license installed, export unlocked",
            notLicenseFile = "not a Camlidar license file",
            licenseRejected = "license rejected (wrong device, expired, or invalid)",
            licenseRequestSubject = "Camlidar license request",
            licenseRequestBody = { deviceCode, deviceDescription ->
                "Hello,\n\n" +
                    "please send me a Camlidar license.\n\n" +
                    "My device code:\n$deviceCode\n\n" +
                    "Device: $deviceDescription\n\n" +
                    "Thank you."
            },
            scanTitle = "Scan",
            scanCameraNeeded = "camera access is required for scanning",
            scanGrantCamera = "Grant camera access",
            scanHintIdle = "aim at the object and press Start",
            scanHintArmed = "scanning starts as soon as you aim at the object",
            scanHintPaused = "paused - the cloud is kept, export is available",
            scanStart = "Start",
            scanPause = "Pause",
            scanResume = "Resume",
            scanStop = "Stop",
            scanCancel = "Cancel",
            scanTrackingOk = "tracking: active - move slowly around the object",
            scanTrackingLost = "tracking lost - move the phone smoothly",
            scanStatsLine = "frames: %s, points: %s, triangles: %s, depth: %s",
            scanGateLine = "gated by noise filter: %s\u2030 (≈%s%)",
            scanDepthRaw = "raw",
            scanDepthAuto = "auto",
            scanReset = "Reset scan",
            scanExportPly = "Export PLY (license required)",
            scanExportObj = "Export OBJ (license required)",
            scanExportStl = "Export STL (license required)",
        scanKeyframeTrack = "Keyframes (RGB+poses): %s",
        scanExportCmlscan = "Export .cmlscan (keyframes)",
        scanKeyframeEmpty = "No keyframes collected: turn the keyframe switch on before recording",
            scanExportNeedsLicense = "export locked - a license is required",
            scanExportFailed = "export failed",
            scanExportPreparing = "preparing the export file…",
            scanExportSaved = "file saved",
            scanExportCopyFailed = "could not save the file",
            scanBack = "Back",
            scanVolumeRecenter = "Recenter",
            scanVolumeSmaller = "−",
            scanVolumeLarger = "+",
            scanVolumeInfo = "r = %s m · %s m",
            scanReprocess = "Reprocess",
            scanReprocessRunning = "reprocessing the cloud…",
            scanReprocessDone = "cloud reprocessed",
            scanReprocessPartial = "reprocess unavailable — frames did not fit in memory",
            scanTurntable = "Turntable",
            scanTurntableHint = "turntable: phone fixed, rotate the object instead",
            scanObjectMode = "Object only",
            scanObjectModeHint = "object: tap the object on screen — only it gets scanned",
            scanObjectSeeded = "object selected — move the camera around it",
            scanProfileTitle = "object:",
            scanProfileAuto = "Auto",
            scanProfileSmall = "Small",
            scanProfileMedium = "Medium",
            scanProfileLarge = "Large",
            scanProfileResolvedAuto = "auto: %s",
            scanProfileApplying = "applying profile and replaying…",
            scanProfileApplied = "profile applied",
            scanProfileFailed = "could not apply the scan profile",
            scanLightingLow = "Low light",
            scanLightingHint = "lower confidence gate, more smoothing",
            scanDistanceLine = "distance: %s m · %s (%s-%s m)",
            scanDistanceNear = "closer",
            scanDistanceFar = "farther",
            scanDistanceOk = "ok",
            scanDistanceUnknown = "no data",
            viewerTitle = "Viewer",
            viewerStatsLine = "points: %s, triangles: %s",
            viewerEmpty = "nothing to show - make a scan first",
            viewerPoints = "points",
            viewerMesh = "mesh",
            viewerHint = "drag to orbit, pinch to zoom",
            viewerExportPly = "PLY",
            viewerExportObj = "OBJ",
            viewerExportStl = "STL",
            editMode = "Edit",
            editCrop = "Sphere crop",
            editCropHint = "tap the model to place the sphere center",
            editCropArmed = "tap the model to place the sphere center",
            editRadius = "radius: %s m",
            editRecenter = "Recenter",
            editScale = "scale: %s×",
            editReset = "Reset edits",
            editInfo = "cropped: %s, points: %s",
        )
    }

    /** First "%s" placeholder substitution, left-to-right. */
    fun sub(template: String, arg: String): String = template.replaceFirst("%s", arg)

    /** Two sequential "%s" substitutions, left-to-right. */
    fun sub2(template: String, arg1: String, arg2: String): String =
        template.replaceFirst("%s", arg1).replaceFirst("%s", arg2)

    /** Three sequential "%s" substitutions, left-to-right. */
    fun sub3(template: String, arg1: String, arg2: String, arg3: String): String =
        template.replaceFirst("%s", arg1)
            .replaceFirst("%s", arg2)
            .replaceFirst("%s", arg3)

    /** Four sequential "%s" substitutions, left-to-right. */
    fun sub4(template: String, arg1: String, arg2: String, arg3: String, arg4: String): String =
        template.replaceFirst("%s", arg1)
            .replaceFirst("%s", arg2)
            .replaceFirst("%s", arg3)
            .replaceFirst("%s", arg4)
}
