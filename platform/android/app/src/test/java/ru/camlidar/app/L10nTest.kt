package ru.camlidar.app

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * Pins the L10n string table completeness: both languages define every
 * field, the EN texts stay as shipped in 0.1.1 (no accidental rewording),
 * and the RU mirror uses the Russian wording.
 */
class L10nTest {
    @Test
    fun englishStringsKeepShippedWording() {
        val s = L10n.strings(L10n.Lang.EN)
        assertEquals("no license - export locked", s.noLicense)
        assertEquals("license installed, export unlocked", s.licenseInstalled)
        assertEquals("not a Camlidar license file", s.notLicenseFile)
        assertEquals(
            "license rejected (wrong device, expired, or invalid)",
            s.licenseRejected,
        )
        assertEquals("Camlidar license request", s.licenseRequestSubject)
        assertEquals(
            "Hello,\n\nplease send me a Camlidar license.\n\n",
            s.licenseRequestBody("CODE", "DEV").substringBefore("My device code"),
        )
    }

    @Test
    fun russianStringsMirrorAllFields() {
        val en = L10n.strings(L10n.Lang.EN)
        val ru = L10n.strings(L10n.Lang.RU)
        assertTrue(ru.noLicense.contains("экспорт закрыт"))
        assertTrue(ru.licenseInstalled.contains("разблокирован"))
        assertTrue(ru.licenseRequestSubject.contains("лицензии"))
        assertTrue(ru.licenseRequestBody("CODE", "DEV").contains("код устройства"))
        assertEquals(
            "licensed: one-time, until 2027-01-02",
            L10n.sub2(en.licensedLine, "one-time", "until 2027-01-02"),
        )
        assertEquals(
            "лицензировано: разовая, до 2027-01-02",
            L10n.sub2(ru.licensedLine, "разовая", "до 2027-01-02"),
        )
        assertEquals("у вас последняя версия (0.1.1)", L10n.sub(ru.latestVersion, "0.1.1"))
    }

    @Test
    fun scanStringsMirrorInBothLanguages() {
        val en = L10n.strings(L10n.Lang.EN)
        val ru = L10n.strings(L10n.Lang.RU)
        assertTrue(en.scanTitle.isNotBlank())
        assertTrue(ru.scanTitle.isNotBlank())
        assertTrue(en.scanStatsLine.isNotBlank())
        assertTrue(ru.scanStatsLine.isNotBlank())
        assertEquals(4, en.scanStatsLine.split("%s").size - 1)
        assertEquals(4, ru.scanStatsLine.split("%s").size - 1)
        assertTrue(en.scanGateLine.isNotBlank())
        assertTrue(ru.scanGateLine.isNotBlank())
        assertEquals(2, en.scanGateLine.split("%s").size - 1)
        assertEquals(2, ru.scanGateLine.split("%s").size - 1)
        assertEquals(
            "gated by noise filter: 120\u2030 (≈12.0%)",
            L10n.sub2(en.scanGateLine, "120", "12.0"),
        )
        assertEquals(
            "снято шумовым фильтром: 120‰ (≈12,0%)",
            L10n.sub2(ru.scanGateLine, "120", "12,0"),
        )
        assertTrue(en.scanExportNeedsLicense.contains("license"))
        assertTrue(ru.scanExportNeedsLicense.contains("лиценз"))
        assertEquals(
            "frames: 12, points: 3456, triangles: 789, depth: raw",
            L10n.sub4(en.scanStatsLine, "12", "3456", "789", "raw"),
        )
        assertEquals(
            "кадров: 12, точек: 3456, треугольников: 789, глубина: raw",
            L10n.sub4(ru.scanStatsLine, "12", "3456", "789", "raw"),
        )
        assertEquals(
            "points: 3456, triangles: 789",
            L10n.sub2(en.viewerStatsLine, "3456", "789"),
        )
        assertEquals(
            "точек: 3456, треугольников: 789",
            L10n.sub2(ru.viewerStatsLine, "3456", "789"),
        )
    }

    @Test
    fun scanProfileStringsMirrorInBothLanguages() {
        val en = L10n.strings(L10n.Lang.EN)
        val ru = L10n.strings(L10n.Lang.RU)
        // Preset names are product wording: pin them so a refactor cannot
        // silently rename the UI row.
        assertEquals("object:", en.scanProfileTitle)
        assertEquals("объект:", ru.scanProfileTitle)
        assertEquals("Auto", en.scanProfileAuto)
        assertEquals("Авто", ru.scanProfileAuto)
        assertEquals("Small", en.scanProfileSmall)
        assertEquals("Малый", ru.scanProfileSmall)
        assertEquals("Medium", en.scanProfileMedium)
        assertEquals("Средний", ru.scanProfileMedium)
        assertEquals("Large", en.scanProfileLarge)
        assertEquals("Крупный", ru.scanProfileLarge)
        assertEquals("auto: Medium", L10n.sub(en.scanProfileResolvedAuto, "Medium"))
        assertEquals("авто: Средний", L10n.sub(ru.scanProfileResolvedAuto, "Средний"))
        assertTrue(en.scanProfileApplying.contains("replaying"))
        assertTrue(ru.scanProfileApplying.contains("пересчитыв"))
        assertEquals("profile applied", en.scanProfileApplied)
        assertEquals("профиль применён", ru.scanProfileApplied)
        assertEquals("could not apply the scan profile", en.scanProfileFailed)
        assertEquals("не удалось применить профиль", ru.scanProfileFailed)
        assertEquals("Low light", en.scanLightingLow)
        assertEquals("Мало света", ru.scanLightingLow)
        assertTrue(en.scanLightingHint.contains("confidence"))
        assertTrue(ru.scanLightingHint.contains("уверенности"))

        // The guidance line has four slots in both languages; the numbers are
        // formatted with Locale.US in ScanScreen, so the pinned sample keeps
        // decimal points even in the RU mirror.
        assertEquals(4, en.scanDistanceLine.split("%s").size - 1)
        assertEquals(4, ru.scanDistanceLine.split("%s").size - 1)
        assertEquals(
            "distance: 0.70 m · ok (0.30-1.50 m)",
            L10n.sub4(en.scanDistanceLine, "0.70", "ok", "0.30", "1.50"),
        )
        assertEquals(
            "дистанция: 0.70 м · норма (0.30–1.50 м)",
            L10n.sub4(ru.scanDistanceLine, "0.70", "норма", "0.30", "1.50"),
        )
        assertEquals("closer", en.scanDistanceNear)
        assertEquals("ближе", ru.scanDistanceNear)
        assertEquals("farther", en.scanDistanceFar)
        assertEquals("дальше", ru.scanDistanceFar)
        assertEquals("no data", en.scanDistanceUnknown)
        assertEquals("нет данных", ru.scanDistanceUnknown)
    }

    @Test
    fun exportPreparingStringMirrorsInBothLanguages() {
        val en = L10n.strings(L10n.Lang.EN)
        val ru = L10n.strings(L10n.Lang.RU)
        assertTrue(en.scanExportPreparing.contains("export"))
        assertTrue(ru.scanExportPreparing.contains("экспорт"))
    }

    @Test
    fun scanControlStringsMirrorInBothLanguages() {
        val en = L10n.strings(L10n.Lang.EN)
        val ru = L10n.strings(L10n.Lang.RU)
        assertEquals("Start", en.scanStart)
        assertEquals("Начать", ru.scanStart)
        assertEquals("Pause", en.scanPause)
        assertEquals("Пауза", ru.scanPause)
        assertEquals("Resume", en.scanResume)
        assertEquals("Продолжить", ru.scanResume)
        assertEquals("Stop", en.scanStop)
        assertEquals("Стоп", ru.scanStop)
        assertTrue(en.scanHintArmed.contains("aim"))
        assertTrue(ru.scanHintArmed.contains("навед"))
        assertTrue(en.scanHintIdle.contains("Start"))
        assertTrue(ru.scanHintIdle.contains("Начать"))
        assertTrue(en.scanHintPaused.contains("paused"))
        assertTrue(ru.scanHintPaused.contains("пауза"))
        // P1 keyframe track: one %s (count) in both languages.
        assertEquals(1, en.scanKeyframeTrack.split("%s").size - 1)
        assertEquals(1, ru.scanKeyframeTrack.split("%s").size - 1)
        assertEquals("Keyframes (RGB+poses): 12", L10n.sub(en.scanKeyframeTrack, "12"))
        assertEquals("Кейфреймы (RGB+позы): 12", L10n.sub(ru.scanKeyframeTrack, "12"))
        assertEquals("Export .cmlscan (keyframes)", en.scanExportCmlscan)
        assertEquals("Экспорт .cmlscan (кейфреймы)", ru.scanExportCmlscan)
    }

    @Test
    fun volumeAndReprocessStringsMirrorInBothLanguages() {
        val en = L10n.strings(L10n.Lang.EN)
        val ru = L10n.strings(L10n.Lang.RU)
        assertEquals("Recenter", en.scanVolumeRecenter)
        assertEquals("Перецентровать", ru.scanVolumeRecenter)
        assertEquals("Reprocess", en.scanReprocess)
        assertEquals("Пересчитать", ru.scanReprocess)
        assertEquals(2, en.scanVolumeInfo.split("%s").size - 1)
        assertEquals(2, ru.scanVolumeInfo.split("%s").size - 1)
        assertEquals("r = 0.50 m · 0.70 m", L10n.sub2(en.scanVolumeInfo, "0.50", "0.70"))
        assertEquals("r = 0.50 м · 0.70 м", L10n.sub2(ru.scanVolumeInfo, "0.50", "0.70"))
        assertTrue(en.scanReprocessRunning.contains("reprocess"))
        assertTrue(ru.scanReprocessRunning.contains("пересчит"))
        assertTrue(en.scanReprocessPartial.contains("unavailable"))
        assertTrue(ru.scanReprocessPartial.contains("недоступен"))
        assertTrue(en.scanTurntable.contains("Turntable"))
        assertTrue(ru.scanTurntable.contains("Карусель"))
        assertTrue(en.scanTurntableHint.contains("turntable"))
        assertTrue(ru.scanTurntableHint.contains("карусель"))
        assertTrue(en.viewerTitle.contains("Viewer"))
        assertTrue(ru.viewerTitle.contains("Просмотр"))
        assertTrue(en.viewerHint.contains("orbit"))
        assertTrue(ru.viewerHint.contains("вращение"))
        assertTrue(en.editMode.contains("Edit"))
        assertTrue(ru.editMode.contains("Правка"))
        assertTrue(en.editCrop.contains("crop"))
        assertTrue(ru.editCrop.contains("Вырезать"))
        assertTrue(en.editReset.contains("Reset"))
        assertTrue(ru.editReset.contains("Сбросить"))
        assertEquals(1, en.editRadius.split("%s").size - 1)
        assertEquals(1, ru.editRadius.split("%s").size - 1)
        assertEquals("radius: 0.50 m", L10n.sub(en.editRadius, "0.50"))
        assertEquals("радиус: 0.50 м", L10n.sub(ru.editRadius, "0.50"))
        assertEquals(1, en.editScale.split("%s").size - 1)
        assertEquals("scale: 1.5×", L10n.sub(en.editScale, "1.5"))
        assertEquals("масштаб: 1,5×", L10n.sub(ru.editScale, "1,5"))
        assertEquals(2, en.editInfo.split("%s").size - 1)
        assertEquals(2, ru.editInfo.split("%s").size - 1)
    }
}
