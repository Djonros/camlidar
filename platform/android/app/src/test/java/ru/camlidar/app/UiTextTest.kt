package ru.camlidar.app

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Test

class UiTextTest {
    @Test
    fun fillPutsValuesInOrderAndKeepsTheRest() {
        assertEquals("36 x 24", UiText.fill("%s x %s", 36, 24))
        // Values and templates may contain percent signs and "%s" itself.
        assertEquals("a %s, 5 % b", UiText.fill("a %s, %s % b", "%s", 5))
        assertEquals("plain", UiText.fill("plain", 1))
    }

    @Test
    fun bothLanguagesHaveTheSameSlots() {
        fun texts(lang: L10n.Lang): List<Pair<String, String>> {
            val text = UiText.of(lang)
            return UiText::class.java.declaredFields
                .filter { it.type == String::class.java }
                .map { it.isAccessible = true; it.name to it.get(text) as String }
        }
        val ru = texts(L10n.Lang.RU)
        val en = texts(L10n.Lang.EN)
        assertEquals(ru.map { it.first }, en.map { it.first })
        for ((a, b) in ru.zip(en)) {
            assertEquals(a.first, a.second.split("%s").size, b.second.split("%s").size)
            assertEquals(a.first, true, a.second.isNotBlank() && b.second.isNotBlank())
        }
    }

    @Test
    fun sizesReadNaturally() {
        val t = UiText.of(L10n.Lang.EN)
        assertEquals("36 \u00d7 24 \u00d7 25 cm", ModelStore.sizeText(listOf(363, 246, 243), t))
        assertEquals("7.4 \u00d7 7.4 \u00d7 10.2 cm", ModelStore.sizeText(listOf(74, 102, 74), t))
        assertNull(ModelStore.sizeText(emptyList(), t))
        assertNull(ModelStore.sizeText(listOf(1, 0, 1), t))
    }

    @Test
    fun fileNamesAreSafe() {
        assertEquals("Модель_30_12_21_14", fileName("Модель 30.12 21:14"))
        assertEquals("camlidar-model", fileName("///"))
    }
}
