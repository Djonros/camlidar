package ru.camlidar.app

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Test

/**
 * JVM-side checks for the GitHub Releases response parsing that drives the
 * in-app update check (docs/release-android.md). Network parts are covered
 * by assembleDebug and on-device runs.
 */
class UpdaterTest {
    private fun releaseJson(tag: String, assetName: String) = """
        {
          "tag_name": "$tag",
          "draft": false,
          "prerelease": false,
          "assets": [
            {"name": "source.zip", "browser_download_url": "https://example/source.zip"},
            {"name": "$assetName", "browser_download_url": "https://example/$assetName"}
          ]
        }
    """.trimIndent()

    @Test
    fun parsesTagAndArm64Asset() {
        val info = Updater.parseLatest(
            releaseJson("v0.2.0", "camlidar-v0.2.0-arm64.apk"),
        )
        assertEquals("v0.2.0", info!!.latestTag)
        assertEquals("camlidar-v0.2.0-arm64.apk", info.assetName)
        assertEquals("https://example/camlidar-v0.2.0-arm64.apk", info.downloadUrl)
    }

    @Test
    fun rejectsDraftAndPrerelease() {
        val draft = """
            {"tag_name": "v9.9.9", "draft": true, "prerelease": false, "assets": [
              {"name": "camlidar-v9.9.9-arm64.apk", "browser_download_url": "https://x/a.apk"}]}
        """.trimIndent()
        assertNull(Updater.parseLatest(draft))

        val pre = """
            {"tag_name": "v9.9.9", "draft": false, "prerelease": true, "assets": [
              {"name": "camlidar-v9.9.9-arm64.apk", "browser_download_url": "https://x/a.apk"}]}
        """.trimIndent()
        assertNull(Updater.parseLatest(pre))
    }

    @Test
    fun rejectsMissingOrWrongAsset() {
        assertNull(Updater.parseLatest("""{"tag_name": "v1.0.0", "assets": []}"""))
        assertNull(
            Updater.parseLatest(
                """{"tag_name": "v1.0.0", "assets": [
                    {"name": "notes.txt", "browser_download_url": "https://x/n.txt"}]}""",
            ),
        )
    }

    @Test
    fun rejectsBrokenJson() {
        assertNull(Updater.parseLatest("not json at all"))
    }
}
