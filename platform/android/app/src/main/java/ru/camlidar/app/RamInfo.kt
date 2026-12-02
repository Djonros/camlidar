package ru.camlidar.app

import android.app.ActivityManager
import android.content.Context

/**
 * Device RAM reporting for the 40% core memory budget.
 * The core never queries the OS itself (docs/architecture.md).
 */
object RamInfo {
    fun totalBytes(context: Context): Long {
        val manager = context.getSystemService(Context.ACTIVITY_SERVICE) as ActivityManager
        val memoryInfo = ActivityManager.MemoryInfo()
        manager.getMemoryInfo(memoryInfo)
        return memoryInfo.totalMem
    }
}
