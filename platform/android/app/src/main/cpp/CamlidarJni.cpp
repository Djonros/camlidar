#include <jni.h>

#include <cstdint>
#include <cstring>
#include <string>

#include "camlidar/log/Logger.h"
#include "camlidar/memory/MemoryBudget.h"
#include "camlidar/compute/CpuBackend.h"

namespace {

// JNI string helper: returns a local reference-managed jstring; no leaks.
jstring make_jstring(JNIEnv* env, const char* value) {
    return env->NewStringUTF(value);
}

constexpr std::uint64_t kBudgetFractionNum = 40;
constexpr std::uint64_t kBudgetFractionDen = 100;

}  // namespace

extern "C" {

JNIEXPORT jstring JNICALL
Java_ru_camlidar_app_CamlidarJni_coreVersion(JNIEnv* env, jobject /*thiz*/) {
    return make_jstring(env, "0.1.0");
}

JNIEXPORT jstring JNICALL
Java_ru_camlidar_app_CamlidarJni_backendName(JNIEnv* env, jobject /*thiz*/) {
    // CPU reference backend until the Vulkan compute increment lands.
    camlidar::compute::CpuBackend backend;
    return make_jstring(env, backend.name());
}

JNIEXPORT jlong JNICALL
Java_ru_camlidar_app_CamlidarJni_memoryBudgetBytes(JNIEnv* /*env*/, jobject /*thiz*/,
                                                   jlong total_ram_bytes) {
    if (total_ram_bytes <= 0) {
        return 0;
    }
    // Mirrors camlidar::memory::MemoryBudget::set_total_ram_bytes logic so the
    // UI can display the budget before any core session exists.
    const std::uint64_t total = static_cast<std::uint64_t>(total_ram_bytes);
    const std::uint64_t budget = total / kBudgetFractionDen * kBudgetFractionNum;
    return static_cast<jlong>(budget);
}

}  // extern "C"
