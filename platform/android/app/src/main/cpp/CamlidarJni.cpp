#include <jni.h>

#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include "camlidar/log/Logger.h"
#include "camlidar/memory/MemoryBudget.h"
#include "camlidar/compute/CpuBackend.h"
#include "camlidar/license/Entitlement.h"
#include "camlidar/license/LicenseTypes.h"

namespace {

// JNI string helper: returns a local reference-managed jstring; no leaks.
jstring make_jstring(JNIEnv* env, const char* value) {
    return env->NewStringUTF(value);
}

constexpr std::uint64_t kBudgetFractionNum = 40;
constexpr std::uint64_t kBudgetFractionDen = 100;

constexpr jint kErrorOk = 0;

jint error_code(const camlidar::Error& error) {
    return static_cast<jint>(error.code);
}

}  // namespace

extern "C" {

JNIEXPORT jstring JNICALL
Java_ru_camlidar_app_CamlidarJni_coreVersion(JNIEnv* env, jobject /*thiz*/) {
    return make_jstring(env, "0.1.24");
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

// Verifies and installs a .license file (raw wire bytes, 106). Returns a
// CoreError code: 0 ok, 1 damaged/not a license, 7 rejected (bad signature,
// other device, expired). "Rejected" and "no license" stay indistinguishable
// by design (docs/monetization.md).
JNIEXPORT jint JNICALL
Java_ru_camlidar_app_CamlidarJni_licenseInstall(JNIEnv* env, jobject /*thiz*/, jbyteArray data,
                                                jlong now_unix, jbyteArray device_id) {
    if (data == nullptr || device_id == nullptr) {
        return static_cast<jint>(camlidar::CoreError::InvalidArgument);
    }
    const jsize size = env->GetArrayLength(data);
    std::vector<std::uint8_t> bytes(static_cast<std::size_t>(size));
    env->GetByteArrayRegion(data, 0, size, reinterpret_cast<jbyte*>(bytes.data()));

    auto license =
        camlidar::license::parse_license(bytes.data(), bytes.size());
    if (!license.is_ok()) {
        return error_code(license.error());
    }

    if (env->GetArrayLength(device_id) != static_cast<jsize>(camlidar::license::kDeviceIdBytes)) {
        return static_cast<jint>(camlidar::CoreError::InvalidArgument);
    }
    std::array<std::uint8_t, camlidar::license::kDeviceIdBytes> device{};
    env->GetByteArrayRegion(device_id, 0, static_cast<jsize>(device.size()),
                            reinterpret_cast<jbyte*>(device.data()));

    auto installed = camlidar::license::Entitlement::instance().install(
        license.value(), static_cast<std::uint64_t>(now_unix), device.data());
    return installed.is_ok() ? kErrorOk : error_code(installed.error());
}

JNIEXPORT jint JNICALL
Java_ru_camlidar_app_CamlidarJni_licenseCheckExport(JNIEnv* /*env*/, jobject /*thiz*/) {
    auto gate = camlidar::license::Entitlement::instance().check_export();
    return gate.is_ok() ? kErrorOk : error_code(gate.error());
}

JNIEXPORT jboolean JNICALL
Java_ru_camlidar_app_CamlidarJni_licenseHas(JNIEnv* /*env*/, jobject /*thiz*/) {
    return camlidar::license::Entitlement::instance().has_license() ? JNI_TRUE : JNI_FALSE;
}

// [installed, product (-1 none / 0 onetime / 1 subscription), issued, expiry].
JNIEXPORT jlongArray JNICALL
Java_ru_camlidar_app_CamlidarJni_licenseInfo(JNIEnv* env, jobject /*thiz*/) {
    const auto& entitlement = camlidar::license::Entitlement::instance();
    const camlidar::license::LicensePayload* payload = entitlement.current();
    const jlong info[4] = {
        payload != nullptr ? 1 : 0,
        payload != nullptr ? static_cast<jlong>(payload->product) : -1,
        payload != nullptr ? static_cast<jlong>(payload->issued_unix) : 0,
        payload != nullptr ? static_cast<jlong>(payload->expiry_unix) : 0,
    };
    jlongArray out = env->NewLongArray(4);
    env->SetLongArrayRegion(out, 0, 4, info);
    return out;
}

JNIEXPORT void JNICALL
Java_ru_camlidar_app_CamlidarJni_licenseClear(JNIEnv* /*env*/, jobject /*thiz*/) {
    camlidar::license::Entitlement::instance().clear();
}

}  // extern "C"
