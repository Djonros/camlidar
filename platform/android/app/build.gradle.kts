import java.util.Base64
import java.io.File

plugins {
    id("com.android.application")
    id("org.jetbrains.kotlin.android")
    id("org.jetbrains.kotlin.plugin.compose")
}

// Release signing reads everything from the environment so no secret enters
// the repository (docs/release-android.md). When CAMLIDAR_KEYSTORE_B64 is
// set (CI), the base64 keystore is materialized into build/ and used; when
// CAMLIDAR_KEYSTORE_PATH is set (local builds), the existing file is used.
// Without any keystore variables the release build falls back to the debug
// key: installable for testing, clearly not for distribution.
// Env values carry `env` prefixes: bare names would be shadowed by the
// SigningConfig receiver properties inside the DSL block (self-assignment).
val keystoreB64Env: String? = System.getenv("CAMLIDAR_KEYSTORE_B64")
val keystorePathEnv: String? = System.getenv("CAMLIDAR_KEYSTORE_PATH")
val keystorePasswordEnv: String? = System.getenv("CAMLIDAR_KEYSTORE_PASSWORD")
val keyAliasEnv: String? = System.getenv("CAMLIDAR_KEY_ALIAS")
val keyPasswordEnv: String? = System.getenv("CAMLIDAR_KEY_PASSWORD")

val releaseKeystoreFile: File? = when {
    !keystoreB64Env.isNullOrEmpty() -> {
        val decoded = Base64.getDecoder().decode(keystoreB64Env)
        val out = File(layout.buildDirectory.get().asFile, "release-keystore.jks")
        out.parentFile.mkdirs()
        out.writeBytes(decoded)
        out
    }
    !keystorePathEnv.isNullOrEmpty() -> File(keystorePathEnv)
    else -> null
}
val hasReleaseSigning = releaseKeystoreFile != null &&
    !keystorePasswordEnv.isNullOrEmpty() && !keyAliasEnv.isNullOrEmpty()

android {
    namespace = "ru.camlidar.app"
    compileSdk = 34

    defaultConfig {
        applicationId = "ru.camlidar.app"
        minSdk = 29          // Android 10 per product requirements
        targetSdk = 34
        versionCode = 36
        versionName = "0.1.36"

        ndk {
            // LiDAR does not exist on Android; arm64-v8a covers target devices.
            abiFilters += listOf("arm64-v8a")
        }

        externalNativeBuild {
            cmake {
                cppFlags += listOf("-std=c++20", "-frtti", "-fexceptions")
                arguments += listOf(
                    "-DCAMLIDAR_BUILD_TESTS=OFF",
                    "-DANDROID_STL=c++_shared",
                )
            }
        }
    }

    externalNativeBuild {
        cmake {
            // JNI CMakeLists builds camlidar_core sources through a relative path.
            path = file("src/main/cpp/CMakeLists.txt")
            version = "3.22.1"
        }
    }

    signingConfigs {
        if (hasReleaseSigning) {
            create("release") {
                storeFile = releaseKeystoreFile
                storePassword = keystorePasswordEnv
                keyAlias = keyAliasEnv
                keyPassword = keyPasswordEnv ?: keystorePasswordEnv
            }
        }
    }

    buildTypes {
        release {
            isMinifyEnabled = false
            proguardFiles(getDefaultProguardFile("proguard-android-optimize.txt"), "proguard-rules.pro")
            signingConfig = if (hasReleaseSigning) {
                signingConfigs.getByName("release")
            } else {
                // Local convenience fallback: signed with the debug key so
                // the APK installs, but it must never ship.
                signingConfigs.getByName("debug")
            }
        }
    }

    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_17
        targetCompatibility = JavaVersion.VERSION_17
    }

    kotlinOptions {
        jvmTarget = "17"
    }

    buildFeatures {
        compose = true
    }

    packaging {
        resources {
            excludes += "/META-INF/{AL2.0,LGPL2.1}"
        }
    }
}

dependencies {
    val composeBom = platform("androidx.compose:compose-bom:2024.09.00")
    implementation(composeBom)
    implementation("androidx.compose.ui:ui")
    implementation("androidx.compose.material3:material3")
    implementation("androidx.compose.material:material-icons-core")
    implementation("androidx.compose.ui:ui-tooling-preview")
    implementation("androidx.activity:activity-compose:1.9.1")
    implementation("androidx.core:core-ktx:1.13.1")
    implementation("androidx.lifecycle:lifecycle-runtime-ktx:2.8.4")

    // ARCore (Depth API): depth-from-motion capture (docs/architecture.md).
    implementation("com.google.ar:core:1.49.0")

    // JUnit only: native core tests live in ctest; Android unit tests cover
    // JNI bridging logic that is testable on the JVM.
    testImplementation("junit:junit:4.13.2")
    // android.jar ships org.json stubs that throw on the JVM; this real
    // implementation keeps UpdaterTest on the plain-JVM unit test path.
    testImplementation("org.json:json:20240303")
    debugImplementation("androidx.compose.ui:ui-tooling")
}
