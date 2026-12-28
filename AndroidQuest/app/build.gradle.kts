plugins {
    id("com.android.application")
}

android {
    namespace = "com.frcbananasim.vr"
    compileSdk = 34
    ndkVersion = "27.1.12297006"

    defaultConfig {
        applicationId = "com.frcbananasim.vr"
        minSdk = 29 // Meta Quest 2 / 3 / 3S / Pro (Horizon OS / Android 10+)
        targetSdk = 34
        versionCode = 1
        versionName = "1.0.0"

        ndk {
            abiFilters += listOf("arm64-v8a")
        }

        externalNativeBuild {
            cmake {
                cppFlags += listOf("-std=c++20", "-DFRCBANANASIM_GLES=1")
                arguments += listOf("-DANDROID_STL=c++_shared")
            }
        }
    }

    buildFeatures {
        prefab = true
    }

    buildTypes {
        release {
            isMinifyEnabled = false
        }
    }

    externalNativeBuild {
        cmake {
            path = file("src/main/cpp/CMakeLists.txt")
            version = "3.22.1"
        }
    }
}

dependencies {
    // Official Apache-2.0 Khronos OpenXR Android Loader (Prefab CMake package)
    implementation("org.khronos.openxr:openxr_loader_for_android:1.1.43")
}
