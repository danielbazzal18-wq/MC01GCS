plugins {
    id("com.android.application")
    id("org.jetbrains.kotlin.android")
    id("org.jetbrains.kotlin.plugin.compose")
}

android {
    namespace = "com.mc01.gcs"
    compileSdk = 34

    defaultConfig {
        applicationId = "com.mc01.gcs"
        minSdk = 26
        targetSdk = 34
        versionCode = 29
        versionName = "0.9.20"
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
}

dependencies {
    implementation("androidx.core:core-ktx:1.13.1")
    implementation("androidx.activity:activity-compose:1.9.1")
    implementation(platform("androidx.compose:compose-bom:2024.06.00"))
    implementation("androidx.compose.ui:ui")
    implementation("androidx.compose.material3:material3")
    implementation("androidx.compose.material:material-icons-extended")

    // Networking (REST, Auto-Reconnect WebSocket, Multipart Upload, MJPEG/4G, Offline Sat & DEM)
    implementation("com.squareup.okhttp3:okhttp:4.12.0")
    implementation("com.google.code.gson:gson:2.11.0")

    // Offline .mbtiles + Satellite map rendering
    implementation("org.osmdroid:osmdroid-android:6.1.18")
}
