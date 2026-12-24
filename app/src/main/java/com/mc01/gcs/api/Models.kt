package com.mc01.gcs.api

import com.google.gson.annotations.SerializedName

enum class FrameType(
    val displayName: String,
    val shortLabel: String,
    val ch2Label: String,
    val ch3Label: String,
    val ch4Label: String,
    val ch5Label: String,
    val motorCardTitle: String,
    val isMultirotor: Boolean,
    val maxSafeGustKmh: Double,
    val baseCruiseMs: Double
) {
    FLYING_WING(
        displayName = "Flying Wing",
        shortLabel = "WING",
        ch2Label = "L-Elevon",
        ch3Label = "R-Elevon",
        ch4Label = "L-Flap",
        ch5Label = "R-Flap",
        motorCardTitle = "Motor Test (Capped ≤ 20%)",
        isMultirotor = false,
        maxSafeGustKmh = 45.0,
        baseCruiseMs = 18.0
    ),
    STANDARD_PLANE(
        displayName = "Standard Plane",
        shortLabel = "PLANE",
        ch2Label = "Aileron",
        ch3Label = "Elevator",
        ch4Label = "Rudder",
        ch5Label = "Flaps",
        motorCardTitle = "Motor Test (Capped ≤ 20%)",
        isMultirotor = false,
        maxSafeGustKmh = 48.0,
        baseCruiseMs = 18.0
    ),
    VTAIL_PLANE(
        displayName = "V-Tail Plane",
        shortLabel = "V-TAIL",
        ch2Label = "Aileron",
        ch3Label = "L-VTail",
        ch4Label = "R-VTail",
        ch5Label = "Flaps",
        motorCardTitle = "Motor Test (Capped ≤ 20%)",
        isMultirotor = false,
        maxSafeGustKmh = 46.0,
        baseCruiseMs = 18.0
    ),
    QUADROTOR(
        displayName = "Quadrotor",
        shortLabel = "QUAD",
        ch2Label = "Aux1 / Tilt",
        ch3Label = "Aux2 / Pan",
        ch4Label = "Aux3 / Drop",
        ch5Label = "Aux4",
        motorCardTitle = "Quad Motor Test (Capped ≤ 20%)",
        isMultirotor = true,
        maxSafeGustKmh = 38.0,
        baseCruiseMs = 12.0
    );

    companion object {
        fun fromStored(value: String?): FrameType =
            entries.firstOrNull { it.name == value } ?: FLYING_WING
    }
}

enum class LinkProfile(val label: String, val shortLabel: String) {
    WIFI("Local Wi-Fi", "Wi-Fi"),
    USB("USB Cable", "USB"),
    CELL_4G("4G / VPN", "4G");

    companion object {
        fun fromStored(value: String?): LinkProfile =
            entries.firstOrNull { it.name == value } ?: WIFI
    }
}

enum class VideoStreamProfile(val label: String, val queryParam: String) {
    GROUND_HD("Ground", "ground"),
    CELL_4G_LOW("4G Low-BW", "4g"),
    WEBRTC("4G WebRTC", "webrtc")
}

enum class LinkState {
    DISCONNECTED,
    CONNECTING,
    CONNECTED,
    RECONNECTING
}

data class FlightWeather(
    val windSpeedKmh: Double = 22.0,
    val windGustKmh: Double = 32.0,
    val windFromDeg: Double = 290.0,
    val tempC: Double = 18.5,
    val pressureHpa: Double = 1011.0,
    val cloudCoverPct: Int = 42,
    val weatherCode: Int = 2,
    val turbulenceLevel: String = "LIGHT",
    val source: String = "Default",
    val fetchedAt: String = ""
)

data class WeatherAdjustmentPayload(
    val enabled: Boolean = true,
    val wind_speed_kmh: Double = 22.0,
    val wind_gust_kmh: Double = 32.0,
    val wind_from_deg: Double = 290.0,
    val temp_c: Double = 18.5,
    val pressure_hpa: Double = 1011.0,
    val density_alt_delta_m: Int = 0,
    val turbulence: String = "LIGHT",
    val hazard_index: String = "LOW",
    val track_heading_deg: Double = 90.0,
    val crosswind_kmh: Double = 0.0,
    val headwind_kmh: Double = 0.0,
    val recommended_crab_deg: Double = 0.0,
    val target_airspeed_ms: Double = 18.0,
    val gust_margin_ms: Double = 0.0,
    val autopilot_gain_mode: String = "NORMAL",
    val motor_power_comp_pct: Double = 0.0,
    val gust_failsafe_limit_kmh: Double = 45.0,
    val failsafe_action: String = "NORMAL"
)

data class TelemetryPacket(
    val ts: Double = 0.0,
    val fc: FcStatus = FcStatus(),
    @SerializedName(value = "computer", alternate = ["pi"])
    val computer: ComputerStatus = ComputerStatus()
)

data class FcStatus(
    val connected: Boolean = false,
    val armed: Boolean = false,
    val mode: String = "UNKNOWN",
    val vbat: Double = 0.0,
    val roll: Double = 0.0,
    val pitch: Double = 0.0,
    val yaw: Double = 0.0,
    val baro_alt: Double = 0.0,
    val gps_fix: Int = 0,
    val sats: Int = 0,
    val lat: Double = 0.0,
    val lon: Double = 0.0
)

data class ComputerStatus(
    val cpu_temp: Double = 0.0,
    val storage_free_mb: Int = 0,
    val stage: String = "IDLE",
    val stage1_match_conf: Double = 0.0,
    val stage2_fps: Double = 0.0,
    val active_model: String = "",
    val link_type: String = ""
)

data class Waypoint(
    val seq: Int,
    val lat: Double,
    val lon: Double,
    val alt_m: Int,
    val action: String = "NAV" // "NAV" or "STAGE2_HANDOFF"
)

data class MissionPayload(
    val aircraft_name: String = "Aircraft-1",
    val frame_type: String = FrameType.FLYING_WING.name,
    val map_file: String,
    val dem_file: String,
    val sync_to_fc: Boolean = true,
    val cruise_alt_m: Int = 80,
    val waypoints: List<Waypoint>,
    val weather_adjustments: WeatherAdjustmentPayload? = null
)

data class VisionConfig(
    val stage1: Stage1Config = Stage1Config(),
    val stage2: Stage2Config = Stage2Config()
)

data class Stage1Config(
    val orb_features: Int = 500,
    val min_inliers: Int = 15,
    val search_window_tiles: Int = 3
)

enum class ApproachMode(val label: String, val shortLabel: String) {
    NET_CAPTURE("Net Capture", "NET"),
    OVERFLY_HOLD("Overfly Hold", "HOLD"),
    ORBIT_TARGET("Orbit Target", "ORBIT");

    companion object {
        fun fromStored(value: String?): ApproachMode =
            entries.firstOrNull { it.name == value } ?: NET_CAPTURE
    }
}

data class ApproachConfig(
    val approachMode: ApproachMode = ApproachMode.NET_CAPTURE,
    val handoffAltM: Int = 35,
    val captureAltM: Double = 2.0,
    val netAngleDeg: Int = 45,
    val glideSlopeDeg: Double = 10.0,
    val approachSpeedMs: Double = 15.0,
    val motorCutDistM: Int = 12,
    val minGoAroundAltM: Int = 18,
    val loiterRadiusM: Int = 65,
    val searchTimeoutSec: Int = 0
)

data class Stage2Config(
    val conf_threshold: Double = 0.45,
    val iou_threshold: Double = 0.50,
    val target_classes: List<Int> = listOf(0),
    val handoff_radius_m: Int = 150,
    val lost_target_action: String = "RESUME_STAGE1",
    val cam_mode: String = "DUAL",
    val reapproach_offset_m: Int = 130,
    val handoff_alt_m: Int = 35,
    val approach_mode: String = ApproachMode.NET_CAPTURE.name,
    val capture_alt_m: Double = 2.0,
    val net_angle_deg: Int = 45,
    val glide_slope_deg: Double = 10.0,
    val approach_speed_ms: Double = 15.0,
    val motor_cut_dist_m: Int = 12,
    val min_go_around_alt_m: Int = 18,
    val s2_loiter_radius_m: Int = 65,
    val s2_search_timeout_s: Int = 0
)
