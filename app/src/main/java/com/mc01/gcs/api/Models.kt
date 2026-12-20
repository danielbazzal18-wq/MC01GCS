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
    val isMultirotor: Boolean
) {
    FLYING_WING(
        displayName = "Flying Wing",
        shortLabel = "WING",
        ch2Label = "L-Elevon",
        ch3Label = "R-Elevon",
        ch4Label = "L-Flap",
        ch5Label = "R-Flap",
        motorCardTitle = "Motor Test (Capped ≤ 20%)",
        isMultirotor = false
    ),
    STANDARD_PLANE(
        displayName = "Standard Plane",
        shortLabel = "PLANE",
        ch2Label = "Aileron",
        ch3Label = "Elevator",
        ch4Label = "Rudder",
        ch5Label = "Flaps",
        motorCardTitle = "Motor Test (Capped ≤ 20%)",
        isMultirotor = false
    ),
    VTAIL_PLANE(
        displayName = "V-Tail Plane",
        shortLabel = "V-TAIL",
        ch2Label = "Aileron",
        ch3Label = "L-VTail",
        ch4Label = "R-VTail",
        ch5Label = "Flaps",
        motorCardTitle = "Motor Test (Capped ≤ 20%)",
        isMultirotor = false
    ),
    QUADROTOR(
        displayName = "Quadrotor",
        shortLabel = "QUAD",
        ch2Label = "Aux1 / Tilt",
        ch3Label = "Aux2 / Pan",
        ch4Label = "Aux3 / Drop",
        ch5Label = "Aux4",
        motorCardTitle = "Quad Motor Test (Capped ≤ 20%)",
        isMultirotor = true
    );

    companion object {
        fun fromStored(value: String?): FrameType =
            entries.firstOrNull { it.name == value } ?: FLYING_WING
    }
}

enum class LinkProfile(val label: String, val shortLabel: String) {
    WIFI("Local Wi-Fi", "Wi-Fi"),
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
    val waypoints: List<Waypoint>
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

data class Stage2Config(
    val conf_threshold: Double = 0.45,
    val iou_threshold: Double = 0.50,
    val target_classes: List<Int> = listOf(0),
    val handoff_radius_m: Int = 150,
    val lost_target_action: String = "RESUME_STAGE1"
)
