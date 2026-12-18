package com.mc01.gcs.api

data class TelemetryPacket(
    val ts: Double = 0.0,
    val fc: FcStatus = FcStatus(),
    val pi: PiStatus = PiStatus()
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

data class PiStatus(
    val cpu_temp: Double = 0.0,
    val storage_free_mb: Int = 0,
    val stage: String = "IDLE",
    val stage1_match_conf: Double = 0.0,
    val stage2_fps: Double = 0.0,
    val active_model: String = ""
)

data class Waypoint(
    val seq: Int,
    val lat: Double,
    val lon: Double,
    val alt_m: Int,
    val action: String = "NAV" // "NAV" or "STAGE2_HANDOFF"
)

data class MissionPayload(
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
