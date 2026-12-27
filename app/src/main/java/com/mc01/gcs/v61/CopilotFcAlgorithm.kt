package com.mc01.gcs.v61

import kotlin.math.*

/**
 * GS v6.1 — Matching ArduPlane FC + Pi 5 Optical Copilot Algorithm (RC-less & Pitot-less)
 * Mirrors mavlink_fused_bridge.py, stage1_fused_nav.py, and gs_copilot_watchdog.lua.
 */

enum class FcMode { AUTO, GUIDED, RTL, LAND }

enum class EkfSourceSet(val id: Int, val label: String) {
    SRC1_GPS(1, "SRC1: Launch / Emerg GPS"),
    SRC2_VISION(2, "SRC2: Fused Flow + ORB"),
    SRC3_HOLD(3, "SRC3: Inertial Hold")
}

enum class CopilotStage {
    TAKEOFF,
    STAGE1_NAV,
    S2_INBOUND_SCAN,
    DUAL_SCAN,
    STAGE2_FRONT,
    DOWN_REAPPROACH,
    MOTOR_CUT,
    FALLBACK_LAND
}

enum class MissionCmd(val mavCmd: Int, val tag: String) {
    NAV_TAKEOFF(22, "AUTO_TAKEOFF"),
    NAV_WAYPOINT(16, "NAV"),
    S2_WP(16, "S2_WP"),
    S2_LOITER(16, "S2_LOITER"),
    DO_JUMP(177, "DO_JUMP_LOITER"),
    DO_LAND_START(189, "DO_LAND_START"),
    FALLBACK_IAF(16, "FALLBACK_IAF"),
    NAV_LAND(21, "FALLBACK_NAV_LAND_S2"),
    RTL(20, "FALLBACK_RTL")
}

data class CopilotMissionItem(
    val seq: Int,
    val cmd: MissionCmd,
    val lat: Double,
    val lon: Double,
    val altM: Double,
    val p1: Double = 0.0,
    val p2: Double = 0.0
)

data class MissionSeqMap(
    val takeoffSeq: Int = -1,
    val s1Start: Int = 0,
    val s1End: Int = -1,
    val s2WpSeq: Int = -1,
    val loiterStartSeq: Int = -1,
    val loiterEndSeq: Int = -1,
    val doJumpSeq: Int = -1,
    val fallbackStartSeq: Int = -1
)

data class PitotlessEnvelope(
    val trimThrottlePct: Double = 58.0,
    val limPitchMaxDeg: Double = 20.0,
    val limPitchMinDeg: Double = -18.0,
    val limRollMaxDeg: Double = 45.0,
    val turnLeadBankDeg: Double = 41.0,
    val navL1PeriodSec: Double = 15.0,
    val wpRadiusM: Double = 25.0,
    val watchdogTimeoutSec: Double = 3.5,
    val minOrbStreakForSrc2: Int = 3
)

data class CopilotSimState(
    val fcMode: FcMode = FcMode.AUTO,
    val ekfSource: EkfSourceSet = EkfSourceSet.SRC1_GPS,
    val ekfReason: String = "LAUNCH_GPS",
    val stage: CopilotStage = CopilotStage.STAGE1_NAV,
    val missionSeq: Int = 0,
    val unifiedItemCount: Int = 0,
    val loiterLoopsLeft: Int = 3,
    val piAlive: Boolean = true,
    val piSilenceSec: Double = 0.0,
    val watchdogTripped: Boolean = false,
    val orbMapLocked: Boolean = false,
    val orbLockStreak: Int = 0,
    val gpsHealthy: Boolean = true,
    val gpsSpoofSuspected: Boolean = false,
    val visionValid: Boolean = true,
    val netTargetLocked: Boolean = false,
    val motorCut: Boolean = false,
    val turnLeadDistM: Double = 0.0,
    val commandedThrottlePct: Double = 58.0,
    val lastEvent: String = "Autonomous Copilot Ready (RC-less/Pitot-less)"
)

object CopilotMissionBuilder {
    private const val EARTH_R = 6378137.0

    fun offsetLatLon(lat: Double, lon: Double, distM: Double, bearingDeg: Double): Pair<Double, Double> {
        val brg = Math.toRadians(bearingDeg)
        val newLat = lat + Math.toDegrees((distM * cos(brg)) / EARTH_R)
        val newLon = lon + Math.toDegrees((distM * sin(brg)) / (EARTH_R * max(1e-6, cos(Math.toRadians(lat)))))
        return Pair(round(newLat * 1e7) / 1e7, round(newLon * 1e7) / 1e7)
    }

    fun bearingBetween(lat1: Double, lon1: Double, lat2: Double, lon2: Double): Double {
        val dLat = Math.toRadians(lat2 - lat1)
        val dLon = Math.toRadians(lon2 - lon1) * cos(Math.toRadians((lat1 + lat2) * 0.5))
        return (Math.toDegrees(atan2(dLon, dLat)) + 360.0) % 360.0
    }

    fun buildUnifiedMission(
        stage1Wps: List<MissionPoint>,
        s2Wp: MissionPoint?,
        loiterPts: List<MissionPoint> = emptyList(),
        handoffAltM: Double = 35.0,
        captureAltM: Double = 2.0,
        loiterJumpRepeats: Int = 3,
        fallbackRtl: Boolean = false,
        approachIafDistM: Double = 115.0,
        includeAutoTakeoff: Boolean = true,
        takeoffPitchDeg: Double = 15.0,
        takeoffAltM: Double = 40.0
    ): Pair<List<CopilotMissionItem>, MissionSeqMap> {
        val items = mutableListOf<CopilotMissionItem>()
        var takeoffSeq = -1
        var s2Seq = -1
        var loiterStart = -1
        var loiterEnd = -1
        var doJumpSeq = -1
        var fallbackStart = -1

        if (includeAutoTakeoff && stage1Wps.isNotEmpty()) {
            takeoffSeq = items.size
            items += CopilotMissionItem(items.size, MissionCmd.NAV_TAKEOFF, stage1Wps[0].lat, stage1Wps[0].lon, takeoffAltM, p1 = takeoffPitchDeg)
        }

        val s1Start = items.size
        for (wp in stage1Wps) {
            items += CopilotMissionItem(items.size, MissionCmd.NAV_WAYPOINT, wp.lat, wp.lon, wp.altM)
        }
        val s1End = items.size - 1

        if (s2Wp != null) {
            val s2Alt = if (s2Wp.altM > 5.0) s2Wp.altM else handoffAltM
            s2Seq = items.size
            items += CopilotMissionItem(items.size, MissionCmd.S2_WP, s2Wp.lat, s2Wp.lon, s2Alt)

            val effLoiter = if (loiterPts.isNotEmpty()) loiterPts else listOf(45.0, 135.0, 225.0, 315.0).map { b ->
                val (llat, llon) = offsetLatLon(s2Wp.lat, s2Wp.lon, 95.0, b)
                MissionPoint(llat, llon, s2Alt)
            }
            loiterStart = items.size
            for (pt in effLoiter) {
                items += CopilotMissionItem(items.size, MissionCmd.S2_LOITER, pt.lat, pt.lon, pt.altM)
            }
            loiterEnd = items.size - 1

            if (loiterJumpRepeats > 0) {
                doJumpSeq = items.size
                items += CopilotMissionItem(
                    items.size, MissionCmd.DO_JUMP, 0.0, 0.0, 0.0,
                    p1 = loiterStart.toDouble(), p2 = loiterJumpRepeats.toDouble()
                )
            }

            fallbackStart = items.size
            if (fallbackRtl) {
                items += CopilotMissionItem(items.size, MissionCmd.RTL, 0.0, 0.0, 0.0)
            } else {
                val appHdg = if (stage1Wps.isNotEmpty()) {
                    bearingBetween(stage1Wps.last().lat, stage1Wps.last().lon, s2Wp.lat, s2Wp.lon)
                } else 0.0
                val (iafLat, iafLon) = offsetLatLon(s2Wp.lat, s2Wp.lon, approachIafDistM, (appHdg + 180.0) % 360.0)
                items += CopilotMissionItem(items.size, MissionCmd.DO_LAND_START, iafLat, iafLon, s2Alt)
                items += CopilotMissionItem(items.size, MissionCmd.FALLBACK_IAF, iafLat, iafLon, max(20.0, s2Alt * 0.75))
                items += CopilotMissionItem(items.size, MissionCmd.NAV_LAND, s2Wp.lat, s2Wp.lon, captureAltM)
            }
        }

        val map = MissionSeqMap(takeoffSeq, s1Start, s1End, s2Seq, loiterStart, loiterEnd, doJumpSeq, fallbackStart)
        return Pair(items, map)
    }
}

class CopilotFcController(val env: PitotlessEnvelope = PitotlessEnvelope()) {
    var state: CopilotSimState = CopilotSimState()
        private set

    private var seqMap: MissionSeqMap = MissionSeqMap()
    private var totalItems: Int = 0
    private var orbAccumSec: Double = 0.0

    fun loadMission(items: List<CopilotMissionItem>, map: MissionSeqMap, loiterRepeats: Int = 3): CopilotSimState {
        seqMap = map
        totalItems = items.size
        orbAccumSec = 0.0
        state = CopilotSimState(
            fcMode = FcMode.AUTO,
            ekfSource = EkfSourceSet.SRC1_GPS,
            ekfReason = "LAUNCH_GPS",
            stage = if (map.takeoffSeq >= 0) CopilotStage.TAKEOFF else CopilotStage.STAGE1_NAV,
            missionSeq = 0,
            unifiedItemCount = items.size,
            loiterLoopsLeft = loiterRepeats,
            commandedThrottlePct = env.trimThrottlePct,
            lastEvent = "FC Mission Ready (${items.size} items: TO+S1+S2+LOITER+DO_JUMP+Fallback)"
        )
        return state
    }

    fun computeTurnLeadM(groundSpeedMs: Double, turnAngleDeg: Double): Double {
        val g = 9.81
        val rMin = (groundSpeedMs * groundSpeedMs) / (g * tan(Math.toRadians(env.turnLeadBankDeg)))
        val halfAngle = Math.toRadians(turnAngleDeg.coerceIn(10.0, 150.0) * 0.5)
        return round((rMin * 0.82 * tan(halfAngle)).coerceIn(env.wpRadiusM, 120.0) * 10.0) / 10.0
    }

    fun step(
        dtSec: Double,
        missionSeq: Int,
        groundSpeedMs: Double,
        turnAngleDeg: Double = 60.0,
        piAlive: Boolean = state.piAlive,
        orbMapLocked: Boolean = state.orbMapLocked,
        visionValid: Boolean = state.visionValid,
        gpsHealthy: Boolean = state.gpsHealthy,
        gpsSpoofed: Boolean = state.gpsSpoofSuspected,
        netLocked: Boolean = state.netTargetLocked,
        distToNetM: Double = 999.0,
        lowBattRtl: Boolean = false,
        simMotorCut: Boolean = false
    ): CopilotSimState {
        var fcMode = state.fcMode
        var ekf = state.ekfSource
        var ekfReason = state.ekfReason
        val silence = if (piAlive) 0.0 else state.piSilenceSec + dtSec
        var tripped = state.watchdogTripped
        var motorCut = simMotorCut
        var event = state.lastEvent

        if (piAlive && orbMapLocked && visionValid) {
            orbAccumSec += dtSec
        } else {
            orbAccumSec = 0.0
        }
        val streak = (orbAccumSec / 0.45).toInt()

        if (lowBattRtl && fcMode != FcMode.RTL && !motorCut) {
            fcMode = FcMode.RTL
            event = "BATT_FS_LOW_ACT -> RTL (Reserve Reached)"
        }

        // ArduPlane Lua Watchdog (gs_copilot_watchdog.lua: 3.5s Pi heartbeat timeout)
        if (!piAlive && silence > env.watchdogTimeoutSec && !tripped) {
            tripped = true
            if (fcMode == FcMode.GUIDED) {
                fcMode = FcMode.AUTO
                motorCut = false
                event = "Lua Watchdog: Pi >3.5s -> GUIDED to AUTO"
            } else {
                event = "Lua Watchdog: Pi lost >3.5s -> FC continues AUTO"
            }
            if (gpsHealthy && !gpsSpoofed) {
                ekf = EkfSourceSet.SRC1_GPS
                ekfReason = "WATCHDOG_EMERG_GPS"
            } else {
                ekf = EkfSourceSet.SRC3_HOLD
                ekfReason = "WATCHDOG_INERTIAL_HOLD"
            }
        } else if (piAlive && tripped) {
            tripped = false
            event = "Pi Copilot restored @ SEQ $missionSeq (re-syncing ORB)"
        }

        // Autonomous Pi Copilot EKF3 Switching (SRC1 <-> SRC2 <-> SRC3)
        if (piAlive && (fcMode == FcMode.AUTO || fcMode == FcMode.GUIDED)) {
            if (ekf == EkfSourceSet.SRC1_GPS || ekf == EkfSourceSet.SRC3_HOLD) {
                if (orbMapLocked && visionValid && streak >= env.minOrbStreakForSrc2) {
                    ekf = EkfSourceSet.SRC2_VISION
                    ekfReason = "ORB_SUSTAINED_LOCK"
                    event = "EKF3 -> SRC2 (Fused Optical Flow + ORB)"
                } else if (ekf == EkfSourceSet.SRC1_GPS && gpsSpoofed && visionValid) {
                    ekf = EkfSourceSet.SRC2_VISION
                    ekfReason = "GPS_SPOOF_GUARD"
                    event = "GPS Spoof Detected! EKF3 -> SRC2 Vision"
                }
            } else if (ekf == EkfSourceSet.SRC2_VISION && !visionValid) {
                if (!gpsSpoofed && gpsHealthy) {
                    ekf = EkfSourceSet.SRC1_GPS
                    ekfReason = "VISION_LOST_EMERG_GPS"
                    event = "Vision dropout -> SRC1 Emergency GPS"
                } else {
                    ekf = EkfSourceSet.SRC3_HOLD
                    ekfReason = "VISION_LOST_INERTIAL_HOLD"
                    event = "Vision dropout + GPS bad -> SRC3 Inertial Hold"
                }
            }
        }

        val stage = when {
            motorCut -> CopilotStage.MOTOR_CUT
            piAlive && netLocked && visionValid && fcMode != FcMode.RTL -> {
                fcMode = FcMode.GUIDED
                if (distToNetM <= 18.0) {
                    motorCut = true
                    CopilotStage.MOTOR_CUT
                } else {
                    CopilotStage.STAGE2_FRONT
                }
            }
            seqMap.fallbackStartSeq >= 0 && missionSeq >= seqMap.fallbackStartSeq -> CopilotStage.FALLBACK_LAND
            seqMap.loiterStartSeq >= 0 && missionSeq >= seqMap.loiterStartSeq -> CopilotStage.DUAL_SCAN
            seqMap.s2WpSeq >= 0 && missionSeq >= seqMap.s2WpSeq -> CopilotStage.S2_INBOUND_SCAN
            else -> CopilotStage.STAGE1_NAV
        }

        if (!netLocked && fcMode == FcMode.GUIDED && piAlive) {
            fcMode = FcMode.AUTO
        }

        val cmdThrottle = when {
            motorCut -> 0.0
            stage == CopilotStage.TAKEOFF -> 90.0
            stage == CopilotStage.DUAL_SCAN -> (env.trimThrottlePct + 7.0).coerceAtMost(85.0)
            stage == CopilotStage.FALLBACK_LAND -> 20.0
            else -> env.trimThrottlePct
        }

        state = state.copy(
            fcMode = fcMode,
            ekfSource = ekf,
            ekfReason = ekfReason,
            stage = stage,
            missionSeq = missionSeq,
            unifiedItemCount = totalItems,
            piAlive = piAlive,
            piSilenceSec = round(silence * 10.0) / 10.0,
            watchdogTripped = tripped,
            orbMapLocked = orbMapLocked && visionValid && piAlive,
            orbLockStreak = streak,
            gpsHealthy = gpsHealthy,
            gpsSpoofSuspected = gpsSpoofed,
            visionValid = visionValid,
            netTargetLocked = netLocked && piAlive && visionValid,
            motorCut = motorCut,
            turnLeadDistM = computeTurnLeadM(groundSpeedMs, turnAngleDeg),
            commandedThrottlePct = cmdThrottle,
            lastEvent = event
        )
        return state
    }
}
