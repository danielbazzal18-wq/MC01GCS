package com.mc01.gcs.v61

import org.json.JSONObject
import kotlin.math.*

enum class BatteryChemistry(
    val vFull: Double,
    val vNom: Double,
    val vEmpty: Double,
    val rCellOhm: Double
) {
    LIPO(4.20, 3.70, 3.50, 0.014),
    LIION(4.20, 3.60, 3.00, 0.026),
    LIHV(4.35, 3.80, 3.50, 0.015);

    companion object {
        fun fromString(s: String?): BatteryChemistry =
            entries.firstOrNull { it.name.equals(s?.trim(), ignoreCase = true) } ?: LIION
    }
}

data class BatteryProfile(
    val capacityMah: Double = 4000.0,
    val cells: Int = 4,
    val chemistry: BatteryChemistry = BatteryChemistry.LIION,
    val usableFraction: Double = 0.80,
    val avionicsWatts: Double = 10.0,      // Raspberry Pi 5 + FC + 2x SDS2101 servos
    val cruiseCurrentA: Double = 8.0,      // Expected total cruise draw at TRIM_THROTTLE (58%)
    val maxMotorAmps: Double = 24.0,
    val cruiseThrottlePct: Double = 58.0,
    val cruiseSpeedMs: Double = 18.0,
    val airframeMassKg: Double = 0.85,
    val propEfficiency: Double = 0.62
) {
    fun totalWh(): Double = (capacityMah / 1000.0) * cells * chemistry.vNom
    fun usableWh(): Double = totalWh() * usableFraction.coerceIn(0.2, 0.98)
    fun cruiseWatts(): Double = max(avionicsWatts + 5.0, cruiseCurrentA * cells * chemistry.vNom)

    fun packOcv(soc: Double): Double {
        val s = soc.coerceIn(0.0, 1.0)
        val vCell = when {
            s >= 0.85 -> chemistry.vNom + (chemistry.vFull - chemistry.vNom) * (0.45 + 0.55 * ((s - 0.85) / 0.15))
            s >= 0.20 -> chemistry.vEmpty + (chemistry.vNom - chemistry.vEmpty) * (0.25 + 0.75 * ((s - 0.20) / 0.65))
            else -> chemistry.vEmpty + (chemistry.vNom - chemistry.vEmpty) * (0.25 * (s / 0.20))
        }
        return vCell * cells
    }

    fun socFromVoltage(vbat: Double): Double {
        if (vbat <= 1.0 || cells <= 0) return 1.0
        val vCell = vbat / cells.toDouble()
        return ((vCell - chemistry.vEmpty) / max(0.1, chemistry.vFull - chemistry.vEmpty)).coerceIn(0.0, 1.0)
    }

    fun toJson(): JSONObject = JSONObject().apply {
        put("capacity_mah", capacityMah)
        put("cells", cells)
        put("chemistry", chemistry.name)
        put("usable_fraction", usableFraction)
        put("avionics_watts", avionicsWatts)
        put("cruise_current_a", cruiseCurrentA)
        put("max_motor_amps", maxMotorAmps)
        put("cruise_throttle_pct", cruiseThrottlePct)
        put("cruise_speed_ms", cruiseSpeedMs)
        put("airframe_mass_kg", airframeMassKg)
        put("prop_efficiency", propEfficiency)
    }
}

data class MissionPoint(val lat: Double, val lon: Double, val altM: Double = 80.0)

data class PreflightEndurance(
    val totalWh: Double = 57.6,
    val usableWh: Double = 46.1,
    val cruiseWatts: Double = 115.2,
    val estTotalFlightMin: Double = 24.0,
    val estMaxRangeKm: Double = 25.9,
    val missionDistKm: Double = 0.0,
    val missionEstMin: Double = 0.0,
    val missionEstWh: Double = 0.0,
    val missionMarginMin: Double = 24.0,
    val verdict: String = "READY"
)

data class SimBatteryState(
    val elapsedSec: Double = 0.0,
    val vbat: Double = 16.8,
    val amps: Double = 0.7,
    val powerW: Double = 10.0,
    val socPct: Double = 100.0,
    val mahUsed: Double = 0.0,
    val mahRemaining: Double = 4000.0,
    val whRemaining: Double = 46.0,
    val estRemainingMin: Double = 24.0,
    val estRangeKm: Double = 25.9,
    val motorCut: Boolean = false,
    val lowBattRtl: Boolean = false
)

data class FusedCopilotSnapshot(
    val navMode: String = "STANDBY",
    val mapLoaded: String = "",
    val flowInliers: Int = 0,
    val groundSpeedMs: Double = 0.0,
    val crabAngleDeg: Double = 0.0,
    val orbKeypoints: Int = 0,
    val orbMapLocked: Boolean = false,
    val orbMapInliers: Int = 0,
    val posStdM: Double = 15.0,
    val gpsSpoofSuspected: Boolean = false,
    val activeEkfSrc: Int = 1,
    val ekfSwitchReason: String = "LAUNCH_GPS",
    val autoEkfSwitch: Boolean = true,
    val odomSentCount: Int = 0,
    val estRemainingMin: Double = 0.0,
    val estTotalFlightMin: Double = 0.0,
    val missionMarginMin: Double = 0.0,
    val batteryVerdict: String = "READY",
    val hasLivePiData: Boolean = false
) {
    companion object {
        fun fromHealthJson(healthStr: String): FusedCopilotSnapshot {
            return runCatching {
                val health = JSONObject(healthStr)
                val vis = health.optJSONObject("vision") ?: JSONObject()
                val fn = vis.optJSONObject("fused_nav") ?: JSONObject()
                val cp = vis.optJSONObject("copilot") ?: JSONObject()
                val bat = health.optJSONObject("battery") ?: vis.optJSONObject("battery") ?: JSONObject()
                val pre = bat.optJSONObject("preflight") ?: JSONObject()
                val live = bat.optJSONObject("live") ?: JSONObject()
                FusedCopilotSnapshot(
                    navMode = fn.optString("mode", "STANDBY"),
                    mapLoaded = fn.optString("map_loaded", ""),
                    flowInliers = fn.optInt("flow_inliers", 0),
                    groundSpeedMs = fn.optDouble("ground_speed_ms", 0.0),
                    crabAngleDeg = fn.optDouble("crab_angle_deg", 0.0),
                    orbKeypoints = fn.optInt("orb_keypoints", 0),
                    orbMapLocked = fn.optBoolean("orb_map_locked", false),
                    orbMapInliers = fn.optInt("orb_map_inliers", 0),
                    posStdM = fn.optDouble("pos_std_m", 15.0),
                    gpsSpoofSuspected = fn.optBoolean("gps_spoof_suspected", false),
                    activeEkfSrc = cp.optInt("active_ekf_src", 1),
                    ekfSwitchReason = cp.optString("ekf_switch_reason", "LAUNCH_GPS"),
                    autoEkfSwitch = cp.optBoolean("auto_ekf_switch", true),
                    odomSentCount = cp.optInt("odom_sent_count", 0),
                    estRemainingMin = live.optDouble("est_remaining_min", pre.optDouble("est_total_flight_min", 0.0)),
                    estTotalFlightMin = pre.optDouble("est_total_flight_min", 0.0),
                    missionMarginMin = pre.optDouble("mission_margin_min", 0.0),
                    batteryVerdict = pre.optString("verdict", "READY"),
                    hasLivePiData = fn.length() > 0 || cp.length() > 0
                )
            }.getOrDefault(FusedCopilotSnapshot())
        }
    }
}

class FlightTimeEstimator(var profile: BatteryProfile = BatteryProfile()) {

    private var simElapsedS = 0.0
    private var simMahUsed = 0.0
    private var simWhUsed = 0.0
    private var simSoc = 1.0
    private var simPowerEmaW = profile.cruiseWatts()
    private var lastSimState: SimBatteryState = SimBatteryState()

    init {
        resetSim(1.0)
    }

    fun haversineM(a: MissionPoint, b: MissionPoint): Double {
        val r = 6378137.0
        val p1 = Math.toRadians(a.lat)
        val p2 = Math.toRadians(b.lat)
        val dp = Math.toRadians(b.lat - a.lat)
        val dl = Math.toRadians(b.lon - a.lon)
        val h = sin(dp / 2).pow(2) + cos(p1) * cos(p2) * sin(dl / 2).pow(2)
        return 2.0 * r * atan2(sqrt(h), sqrt(max(0.0, 1.0 - h)))
    }

    fun estimateFromAeroPower(aeroElecPowerW: Double, cruiseSpeedMs: Double): Pair<Double, Double> {
        val totalW = max(profile.avionicsWatts + 5.0, aeroElecPowerW + profile.avionicsWatts)
        val flightMin = (profile.usableWh() / totalW) * 60.0
        val rangeKm = (flightMin * 60.0 * max(5.0, cruiseSpeedMs)) / 1000.0
        return Pair(round1(flightMin), round2(rangeKm))
    }

    fun estimatePreflight(
        stage1Wps: List<MissionPoint>,
        s2Wp: MissionPoint? = null,
        loiterPts: List<MissionPoint> = emptyList(),
        loiterRepeats: Int = 3
    ): PreflightEndurance {
        val totalWh = profile.totalWh()
        val usableWh = profile.usableWh()
        val cruiseW = profile.cruiseWatts()
        val estTotalMin = (usableWh / max(1.0, cruiseW)) * 60.0
        val estMaxRangeKm = (estTotalMin * 60.0 * profile.cruiseSpeedMs) / 1000.0

        val route = stage1Wps.toMutableList().apply { if (s2Wp != null) add(s2Wp) }
        var s1DistM = 0.0
        var maxAltM = 0.0
        for (i in route.indices) {
            maxAltM = max(maxAltM, route[i].altM)
            if (i > 0) s1DistM += haversineM(route[i - 1], route[i])
        }

        val loiterLoopM = when {
            loiterPts.size >= 2 -> loiterPts.indices.sumOf { i ->
                haversineM(loiterPts[i], loiterPts[(i + 1) % loiterPts.size])
            }
            s2Wp != null -> 2.0 * PI * 95.0
            else -> 0.0
        }
        val loiterDistM = if (s2Wp != null) loiterLoopM * max(1, loiterRepeats) else 0.0
        val totalDistM = s1DistM + loiterDistM

        val climbWh = (profile.airframeMassKg * 9.81 * max(30.0, maxAltM) / max(0.3, profile.propEfficiency)) / 3600.0
        val s1TimeS = s1DistM / max(5.0, profile.cruiseSpeedMs)
        val loiterTimeS = loiterDistM / max(5.0, profile.cruiseSpeedMs * 0.92)
        val propCruiseW = max(0.0, cruiseW - profile.avionicsWatts)
        val loiterW = profile.avionicsWatts + propCruiseW * 1.28

        val missionWh = climbWh + (s1TimeS * cruiseW + loiterTimeS * loiterW) / 3600.0
        val missionMin = if (totalDistM > 10.0) (s1TimeS + loiterTimeS + 20.0) / 60.0 else 0.0
        val marginMin = estTotalMin - missionMin
        val marginWh = usableWh - missionWh

        val verdict = when {
            totalDistM <= 10.0 -> "READY"
            marginWh < 0.0 || marginMin < 0.0 -> "INSUFFICIENT_BATTERY"
            marginMin < 4.0 || (marginWh / max(1.0, usableWh)) < 0.15 -> "TIGHT_MARGIN"
            else -> "OK"
        }

        return PreflightEndurance(
            totalWh = round1(totalWh),
            usableWh = round1(usableWh),
            cruiseWatts = round1(cruiseW),
            estTotalFlightMin = round1(estTotalMin),
            estMaxRangeKm = round2(estMaxRangeKm),
            missionDistKm = round2(totalDistM / 1000.0),
            missionEstMin = round1(missionMin),
            missionEstWh = round2(missionWh),
            missionMarginMin = round1(marginMin),
            verdict = verdict
        )
    }

    fun resetSim(initialSoc: Double = 1.0): SimBatteryState {
        val s = initialSoc.coerceIn(0.05, 1.0)
        simElapsedS = 0.0
        simSoc = s
        simMahUsed = profile.capacityMah * (1.0 - s)
        simWhUsed = profile.totalWh() * (1.0 - s)
        simPowerEmaW = profile.cruiseWatts()
        val ocv = profile.packOcv(s)
        val remWh = max(0.0, profile.usableWh() - simWhUsed)
        val remMin = (remWh / max(1.0, profile.cruiseWatts())) * 60.0
        lastSimState = SimBatteryState(
            elapsedSec = 0.0,
            vbat = round2(ocv),
            amps = round2(profile.avionicsWatts / max(6.0, ocv)),
            powerW = round1(profile.avionicsWatts),
            socPct = round1(s * 100.0),
            mahUsed = round1(simMahUsed),
            mahRemaining = round1(max(0.0, profile.capacityMah - simMahUsed)),
            whRemaining = round2(remWh),
            estRemainingMin = round1(remMin),
            estRangeKm = round2((remMin * 60.0 * profile.cruiseSpeedMs) / 1000.0),
            motorCut = false,
            lowBattRtl = false
        )
        return lastSimState
    }

    fun stepSim(
        dtSec: Double,
        throttlePct: Double = profile.cruiseThrottlePct,
        pitchDeg: Double = 0.0,
        rollDeg: Double = 0.0,
        speedMs: Double = profile.cruiseSpeedMs,
        stage: String = "STAGE1_NAV",
        motorCut: Boolean = false,
        measuredPropWatts: Double? = null
    ): SimBatteryState {
        val dt = dtSec.coerceIn(0.0, 5.0)
        val ocv = profile.packOcv(simSoc)
        val rInt = profile.chemistry.rCellOhm * profile.cells
        val stageUp = stage.uppercase()
        val isCut = motorCut || stageUp == "MOTOR_CUT" || stageUp == "NET_CAPTURED"

        var propW = 0.0
        if (!isCut && throttlePct > 1.0) {
            if (measuredPropWatts != null && measuredPropWatts > 1.0) {
                propW = measuredPropWatts
            } else {
                val tau = (throttlePct / 100.0).coerceIn(0.0, 1.0)
                val tauCruise = max(0.15, profile.cruiseThrottlePct / 100.0)
                val basePropW = max(5.0, profile.cruiseWatts() - profile.avionicsWatts)
                propW = basePropW * (tau / tauCruise).pow(2.2)

                val vz = speedMs * sin(Math.toRadians(pitchDeg.coerceIn(-30.0, 35.0)))
                if (vz > 0.2) {
                    propW += (profile.airframeMassKg * 9.81 * vz) / max(0.35, profile.propEfficiency)
                }

                val loadFactor = 1.0 / max(0.5, cos(Math.toRadians(min(60.0, abs(rollDeg)))))
                propW *= (0.65 + 0.35 * loadFactor * loadFactor)
            }
        }

        val totalW = profile.avionicsWatts + propW
        val disc = max(0.0, ocv * ocv - 4.0 * rInt * totalW)
        val amps = (ocv - sqrt(disc)) / max(1e-4, 2.0 * rInt)
        val vLoad = max(profile.chemistry.vEmpty * profile.cells * 0.85, ocv - amps * rInt)

        if (dt > 0.0) {
            simElapsedS += dt
            simMahUsed += (amps * dt) / 3.6
            simWhUsed += (totalW * dt) / 3600.0
            simSoc = max(0.0, 1.0 - (simWhUsed / max(1.0, profile.totalWh())))
            if (!isCut) {
                simPowerEmaW = 0.92 * simPowerEmaW + 0.08 * totalW
            }
        }

        val remUsableWh = max(0.0, profile.usableWh() - simWhUsed)
        val refW = max(profile.avionicsWatts, if (isCut) profile.avionicsWatts else simPowerEmaW)
        val remMin = (remUsableWh / refW) * 60.0
        val lowRtl = simSoc <= (1.0 - profile.usableFraction + 0.02) || remMin <= 1.5

        lastSimState = SimBatteryState(
            elapsedSec = round1(simElapsedS),
            vbat = round2(vLoad),
            amps = round2(amps),
            powerW = round1(totalW),
            socPct = round1(simSoc * 100.0),
            mahUsed = round1(simMahUsed),
            mahRemaining = round1(max(0.0, profile.capacityMah - simMahUsed)),
            whRemaining = round2(remUsableWh),
            estRemainingMin = round1(remMin),
            estRangeKm = round2((remMin * 60.0 * max(5.0, speedMs)) / 1000.0),
            motorCut = isCut,
            lowBattRtl = lowRtl
        )
        return lastSimState
    }

    fun currentSimState(): SimBatteryState = lastSimState

    private fun round1(v: Double): Double = round(v * 10.0) / 10.0
    private fun round2(v: Double): Double = round(v * 100.0) / 100.0
}
