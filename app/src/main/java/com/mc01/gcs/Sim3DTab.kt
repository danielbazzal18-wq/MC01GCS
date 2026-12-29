@file:OptIn(ExperimentalMaterial3Api::class)

package com.mc01.gcs

import android.database.sqlite.SQLiteDatabase
import android.graphics.Bitmap
import android.graphics.BitmapFactory
import android.graphics.BitmapShader
import android.graphics.Canvas as AndroidCanvas
import android.graphics.Color as AndroidColor
import android.graphics.Paint as AndroidPaint
import android.graphics.Rect
import android.graphics.RectF
import android.graphics.Shader
import android.os.Handler
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.background
import androidx.compose.foundation.gestures.detectDragGestures
import androidx.compose.foundation.layout.*
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.verticalScroll
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.*
import androidx.compose.material3.*
import androidx.compose.runtime.*
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.draw.clipToBounds
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.Path
import androidx.compose.ui.graphics.StrokeCap
import androidx.compose.ui.graphics.drawscope.DrawScope
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.graphics.drawscope.drawIntoCanvas
import androidx.compose.ui.graphics.nativeCanvas
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.mc01.gcs.api.ApproachConfig
import com.mc01.gcs.api.ApproachMode
import com.mc01.gcs.api.ComputerApiClient
import com.mc01.gcs.api.FlightWeather
import com.mc01.gcs.api.FrameType
import com.mc01.gcs.api.Stage1Config
import com.mc01.gcs.api.Stage2Config
import com.mc01.gcs.api.TelemetryPacket
import com.mc01.gcs.api.VisionConfig
import com.mc01.gcs.api.Waypoint
import com.mc01.gcs.api.WeatherAdjustmentPayload
import com.mc01.gcs.v61.*
import kotlinx.coroutines.delay
import java.io.File
import kotlin.math.*

private enum class SimCamMode(val label: String) {
    CHASE("Chase"),
    ORBIT("Orbit"),
    OVERVIEW("Top 3D")
}

private enum class SimS2CamMode(val label: String) {
    DUAL("Dual"),
    FRONT("Front"),
    DOWN("Down")
}

private enum class SimDetectStage(val label: String) {
    STAGE1_NAV("STAGE1_NAV"),
    S2_INBOUND_SCAN("S2_INBOUND_SCAN"),
    DUAL_SCAN("DUAL_SCAN"),
    DOWN_REAPPROACH("DOWN_REAPPROACH"),
    STAGE2_FRONT("STAGE2_FRONT"),
    STAGE2_COAST("STAGE2_COAST"),
    GO_AROUND("GO_AROUND"),
    S2_TIMEOUT_RTL("S2_TIMEOUT_RTL"),
    STALL_CRASH("STALL_CRASH"),
    NET_CAPTURED("NET_CAPTURED")
}

private enum class S2LoiterMode(val label: String) {
    CUSTOM("Custom Pts"),
    AUTO_SNAKE("Auto Snake")
}

private data class CustomLoiterOffset(
    val alongM: Float,  // + forward past S2 WP, - behind S2 WP
    val acrossM: Float, // + right of inbound track, - left
    val altAglM: Float
)

private data class PredictiveTurnGuidance(
    val aimPos: Vec3,
    val shouldAdvance: Boolean,
    val rollFeedForwardRad: Float,
    val leadDistanceM: Float,
    val isPreBanking: Boolean,
    val leadTurnCenter: Vec3?
)

private fun computePredictiveTurnGuidance(
    pos: Vec3,
    prevPt: Vec3,
    curPt: Vec3,
    nextPt: Vec3?,
    airspeedMs: Float,
    maxBankRad: Float,
    minCaptureM: Float,
    isMultirotor: Boolean
): PredictiveTurnGuidance {
    val dxC = curPt.x - pos.x
    val dzC = curPt.z - pos.z
    val distC = hypot(dxC.toDouble(), dzC.toDouble()).toFloat()

    if (isMultirotor || nextPt == null) {
        return PredictiveTurnGuidance(
            aimPos = curPt,
            shouldAdvance = distC < minCaptureM,
            rollFeedForwardRad = 0f,
            leadDistanceM = minCaptureM,
            isPreBanking = false,
            leadTurnCenter = null
        )
    }

    val inDx = curPt.x - prevPt.x
    val inDz = curPt.z - prevPt.z
    val inLen = hypot(inDx.toDouble(), inDz.toDouble()).toFloat().coerceAtLeast(1f)
    val inHdg = atan2(inDx, inDz)

    val outDx = nextPt.x - curPt.x
    val outDz = nextPt.z - curPt.z
    val outHdg = atan2(outDx, outDz)

    // Signed corner turn angle (-PI..+PI)
    val turnAng = wrapPi(outHdg - inHdg)
    val absTurn = abs(turnAng)

    // Real fixed-wing minimum turning radius at current airspeed & 82% of max bank (leaves elevon margin!)
    val v = airspeedMs.coerceIn(10f, 55f)
    val safeBank = (maxBankRad * 0.82f).coerceIn(0.32f, 0.72f)
    val rTurn = ((v * v) / (9.81f * tan(safeBank))).coerceIn(22f, 160f)

    // Geometric tangent lead distance before corner + elevon roll-in lead (0.42s)
    val halfTurn = min(absTurn, Math.toRadians(125.0).toFloat()) * 0.5f
    val rawLead = rTurn * tan(halfTurn) + v * 0.42f
    val leadSwitch = rawLead.coerceIn(minCaptureM, min(inLen * 0.46f, 138f).coerceAtLeast(minCaptureM))
    // Pre-deflection anticipation window: starts deflecting elevons ~1.25s BEFORE the tangent switch point!
    val leadPre = leadSwitch + v * 1.25f

    // Abeam passing check: if plane grazed past the corner perpendicular plane within turn radius, advance cleanly (zero circling!)
    val alongRem = (dxC * inDx + dzC * inDz) / inLen
    val passedAbeam = alongRem <= 4f && distC < max(minCaptureM * 1.5f, rTurn * 1.15f)
    val shouldAdv = distC <= leadSwitch || passedAbeam

    // Smooth S-curve predictive elevon roll feed-forward ahead of the corner
    var rollFf = 0f
    var preBanking = false
    if (!shouldAdv && distC <= leadPre && absTurn > Math.toRadians(14.0).toFloat()) {
        val u = ((leadPre - distC) / (leadPre - leadSwitch).coerceAtLeast(1f)).coerceIn(0f, 1f)
        val smoothU = u * u * (3f - 2f * u)
        val signT = if (turnAng >= 0f) 1f else -1f
        rollFf = signT * min(maxBankRad * 0.88f, absTurn * 0.58f) * smoothU
        preBanking = smoothU > 0.08f
    }

    // L1 Cross-Track Carrot along inbound leg (prevPt -> curPt) so aircraft enters corner aligned on-track!
    val l1Dist = (v * 2.3f).coerceIn(28f, 95f)
    val aimPos = if (distC > l1Dist && inLen > 18f) {
        val ux = inDx / inLen
        val uz = inDz / inLen
        val proj = ((pos.x - prevPt.x) * ux + (pos.z - prevPt.z) * uz).coerceIn(0f, inLen)
        val carrotS = min(inLen, proj + l1Dist)
        val frac = (carrotS / inLen).coerceIn(0f, 1f)
        Vec3(
            prevPt.x + ux * carrotS,
            prevPt.y + (curPt.y - prevPt.y) * frac,
            prevPt.z + uz * carrotS
        )
    } else {
        curPt
    }

    return PredictiveTurnGuidance(
        aimPos = aimPos,
        shouldAdvance = shouldAdv,
        rollFeedForwardRad = rollFf,
        leadDistanceM = leadSwitch,
        isPreBanking = preBanking,
        leadTurnCenter = if (preBanking) curPt else null
    )
}

private data class Vec3(val x: Float, val y: Float, val z: Float) {
    operator fun plus(o: Vec3) = Vec3(x + o.x, y + o.y, z + o.z)
    operator fun minus(o: Vec3) = Vec3(x - o.x, y - o.y, z - o.z)
    operator fun times(s: Float) = Vec3(x * s, y * s, z * s)
    fun length(): Float = sqrt(x * x + y * y + z * z)
    fun normalized(): Vec3 {
        val len = length()
        return if (len > 1e-5f) Vec3(x / len, y / len, z / len) else Vec3(0f, 0f, 1f)
    }
    fun dot(o: Vec3): Float = x * o.x + y * o.y + z * o.z
    fun cross(o: Vec3): Vec3 = Vec3(
        y * o.z - z * o.y,
        z * o.x - x * o.z,
        x * o.y - y * o.x
    )
}

private data class SimWaypoint3D(
    val seq: Int,
    val pos: Vec3,
    val groundY: Float,
    val aglMeters: Int,
    val action: String
)

private data class TerrainGrid(
    val size: Int,
    val minX: Float,
    val maxX: Float,
    val minZ: Float,
    val maxZ: Float,
    val heights: FloatArray,
    val baseElevationM: Float,
    val hasRealDem: Boolean,
    val satZoomUsed: Int = -1,
    val satTilesStitched: Int = 0
)

private data class BuiltScene3D(
    val waypoints: List<SimWaypoint3D>,
    val grid: TerrainGrid,
    val satBitmap: Bitmap?
)

private data class VirtualTargetState(
    val enabled: Boolean = false,
    val pos: Vec3 = Vec3(0f, 0f, 0f),
    val approachHeadingRad: Float = 0f,
    val label: String = "Virtual Target",
    val hideUntilSimTime: Float = 0f
)

private data class SimFlightState(
    val pos: Vec3 = Vec3(0f, 80f, 0f),
    val headingRad: Float = 0f,
    val trackRad: Float = 0f,
    val crabDeg: Float = 0f,
    val airspeedMs: Float = 18f,
    val groundSpeedMs: Float = 18f,
    val crosswindKmh: Float = 0f,
    val headwindKmh: Float = 0f,
    val pitchRad: Float = 0f,
    val rollRad: Float = 0f,
    val rotorSpinRad: Float = 0f,
    val simTimeSec: Float = 0f,
    val targetWpIdx: Int = 1,
    val distToTargetM: Float = 0f,
    val stage2Active: Boolean = false,
    val s2HandoffReached: Boolean = false,
    val distToS2HandoffM: Float = -1f,
    val s2LoiterCenter: Vec3? = null,
    val s2LoiterActive: Boolean = false,
    val s2LoiterElapsedSec: Float = 0f,
    val s2SnakeWaypoints: List<Vec3> = emptyList(),
    val s2SnakeWpIdx: Int = 0,
    val s2ApproachHdgRad: Float = 0f,
    val isPreBankingTurn: Boolean = false,
    val preBankSign: Int = 0,
    val activeLeadDistM: Float = 0f,
    val predictiveCarrotPos: Vec3? = null,
    val detectStage: SimDetectStage = SimDetectStage.STAGE1_NAV,
    val downS2Paused: Boolean = true,
    val frontSeesTarget: Boolean = false,
    val downSeesTarget: Boolean = false,
    val frontConsecHits: Int = 0,
    val downConsecHits: Int = 0,
    val lastFrontHitSimT: Float = -10f,
    val reapproachBasePos: Vec3? = null,
    val reapproachOutboundPos: Vec3? = null,
    val reapproachPhase: String = "IDLE", // "BASE", "OUTBOUND", "INBOUND", "IDLE"
    val distToVirtualTargetM: Float = 0f,
    val detectSteerBearingErrDeg: Float = 0f,
    val motorCutActive: Boolean = false,
    val captureAglM: Float = 0f,
    val orbitAngleRad: Float = 0f,
    val liveLoadG: Float = 1.0f,
    val peakLoadG: Float = 1.0f,
    val liveStructuralSf: Float = 9.9f,
    val livePowerW: Float = 0f,
    val liveThrottlePct: Int = 50,
    val isUnderpowered: Boolean = false,
    val isStallWarning: Boolean = false,
    val isOverGWarning: Boolean = false,
    val stallActive: Boolean = false,
    val stallDurationSec: Float = 0f,
    val stallWingDropSign: Float = 1f,
    val hadStallOnFinal: Boolean = false,
    val flightTestFailed: Boolean = false,
    val flightTestFailureReason: String = "",
    val netImpactVerdict: String = "",
    val ch2Pwm: Int = 1500,
    val ch3Pwm: Int = 1500,
    val ch4Pwm: Int = 1500,
    val ch5Pwm: Int = 1500,
    val trail: List<Vec3> = emptyList()
)

private fun buildS2SnakeSearchPath(
    center: Vec3,
    approachHdgRad: Float,
    handoffAltM: Float,
    searchRadiusM: Float,
    cruiseSpeedMs: Float,
    isMultirotor: Boolean
): List<Vec3> {
    val fwdX = sin(approachHdgRad)
    val fwdZ = cos(approachHdgRad)
    val rightX = cos(approachHdgRad)
    val rightZ = -sin(approachHdgRad)

    // Real downward OV9281 camera swath width at handoffAltM (37.5 deg half-angle) -> 28% lane overlap!
    val swathW = 2f * handoffAltM.coerceAtLeast(15f) * tan(Math.toRadians(37.5)).toFloat()
    val laneSpacing = if (isMultirotor) {
        min(swathW * 0.72f, searchRadiusM * 0.75f).coerceIn(16f, 45f)
    } else {
        min(swathW * 0.72f, searchRadiusM * 0.65f).coerceIn(24f, 60f)
    }
    val halfLen = if (isMultirotor) max(32f, searchRadiusM * 1.1f) else max(75f, searchRadiusM * 1.25f)
    val turnRad = ((cruiseSpeedMs * cruiseSpeedMs) / (9.81f * tan(Math.toRadians(38.0)).toFloat())).coerceIn(28f, 80f)
    val runOut = if (isMultirotor) 12f else (turnRad * 1.45f).coerceIn(45f, 115f)

    fun pt(along: Float, across: Float): Vec3 = Vec3(
        center.x + fwdX * along + rightX * across,
        center.y,
        center.z + fwdZ * along + rightZ * across
    )

    // Interleaved Center-Out Fixed-Wing Snake (Boustrophedon) with outside-box bow-tie turns:
    // Continues straight past the S2 WP on Lane 0 (no snap-turn blind spot), then sweeps +1, -1, +2, -2, 0!
    val laneOrder = listOf(
        Pair(0f, 1),
        Pair(1f, -1),
        Pair(-1f, 1),
        Pair(2f, -1),
        Pair(-2f, 1),
        Pair(0f, -1)
    )

    val out = ArrayList<Vec3>(20)
    // Finish center lane straight past S2 WP
    out.add(pt(halfLen, 0f))
    var prevDir = 1
    var prevAcross = 0f

    for (k in 1 until laneOrder.size) {
        val (laneIdx, direction) = laneOrder[k]
        val across = laneIdx * laneSpacing
        val endAlong = if (prevDir > 0) halfLen else -halfLen
        val leadSign = if (prevDir > 0) 1f else -1f

        val latDiff = abs(across - prevAcross)
        val midAcross = (prevAcross + across) * 0.5f
        val apexAcross = if (!isMultirotor && latDiff < turnRad * 1.6f) {
            val kickDir = if (across >= prevAcross) 1f else -1f
            prevAcross + kickDir * max(turnRad * 1.25f, latDiff)
        } else {
            midAcross
        }
        // 1. Outside-box turn apex so 180 deg turn completes outside the search box
        out.add(pt(endAlong + leadSign * runOut, apexAcross))
        // 2. Straight-in wings-level alignment gate before entering next scan lane
        val entryAlong = if (direction < 0) halfLen else -halfLen
        val exitAlong = if (direction < 0) -halfLen else halfLen
        out.add(pt(entryAlong + leadSign * (runOut * 0.45f), across))
        // 3. Full wings-level scan leg across the box
        out.add(pt(exitAlong, across))

        prevDir = direction
        prevAcross = across
    }

    // Close snake loop cleanly back into Lane 0 forward
    out.add(pt(-halfLen - runOut, if (isMultirotor) -laneSpacing else -turnRad * 1.25f))
    out.add(pt(-halfLen - runOut * 0.45f, 0f))
    return out
}

private fun resolveCustomLoiterWorldPoints(
    wps: List<SimWaypoint3D>,
    s2Wp: SimWaypoint3D?,
    approachHdgRad: Float,
    customOffsets: List<CustomLoiterOffset>,
    handoffAltM: Float,
    grid: TerrainGrid?
): List<Vec3> {
    // 1. Prefer user-edited 3D Sim custom points if present; otherwise use Map-placed S2_LOITER waypoints!
    if (customOffsets.isNotEmpty() && s2Wp != null) {
        val fwdX = sin(approachHdgRad)
        val fwdZ = cos(approachHdgRad)
        val rightX = cos(approachHdgRad)
        val rightZ = -sin(approachHdgRad)
        return customOffsets.map { off ->
            val wx = s2Wp.pos.x + fwdX * off.alongM + rightX * off.acrossM
            val wz = s2Wp.pos.z + fwdZ * off.alongM + rightZ * off.acrossM
            val gnd = grid?.let { sampleGridHeight(it, wx, wz) } ?: s2Wp.groundY
            Vec3(wx, gnd + off.altAglM.coerceIn(15f, 150f), wz)
        }
    }
    val mapLoiters = wps.filter { it.action == "S2_LOITER" }
    if (mapLoiters.isNotEmpty()) {
        return mapLoiters.map { wp ->
            Vec3(wp.pos.x, wp.groundY + (wp.aglMeters.takeIf { it >= 10 }?.toFloat() ?: handoffAltM), wp.pos.z)
        }
    }
    return emptyList()
}

private data class ProjectedPoint(val x: Float, val y: Float, val depth: Float)

private data class SimCadTri(
    val p0: Offset,
    val p1: Offset,
    val p2: Offset,
    val depth: Float,
    val fill: Color
)

private data class SortedQuad(
    val ix: Int,
    val iz: Int,
    val depth: Float,
    val p00: ProjectedPoint,
    val p10: ProjectedPoint,
    val p11: ProjectedPoint,
    val p01: ProjectedPoint,
    val avgHeight: Float
)

@Composable
internal fun Sim3DTab(
    apiClient: ComputerApiClient,
    mainHandler: Handler,
    telemetry: TelemetryPacket,
    frameType: FrameType,
    aircraftName: String,
    waypoints: List<Waypoint>,
    offlineMapFile: File?,
    offlineDemFile: File?,
    mapRevision: Int,
    weather: FlightWeather,
    weatherAdjustments: WeatherAdjustmentPayload,
    weatherAutoAdjust: Boolean,
    onWeatherAutoAdjustChange: (Boolean) -> Unit,
    skyThemeEnabled: Boolean,
    onRefreshWeather: () -> Unit,
    onOpenWeatherOverride: () -> Unit,
    onPushWeatherToComputer: () -> Unit,
    approachConfig: ApproachConfig,
    onApproachConfigChange: (ApproachConfig) -> Unit,
    batteryProfile: BatteryProfile,
    preflightEndurance: PreflightEndurance,
    onOpenBatteryConfig: () -> Unit,
    testedAirframe: TestedAirframeProfile?,
    onUpdateMotorThrust: (Int) -> Unit,
    onClearTestedAirframe: () -> Unit,
    onLoadDemoWaypoints: () -> Unit,
    onStatus: (String) -> Unit
) {
    var camMode by remember { mutableStateOf(SimCamMode.CHASE) }
    var isPlaying by remember { mutableStateOf(false) }
    var loopRoute by remember { mutableStateOf(true) }
    var airspeedMs by remember(frameType, testedAirframe?.sourceLabel) {
        mutableFloatStateOf(
            testedAirframe?.recommendedCruiseMs?.toFloat()?.coerceIn(10f, 58f)
                ?: frameType.baseCruiseMs.toFloat()
        )
    }
    var useTestedCadModel by remember(testedAirframe != null) { mutableStateOf(testedAirframe != null) }
    var showTailXRay by remember(testedAirframe?.tailMechanismRig != null) { mutableStateOf(testedAirframe?.tailMechanismRig != null) }
    var simSpeed by remember { mutableFloatStateOf(1f) }
    var invertPitch by remember { mutableStateOf(false) }
    var invertRoll by remember { mutableStateOf(false) }
    var turnAnticipationEnabled by remember { mutableStateOf(true) }
    var rightPanelTab by remember { mutableIntStateOf(1) } // 0 = Weather, 1 = Detect, 2 = Servos

    // Virtual Detection & Dual-Camera S2 Simulation Controls
    var simS2CamMode by remember { mutableStateOf(SimS2CamMode.DUAL) }
    var reapproachOffsetM by remember { mutableFloatStateOf(130f) }
    var showCameraFov by remember { mutableStateOf(true) }
    var virtualTarget by remember { mutableStateOf(VirtualTargetState()) }
    var s2LoiterMode by remember { mutableStateOf(S2LoiterMode.CUSTOM) }
    var customLoiterOffsets by remember {
        mutableStateOf(
            listOf(
                CustomLoiterOffset(alongM = 85f, acrossM = 0f, altAglM = 35f),
                CustomLoiterOffset(alongM = 85f, acrossM = 75f, altAglM = 35f),
                CustomLoiterOffset(alongM = -85f, acrossM = 75f, altAglM = 35f),
                CustomLoiterOffset(alongM = -85f, acrossM = -75f, altAglM = 35f),
                CustomLoiterOffset(alongM = 85f, acrossM = -75f, altAglM = 35f)
            )
        )
    }
    var selectedLoiterPtIdx by remember { mutableIntStateOf(0) }

    // Optional Wing Flaps (auto-enabled when deployed tested airframe includes added wing flaps!)
    var wingFlapsEnabled by remember(testedAirframe?.sourceLabel) {
        mutableStateOf((testedAirframe?.flapClBoostMax ?: 0.0) > 0.0)
    }
    var flapDeployPct by remember { mutableFloatStateOf(0f) }
    var liveAutoFlapPct by remember { mutableFloatStateOf(0f) }

    // 3D Terrain & Weather Overlay toggles
    var showSatTexture by remember { mutableStateOf(true) }
    var showDemGrid by remember { mutableStateOf(true) }
    var showWindVectors by remember { mutableStateOf(true) }
    var demReliefScale by remember { mutableFloatStateOf(1.5f) }

    // Live hardware bench servo mirroring
    var propRemovedConfirmed by remember { mutableStateOf(false) }
    var liveServoEnabled by remember { mutableStateOf(false) }
    var servoTxCount by remember { mutableIntStateOf(0) }
    var lastServoTxStatus by remember { mutableStateOf("Standby (${frameType.shortLabel})") }

    // Orbit camera controls
    var orbitYawDeg by remember { mutableFloatStateOf(35f) }
    var orbitPitchDeg by remember { mutableFloatStateOf(28f) }
    var orbitDistScale by remember { mutableFloatStateOf(1f) }

    // Scene geometry + stitched offline satellite texture
    var simWaypoints by remember { mutableStateOf<List<SimWaypoint3D>>(emptyList()) }
    var terrainGrid by remember { mutableStateOf<TerrainGrid?>(null) }
    var satTextureBitmap by remember { mutableStateOf<Bitmap?>(null) }
    var flight by remember { mutableStateOf(SimFlightState()) }

    // v6.1 3D Sim Battery Flight-Time & Autonomous FC Copilot Engine (RC-less / Pitot-less)
    val simBatteryEstimator = remember { FlightTimeEstimator(batteryProfile) }
    val simCopilotController = remember { CopilotFcController(PitotlessEnvelope()) }
    var simBatteryState by remember { mutableStateOf(simBatteryEstimator.currentSimState()) }
    var copilotState by remember { mutableStateOf(simCopilotController.state) }
    var simUnifiedItems by remember { mutableStateOf<List<CopilotMissionItem>>(emptyList()) }
    var faultPiAlive by remember { mutableStateOf(true) }
    var faultGpsSpoofed by remember { mutableStateOf(false) }
    var faultVisionValid by remember { mutableStateOf(true) }

    LaunchedEffect(batteryProfile) {
        simBatteryEstimator.profile = batteryProfile
        if (!isPlaying) {
            simBatteryState = simBatteryEstimator.resetSim(1.0)
        }
    }

    LaunchedEffect(waypoints, approachConfig) {
        val s1Pts = waypoints.filter { it.action == "NAV" }.map { MissionPoint(it.lat, it.lon, it.alt_m.toDouble()) }
        val s2Pt = waypoints.firstOrNull { it.action == "STAGE2_HANDOFF" }?.let { MissionPoint(it.lat, it.lon, it.alt_m.toDouble()) }
        val loPts = waypoints.filter { it.action == "S2_LOITER" }.map { MissionPoint(it.lat, it.lon, it.alt_m.toDouble()) }
        val (uItems, uMap) = CopilotMissionBuilder.buildUnifiedMission(
            stage1Wps = s1Pts,
            s2Wp = s2Pt,
            loiterPts = loPts,
            handoffAltM = approachConfig.handoffAltM.toDouble(),
            captureAltM = approachConfig.captureAltM,
            loiterJumpRepeats = 3,
            fallbackRtl = false,
            includeAutoTakeoff = true
        )
        simUnifiedItems = uItems
        copilotState = simCopilotController.loadMission(uItems, uMap, loiterRepeats = 3)
    }

    val satPaint = remember(satTextureBitmap) {
        val bmp = satTextureBitmap ?: return@remember null
        AndroidPaint(AndroidPaint.ANTI_ALIAS_FLAG or AndroidPaint.FILTER_BITMAP_FLAG).apply {
            shader = BitmapShader(bmp, Shader.TileMode.CLAMP, Shader.TileMode.CLAMP)
        }
    }

    LaunchedEffect(telemetry.fc.armed) {
        if (telemetry.fc.armed && liveServoEnabled) {
            liveServoEnabled = false
            lastServoTxStatus = "Locked (ARMED)"
        }
    }

    fun resetFlightToStart(wps: List<SimWaypoint3D>) {
        val navWps = wps.filter { it.action != "S2_LOITER" }.ifEmpty { wps }
        if (navWps.isEmpty()) {
            flight = SimFlightState()
            return
        }
        val start = navWps.first()
        val next = navWps.getOrNull(1) ?: start
        val nextOrigIdx = wps.indexOf(next).coerceAtLeast(0)
        val initTrack = atan2(next.pos.x - start.pos.x, next.pos.z - start.pos.z)
        val dist = hypot((next.pos.x - start.pos.x).toDouble(), (next.pos.z - start.pos.z).toDouble()).toFloat()
        val rawInitAirspeed = if (weatherAutoAdjust) {
            (airspeedMs + weatherAdjustments.gust_margin_ms.toFloat()).coerceIn(10f, 60f)
        } else {
            airspeedMs.coerceIn(6f, 60f)
        }
        val initAirspeed = testedAirframe?.let { af ->
            val maxLaunchSpd = af.topThrustLimitedSpeedMs.toFloat().coerceAtLeast(10f)
            min(rawInitAirspeed, maxLaunchSpd)
        } ?: rawInitAirspeed
        val initLeg = computeLegWindComponents(
            trackHeadingDeg = ((Math.toDegrees(initTrack.toDouble()) + 360.0) % 360.0),
            weather = weather,
            airspeedMs = initAirspeed.toDouble()
        )
        val initCrabRad = if (weatherAutoAdjust) Math.toRadians(initLeg.crabAngleDeg).toFloat() else 0f
        flight = SimFlightState(
            pos = start.pos,
            headingRad = wrapPi(initTrack + initCrabRad),
            trackRad = initTrack,
            crabDeg = if (weatherAutoAdjust) initLeg.crabAngleDeg.toFloat() else 0f,
            airspeedMs = initAirspeed,
            groundSpeedMs = (initAirspeed - (initLeg.headwindKmh / 3.6).toFloat()).coerceAtLeast(3f),
            crosswindKmh = initLeg.crosswindKmh.toFloat(),
            headwindKmh = initLeg.headwindKmh.toFloat(),
            pitchRad = 0f,
            rollRad = 0f,
            rotorSpinRad = 0f,
            simTimeSec = 0f,
            targetWpIdx = nextOrigIdx,
            distToTargetM = dist,
            stage2Active = (next.action == "STAGE2_HANDOFF"),
            s2HandoffReached = (next.action == "STAGE2_HANDOFF"),
            distToS2HandoffM = wps.firstOrNull { it.action == "STAGE2_HANDOFF" }?.let { s2 ->
                hypot((s2.pos.x - start.pos.x).toDouble(), (s2.pos.z - start.pos.z).toDouble()).toFloat()
            } ?: -1f,
            s2SnakeWaypoints = emptyList(),
            s2SnakeWpIdx = 0,
            s2ApproachHdgRad = initTrack,
            detectStage = if (next.action == "STAGE2_HANDOFF") SimDetectStage.S2_INBOUND_SCAN else SimDetectStage.STAGE1_NAV,
            downS2Paused = if (next.action == "STAGE2_HANDOFF") (simS2CamMode == SimS2CamMode.FRONT) else true,
            ch2Pwm = 1500,
            ch3Pwm = 1500,
            ch4Pwm = 1500,
            ch5Pwm = 1500,
            trail = listOf(start.pos)
        )
        simBatteryEstimator.profile = batteryProfile
        simBatteryState = simBatteryEstimator.resetSim(1.0)
        faultPiAlive = true
        faultGpsSpoofed = false
        faultVisionValid = true
    }

    fun spawnVirtualTargetRelative(aheadM: Float, rightM: Float, presetLabel: String) {
        val g = terrainGrid
        val f = flight
        val hdg = f.headingRad
        val fwdX = sin(hdg)
        val fwdZ = cos(hdg)
        val rightX = cos(hdg)
        val rightZ = -sin(hdg)
        val tx = f.pos.x + fwdX * aheadM + rightX * rightM
        val tz = f.pos.z + fwdZ * aheadM + rightZ * rightM
        val ty = g?.let { sampleGridHeight(it, tx, tz) } ?: 0f
        virtualTarget = VirtualTargetState(
            enabled = true,
            pos = Vec3(tx, ty, tz),
            approachHeadingRad = hdg,
            label = presetLabel,
            hideUntilSimTime = 0f
        )
        val s2Ready = f.s2HandoffReached
        flight = flight.copy(
            detectStage = if (s2Ready) SimDetectStage.DUAL_SCAN else SimDetectStage.STAGE1_NAV,
            downS2Paused = if (s2Ready) (simS2CamMode == SimS2CamMode.FRONT) else true,
            frontConsecHits = 0,
            downConsecHits = 0,
            reapproachBasePos = null,
            reapproachOutboundPos = null,
            reapproachPhase = "IDLE",
            motorCutActive = false,
            captureAglM = 0f,
            stallActive = false,
            stallDurationSec = 0f,
            hadStallOnFinal = false,
            flightTestFailed = false,
            flightTestFailureReason = "",
            netImpactVerdict = ""
        )
        if (!isPlaying && simWaypoints.size >= 2) {
            isPlaying = true
        }
        onStatus(
            if (s2Ready) "Spawned target ($presetLabel) — dual-cam S2 active"
            else "Spawned target ($presetLabel) — S2 scan stays OFF until after S2 Handoff"
        )
    }

    fun jumpToS2Handoff() {
        val wps = simWaypoints
        if (wps.size < 2) return
        val s2Idx = wps.indexOfFirst { it.action == "STAGE2_HANDOFF" }.takeIf { it >= 0 } ?: (wps.lastIndex - 1).coerceAtLeast(0)
        val s2Wp = wps[s2Idx]
        val prevIdx = if (s2Idx > 0) s2Idx - 1 else wps.lastIndex
        val prevWp = wps[prevIdx]
        val inTrack = atan2(s2Wp.pos.x - prevWp.pos.x, s2Wp.pos.z - prevWp.pos.z)
        val loiterAlt = approachConfig.handoffAltM.toFloat()
        // Spawn 165m BEFORE first S2 WP on the inbound leg (just after last NAV WP) so inbound scan runs straight-in!
        val spawnBackM = 165f
        val spX = s2Wp.pos.x - sin(inTrack) * spawnBackM
        val spZ = s2Wp.pos.z - cos(inTrack) * spawnBackM
        val spGnd = terrainGrid?.let { sampleGridHeight(it, spX, spZ) } ?: s2Wp.groundY
        val spawnPos = Vec3(spX, spGnd + loiterAlt + 8f, spZ)
        val loiterCenter = Vec3(s2Wp.pos.x, s2Wp.groundY + loiterAlt, s2Wp.pos.z)
        flight = flight.copy(
            pos = spawnPos,
            headingRad = inTrack,
            trackRad = inTrack,
            pitchRad = 0f,
            rollRad = 0f,
            targetWpIdx = s2Idx,
            distToTargetM = spawnBackM,
            stage2Active = true,
            s2HandoffReached = true,
            distToS2HandoffM = spawnBackM,
            s2LoiterCenter = loiterCenter,
            s2LoiterActive = false,
            s2LoiterElapsedSec = 0f,
            s2SnakeWaypoints = emptyList(),
            s2SnakeWpIdx = 0,
            s2ApproachHdgRad = inTrack,
            detectStage = SimDetectStage.S2_INBOUND_SCAN,
            downS2Paused = (simS2CamMode == SimS2CamMode.FRONT),
            frontConsecHits = 0,
            downConsecHits = 0,
            reapproachBasePos = null,
            reapproachOutboundPos = null,
            reapproachPhase = "IDLE",
            motorCutActive = false,
            captureAglM = 0f,
            stallActive = false,
            stallDurationSec = 0f,
            hadStallOnFinal = false,
            flightTestFailed = false,
            flightTestFailureReason = "",
            netImpactVerdict = "",
            trail = listOf(spawnPos)
        )
        if (!isPlaying) isPlaying = true
        onStatus("Jumped to post-NAV S2 Inbound leg (165m before WP${s2Wp.seq}) — Scanning straight into WP${s2Wp.seq}!")
    }

    fun spawnNetAtS2Wp(lateralOffsetM: Float = 0f, alongOffsetM: Float = 0f, labelPrefix: String = "Net @ S2 WP") {
        val wps = simWaypoints
        if (wps.size < 2) return
        val s2Idx = wps.indexOfFirst { it.action == "STAGE2_HANDOFF" }.takeIf { it >= 0 } ?: (wps.lastIndex - 1).coerceAtLeast(0)
        val s2Wp = wps[s2Idx]
        val prevIdx = if (s2Idx > 0) s2Idx - 1 else wps.lastIndex
        val prevWp = wps[prevIdx]
        val inHdg = atan2(s2Wp.pos.x - prevWp.pos.x, s2Wp.pos.z - prevWp.pos.z)
        val rightX = cos(inHdg)
        val rightZ = -sin(inHdg)
        val tx = s2Wp.pos.x + sin(inHdg) * alongOffsetM + rightX * lateralOffsetM
        val tz = s2Wp.pos.z + cos(inHdg) * alongOffsetM + rightZ * lateralOffsetM
        val ty = terrainGrid?.let { sampleGridHeight(it, tx, tz) } ?: s2Wp.groundY
        virtualTarget = VirtualTargetState(
            enabled = true,
            pos = Vec3(tx, ty, tz),
            approachHeadingRad = inHdg,
            label = "$labelPrefix${s2Wp.seq}",
            hideUntilSimTime = 0f
        )
        if (!isPlaying) isPlaying = true
        val msg = if (abs(lateralOffsetM) < 1f) {
            "Net placed directly at S2 WP${s2Wp.seq} — Inbound scan arms after last NAV WP for straight-in catch!"
        } else {
            "Net offset ${lateralOffsetM.roundToInt()}m from S2 WP${s2Wp.seq} — Inbound pass misses & triggers Snake Search!"
        }
        onStatus(msg)
    }

    LaunchedEffect(waypoints, offlineMapFile, offlineDemFile, mapRevision) {
        if (waypoints.isEmpty()) {
            simWaypoints = emptyList()
            terrainGrid = null
            satTextureBitmap?.recycle()
            satTextureBitmap = null
            virtualTarget = VirtualTargetState()
            isPlaying = false
            resetFlightToStart(emptyList())
            return@LaunchedEffect
        }

        val snapshotWps = waypoints.toList()
        val mapRef = offlineMapFile
        val demRef = offlineDemFile
        Thread {
            val built = buildSceneFromWaypoints(snapshotWps, mapRef, demRef)
            mainHandler.post {
                val oldBmp = satTextureBitmap
                simWaypoints = built.waypoints
                terrainGrid = built.grid
                satTextureBitmap = built.satBitmap
                if (oldBmp != null && oldBmp !== built.satBitmap) {
                    oldBmp.recycle()
                }
                resetFlightToStart(built.waypoints)
            }
        }.start()
    }

    val latestFrame by rememberUpdatedState(frameType)
    val latestWaypoints3D by rememberUpdatedState(simWaypoints)
    val latestGrid by rememberUpdatedState(terrainGrid)
    val latestLoop by rememberUpdatedState(loopRoute)
    val latestAirspeed by rememberUpdatedState(airspeedMs)
    val latestSimSpeed by rememberUpdatedState(simSpeed)
    val latestInvertPitch by rememberUpdatedState(invertPitch)
    val latestInvertRoll by rememberUpdatedState(invertRoll)
    val latestTurnAnticipation by rememberUpdatedState(turnAnticipationEnabled)
    val latestFlapsEnabled by rememberUpdatedState(wingFlapsEnabled)
    val latestFlapPct by rememberUpdatedState(flapDeployPct)
    val latestWeather by rememberUpdatedState(weather)
    val latestWeatherAdj by rememberUpdatedState(weatherAdjustments)
    val latestAutoAdjust by rememberUpdatedState(weatherAutoAdjust)
    val latestS2Mode by rememberUpdatedState(simS2CamMode)
    val latestReappOffset by rememberUpdatedState(reapproachOffsetM)
    val latestLoiterMode by rememberUpdatedState(s2LoiterMode)
    val latestCustomLoiters by rememberUpdatedState(customLoiterOffsets)
    val latestVirtualTarget by rememberUpdatedState(virtualTarget)
    val latestApproach by rememberUpdatedState(approachConfig)
    val latestTested by rememberUpdatedState(testedAirframe)
    val latestLiveServo by rememberUpdatedState(liveServoEnabled && propRemovedConfirmed && !telemetry.fc.armed)
    val latestFaultPiAlive by rememberUpdatedState(faultPiAlive)
    val latestFaultGpsSpoof by rememberUpdatedState(faultGpsSpoofed)
    val latestFaultVisionValid by rememberUpdatedState(faultVisionValid)

    LaunchedEffect(isPlaying) {
        if (!isPlaying) return@LaunchedEffect
        var lastSendMs = 0L
        var lastSentMap = emptyMap<Int, Int>()
        var frameCounter = 0

        while (isPlaying) {
            val wps = latestWaypoints3D
            if (wps.size < 2) {
                isPlaying = false
                break
            }

            val dt = 0.033f * latestSimSpeed
            val cur = flight
            val simT = cur.simTimeSec + dt
            val targetIdx = cur.targetWpIdx.coerceIn(0, wps.lastIndex)
            val wpTarget = wps[targetIdx]

            // ---------- 1. Evaluate Dual-Camera Virtual Target Sighting ----------
            val vTgt = latestVirtualTarget
            val vTgtVisible = vTgt.enabled && simT >= vTgt.hideUntilSimTime
            val planeGroundY = latestGrid?.let { sampleGridHeight(it, cur.pos.x, cur.pos.z) } ?: 0f
            val aglM = (cur.pos.y - planeGroundY).coerceAtLeast(0f)
            val appCfg = latestApproach
            val handoffAltF = appCfg.handoffAltM.toFloat()
            val captureAltF = appCfg.captureAltM.toFloat()
            val netTiltRad = Math.toRadians(appCfg.netAngleDeg.toDouble()).toFloat()
            val glideSlopeRad = Math.toRadians(appCfg.glideSlopeDeg).toFloat()
            val cutDistF = appCfg.motorCutDistM.toFloat()
            val netTopM = max(3.5f, captureAltF + 2.2f)
            val netHalfW = 7.0f
            val glideSlopeLenM = ((handoffAltF - captureAltF).coerceAtLeast(10f) / tan(glideSlopeRad).coerceAtLeast(0.08f))
            val frontRangeMax = max(260f, glideSlopeLenM + 85f)

            val appFwdX = sin(vTgt.approachHeadingRad)
            val appFwdZ = cos(vTgt.approachHeadingRad)
            val appRightX = cos(vTgt.approachHeadingRad)
            val appRightZ = -sin(vTgt.approachHeadingRad)

            fun netSignedDist(p: Vec3): Float {
                val uFwd = (p.x - vTgt.pos.x) * appFwdX + (p.z - vTgt.pos.z) * appFwdZ
                val uUp = p.y - (vTgt.pos.y + captureAltF)
                return uFwd * sin(netTiltRad) - uUp * cos(netTiltRad)
            }

            // Stage 2 Arming: arms IMMEDIATELY after passing the last NAV WP (when active leg targets first STAGE2_HANDOFF WP!)
            val firstS2Idx = wps.indexOfFirst { it.action == "STAGE2_HANDOFF" }
            val firstS2Wp = if (firstS2Idx >= 0) wps[firstS2Idx] else null
            val distToS2Handoff = firstS2Wp?.let { s2 ->
                hypot((s2.pos.x - cur.pos.x).toDouble(), (s2.pos.z - cur.pos.z).toDouble()).toFloat()
            } ?: -1f
            val handoffCaptureM = if (latestFrame.isMultirotor) 18f else 30f
            var nextS2HandoffReached = cur.s2HandoffReached
            var nextLoiterCenter = cur.s2LoiterCenter
            var nextLoiterActive = cur.s2LoiterActive
            var nextLoiterElapsed = cur.s2LoiterElapsedSec
            var nextSnakeWps = cur.s2SnakeWaypoints
            var nextSnakeIdx = cur.s2SnakeWpIdx
            var nextApproachHdg = cur.s2ApproachHdgRad

            // Arm S2 Inbound Scan right after last NAV waypoint (active target == first STAGE2_HANDOFF WP)
            val onInboundLegToS2 = firstS2Wp != null && targetIdx == firstS2Idx
            if (!nextS2HandoffReached && onInboundLegToS2) {
                nextS2HandoffReached = true
                nextLoiterCenter = Vec3(firstS2Wp.pos.x, firstS2Wp.groundY + handoffAltF, firstS2Wp.pos.z)
                nextLoiterActive = false
                nextLoiterElapsed = 0f
                nextApproachHdg = atan2(firstS2Wp.pos.x - cur.pos.x, firstS2Wp.pos.z - cur.pos.z)
                onStatus("Last NAV WP cleared — S2 Scan ARMED inbound to probable net at WP${firstS2Wp.seq}!")
            }
            if (nextS2HandoffReached && nextLoiterCenter == null) {
                val fallbackWp = firstS2Wp ?: wps.last()
                nextLoiterCenter = Vec3(fallbackWp.pos.x, fallbackWp.groundY + handoffAltF, fallbackWp.pos.z)
            }

            fun startSnakeSearchAroundS2(approachHdg: Float) {
                val center = nextLoiterCenter ?: firstS2Wp?.let { Vec3(it.pos.x, it.groundY + handoffAltF, it.pos.z) } ?: return
                nextApproachHdg = approachHdg
                val customPts = if (latestLoiterMode == S2LoiterMode.CUSTOM) {
                    resolveCustomLoiterWorldPoints(
                        wps = wps,
                        s2Wp = firstS2Wp,
                        approachHdgRad = approachHdg,
                        customOffsets = latestCustomLoiters,
                        handoffAltM = handoffAltF,
                        grid = terrainGrid
                    )
                } else {
                    emptyList()
                }
                nextSnakeWps = if (customPts.isNotEmpty()) {
                    customPts
                } else {
                    buildS2SnakeSearchPath(
                        center = center,
                        approachHdgRad = approachHdg,
                        handoffAltM = handoffAltF,
                        searchRadiusM = appCfg.loiterRadiusM.toFloat().coerceIn(35f, 150f),
                        cruiseSpeedMs = cur.airspeedMs.coerceIn(10f, 38f),
                        isMultirotor = latestFrame.isMultirotor
                    )
                }
                nextSnakeIdx = 0
                nextLoiterActive = true
                nextLoiterElapsed = 0f
            }

            var frontSees = false
            var downSees = false
            var distToVTgt = 0f
            var prevRightToTgt = 0f
            var onOpenNetSide = true
            var hdgAlignedWithNet = true

            if (vTgtVisible) {
                val tx = vTgt.pos.x - cur.pos.x
                val tz = vTgt.pos.z - cur.pos.z
                distToVTgt = hypot(tx.toDouble(), tz.toDouble()).toFloat()

                val sinH = sin(cur.headingRad)
                val cosH = cos(cur.headingRad)
                val fwdComp = tx * sinH + tz * cosH
                val rightComp = tx * cosH - tz * sinH
                prevRightToTgt = rightComp

                onOpenNetSide = (tx * appFwdX + tz * appFwdZ) > 0f
                hdgAlignedWithNet = (sinH * appFwdX + cosH * appFwdZ) > 0.45f

                // BOTH cameras stay strictly OFF Stage 2 detection until AFTER S2 handoff is reached!
                if (nextS2HandoffReached) {
                    val frontRangeMin = (aglM * 0.45f).coerceIn(1.0f, 35f)
                    val bearingRad = atan2(rightComp, fwdComp)
                    if (latestS2Mode != SimS2CamMode.DOWN &&
                        fwdComp > frontRangeMin &&
                        distToVTgt <= frontRangeMax &&
                        abs(bearingRad) <= Math.toRadians(32.0).toFloat()
                    ) {
                        frontSees = true
                    }

                    val downAgl = aglM.coerceAtLeast(12f)
                    val downHalfW = downAgl * tan(Math.toRadians(37.5)).toFloat()
                    val downHalfL = downAgl * tan(Math.toRadians(29.0)).toFloat()
                    val downActive = !cur.downS2Paused && latestS2Mode != SimS2CamMode.FRONT
                    if (downActive && abs(rightComp) <= downHalfW && abs(fwdComp) <= downHalfL) {
                        downSees = true
                    }
                }
            }

            // ---------- 2. Execute Dual-Camera Handoff + Net-Capture Approach State Machine ----------
            var nextStage = cur.detectStage
            var nextDownPaused = cur.downS2Paused
            var nextFrontHits = cur.frontConsecHits
            var nextDownHits = cur.downConsecHits
            var nextLastFrontHit = cur.lastFrontHitSimT
            var nextReappBase = cur.reapproachBasePos
            var nextReappOut = cur.reapproachOutboundPos
            var nextReappPhase = cur.reapproachPhase
            var nextMotorCut = cur.motorCutActive
            var nextCaptureAgl = cur.captureAglM
            var nextOrbitAngle = cur.orbitAngleRad

            fun buildAlignedReapproach(): Pair<Vec3, Vec3> {
                val outDist = if (appCfg.approachMode == ApproachMode.NET_CAPTURE) {
                    max(latestReappOffset, glideSlopeLenM + 55f)
                } else {
                    latestReappOffset
                }
                val sideSign = if ((cur.pos.x - vTgt.pos.x) * appRightX + (cur.pos.z - vTgt.pos.z) * appRightZ >= 0f) 1f else -1f
                // Base turn point off to the side, then IAF straight out in front of the open net face
                val baseX = vTgt.pos.x - appFwdX * (outDist * 0.55f) + appRightX * (95f * sideSign)
                val baseZ = vTgt.pos.z - appFwdZ * (outDist * 0.55f) + appRightZ * (95f * sideSign)
                val iafX = vTgt.pos.x - appFwdX * outDist
                val iafZ = vTgt.pos.z - appFwdZ * outDist
                return Pair(
                    Vec3(baseX, vTgt.pos.y + handoffAltF, baseZ),
                    Vec3(iafX, vTgt.pos.y + handoffAltF, iafZ)
                )
            }

            if (cur.detectStage == SimDetectStage.NET_CAPTURED || cur.detectStage == SimDetectStage.STALL_CRASH) {
                isPlaying = false
                break
            }
            if (cur.detectStage == SimDetectStage.S2_TIMEOUT_RTL) {
                // Returning home to WP0 after S2 search timeout
                nextStage = SimDetectStage.S2_TIMEOUT_RTL
                nextLoiterActive = false
                nextDownPaused = true
            }

            val allowFrontLockNow = frontSees && (
                appCfg.approachMode != ApproachMode.NET_CAPTURE ||
                    cur.detectStage == SimDetectStage.STAGE2_FRONT ||
                    (onOpenNetSide && hdgAlignedWithNet)
                )

            if (cur.detectStage == SimDetectStage.S2_TIMEOUT_RTL) {
                nextStage = SimDetectStage.S2_TIMEOUT_RTL
                nextLoiterActive = false
                nextDownPaused = true
            } else if (!nextS2HandoffReached) {
                // Stage 1 Cruise: both cameras keep S2 scanning OFF until after S2 Handoff!
                nextStage = SimDetectStage.STAGE1_NAV
                nextDownPaused = true
                nextFrontHits = 0
                nextDownHits = 0
                nextReappBase = null
                nextReappOut = null
                nextReappPhase = "IDLE"
                nextMotorCut = false
            } else if (cur.detectStage == SimDetectStage.STAGE1_NAV) {
                // Just passed last NAV WP -> enter straight-in S2_INBOUND_SCAN toward probable net at first S2 WP!
                nextStage = SimDetectStage.S2_INBOUND_SCAN
                nextDownPaused = (latestS2Mode == SimS2CamMode.FRONT)
                nextFrontHits = 0
                nextDownHits = 0
            } else if (!vTgt.enabled) {
                if (cur.detectStage == SimDetectStage.S2_INBOUND_SCAN && distToS2Handoff > handoffCaptureM) {
                    // Still flying straight inbound to first S2 WP scanning both cameras (no premature turn!)
                    nextStage = SimDetectStage.S2_INBOUND_SCAN
                    nextLoiterActive = false
                    nextDownPaused = (latestS2Mode == SimS2CamMode.FRONT)
                    nextFrontHits = 0
                    nextDownHits = 0
                } else {
                    // Reached first S2 WP with no net spotted -> execute full Snake Search covering all blind spots!
                    if (cur.detectStage != SimDetectStage.DUAL_SCAN || nextSnakeWps.isEmpty()) {
                        startSnakeSearchAroundS2(cur.headingRad)
                        onStatus("No net at WP${firstS2Wp?.seq ?: 0} — Starting Snake Search (${nextSnakeWps.size} pts)")
                    }
                    nextStage = SimDetectStage.DUAL_SCAN
                    nextLoiterActive = true
                    nextLoiterElapsed += dt
                    nextDownPaused = (latestS2Mode == SimS2CamMode.FRONT)
                    nextFrontHits = 0
                    nextDownHits = 0
                    nextReappBase = null
                    nextReappOut = null
                    nextReappPhase = "IDLE"
                    nextMotorCut = false
                    if (appCfg.searchTimeoutSec > 0 && nextLoiterElapsed >= appCfg.searchTimeoutSec.toFloat()) {
                        nextStage = SimDetectStage.S2_TIMEOUT_RTL
                        nextLoiterActive = false
                        nextDownPaused = true
                        onStatus("S2 Snake Search Timeout (${appCfg.searchTimeoutSec}s) — Returning Home (WP0)")
                    }
                }
            } else if (cur.detectStage == SimDetectStage.GO_AROUND) {
                nextMotorCut = false
                nextDownPaused = (latestS2Mode == SimS2CamMode.FRONT)
                if (aglM >= handoffAltF - 4f) {
                    nextStage = SimDetectStage.DUAL_SCAN
                }
            } else if (cur.motorCutActive && appCfg.approachMode == ApproachMode.NET_CAPTURE) {
                // Already committed past motor-cut distance at low altitude: glide straight into the net!
                nextStage = SimDetectStage.STAGE2_FRONT
                nextDownPaused = true
                nextMotorCut = true
            } else if (allowFrontLockNow) {
                nextFrontHits += 1
                nextDownHits = 0
                nextLastFrontHit = simT
                if (nextFrontHits >= 2) {
                    val reqSlopeDeg = Math.toDegrees(atan2((aglM - captureAltF).coerceAtLeast(0f).toDouble(), distToVTgt.coerceAtLeast(1f).toDouble()))
                    val tooHighForDirectNet = !latestFrame.isMultirotor &&
                        appCfg.approachMode == ApproachMode.NET_CAPTURE &&
                        cur.detectStage != SimDetectStage.STAGE2_FRONT &&
                        reqSlopeDeg > max(appCfg.glideSlopeDeg + 7.0, 19.0)

                    if (tooHighForDirectNet) {
                        val (bPt, iPt) = buildAlignedReapproach()
                        nextReappBase = bPt
                        nextReappOut = iPt
                        nextReappPhase = "BASE"
                        nextStage = SimDetectStage.DOWN_REAPPROACH
                        nextLoiterActive = false
                        nextDownPaused = true
                        nextFrontHits = 0
                        nextMotorCut = false
                        onStatus("Too high (${aglM.roundToInt()}m @ ${distToVTgt.roundToInt()}m) — aligning onto ${appCfg.netAngleDeg}° net final")
                    } else {
                        nextStage = SimDetectStage.STAGE2_FRONT
                        nextLoiterActive = false
                        nextDownPaused = true
                        nextReappBase = null
                        nextReappOut = null
                        nextReappPhase = "IDLE"
                        if (appCfg.approachMode == ApproachMode.NET_CAPTURE &&
                            cutDistF > 0f &&
                            distToVTgt <= cutDistF &&
                            aglM <= netTopM + 6.0f
                        ) {
                            nextMotorCut = true
                        }
                    }
                }
            } else {
                nextFrontHits = 0
                when (cur.detectStage) {
                    SimDetectStage.STAGE2_FRONT, SimDetectStage.STAGE2_COAST -> {
                        if (simT - cur.lastFrontHitSimT <= 1.5f) {
                            nextStage = SimDetectStage.STAGE2_COAST
                            nextDownPaused = true
                        } else {
                            nextMotorCut = false
                            if (appCfg.approachMode == ApproachMode.NET_CAPTURE && aglM < handoffAltF - 5f) {
                                nextStage = SimDetectStage.GO_AROUND
                                nextDownPaused = (latestS2Mode == SimS2CamMode.FRONT)
                            } else {
                                nextStage = SimDetectStage.DUAL_SCAN
                                nextDownPaused = (latestS2Mode == SimS2CamMode.FRONT)
                            }
                        }
                    }

                    SimDetectStage.DOWN_REAPPROACH -> {
                        nextDownPaused = true
                        nextMotorCut = false
                        val basePt = cur.reapproachBasePos
                        val outPt = cur.reapproachOutboundPos
                        if (cur.reapproachPhase == "BASE" && basePt != null) {
                            val dBase = hypot((basePt.x - cur.pos.x).toDouble(), (basePt.z - cur.pos.z).toDouble()).toFloat()
                            if (dBase < 38f) {
                                nextReappPhase = "OUTBOUND"
                            }
                        } else if (cur.reapproachPhase == "OUTBOUND" && outPt != null) {
                            val dOut = hypot((outPt.x - cur.pos.x).toDouble(), (outPt.z - cur.pos.z).toDouble()).toFloat()
                            if (dOut < 35f) {
                                nextReappPhase = "INBOUND"
                            }
                        } else if (cur.reapproachPhase == "INBOUND") {
                            if (distToVTgt < 24f) {
                                nextStage = SimDetectStage.DUAL_SCAN
                                nextDownPaused = (latestS2Mode == SimS2CamMode.FRONT)
                                nextReappBase = null
                                nextReappOut = null
                                nextReappPhase = "IDLE"
                            }
                        }
                    }

                    SimDetectStage.S2_INBOUND_SCAN -> {
                        nextMotorCut = false
                        if (downSees) {
                            nextDownHits += 1
                            if (nextDownHits >= 2) {
                                val (bPt, iPt) = buildAlignedReapproach()
                                nextReappBase = bPt
                                nextReappOut = iPt
                                nextReappPhase = if (latestFrame.isMultirotor) "INBOUND" else "BASE"
                                nextStage = SimDetectStage.DOWN_REAPPROACH
                                nextLoiterActive = false
                                nextDownPaused = true
                                nextDownHits = 0
                            }
                        } else if (distToS2Handoff in 0f..handoffCaptureM) {
                            // Overflew first S2 WP without seeing net -> immediately expand into Snake Search!
                            startSnakeSearchAroundS2(cur.headingRad)
                            nextStage = SimDetectStage.DUAL_SCAN
                            nextDownPaused = (latestS2Mode == SimS2CamMode.FRONT)
                            nextDownHits = 0
                            onStatus("Net not at WP${firstS2Wp?.seq ?: 0} — Expanding into Snake Search (${nextSnakeWps.size} pts)")
                        } else {
                            nextDownHits = 0
                            nextDownPaused = (latestS2Mode == SimS2CamMode.FRONT)
                            nextLoiterActive = false
                        }
                    }

                    SimDetectStage.DUAL_SCAN -> {
                        nextMotorCut = false
                        if (nextSnakeWps.isEmpty()) {
                            startSnakeSearchAroundS2(cur.headingRad)
                        }
                        if (downSees) {
                            nextDownHits += 1
                            if (nextDownHits >= 2) {
                                val (bPt, iPt) = buildAlignedReapproach()
                                nextReappBase = bPt
                                nextReappOut = iPt
                                nextReappPhase = if (latestFrame.isMultirotor) "INBOUND" else "BASE"
                                nextStage = SimDetectStage.DOWN_REAPPROACH
                                nextLoiterActive = false
                                nextDownPaused = true
                                nextDownHits = 0
                            }
                        } else {
                            nextDownHits = 0
                            nextDownPaused = (latestS2Mode == SimS2CamMode.FRONT)
                            nextLoiterActive = true
                            nextLoiterElapsed += dt
                            if (appCfg.searchTimeoutSec > 0 && nextLoiterElapsed >= appCfg.searchTimeoutSec.toFloat()) {
                                nextStage = SimDetectStage.S2_TIMEOUT_RTL
                                nextLoiterActive = false
                                nextDownPaused = true
                                onStatus("S2 Snake Search Timeout (${appCfg.searchTimeoutSec}s) — Returning Home (WP0)")
                            }
                        }
                    }

                    SimDetectStage.STAGE1_NAV, SimDetectStage.GO_AROUND, SimDetectStage.S2_TIMEOUT_RTL, SimDetectStage.STALL_CRASH, SimDetectStage.NET_CAPTURED -> Unit
                }
            }

            // ---------- 3. Compute Active Guidance Target + Predictive Turn-Lead & Early Elevon Pre-Deflection ----------
            var predictiveRollFfRad = 0f
            var nextPreBanking = false
            var nextPreBankSign = 0
            var nextLeadDistM = 0f
            var nextCarrotPos: Vec3? = null
            var stage1PredictiveAdvance = false

            val steerTargetPos: Vec3 = when (nextStage) {
                SimDetectStage.STAGE2_FRONT -> {
                    when (appCfg.approachMode) {
                        ApproachMode.NET_CAPTURE -> {
                            val glideAgl = (captureAltF + distToVTgt * tan(glideSlopeRad)).coerceIn(captureAltF, max(captureAltF, handoffAltF))
                            Vec3(vTgt.pos.x, vTgt.pos.y + glideAgl, vTgt.pos.z)
                        }

                        ApproachMode.OVERFLY_HOLD -> {
                            Vec3(vTgt.pos.x, vTgt.pos.y + handoffAltF, vTgt.pos.z)
                        }

                        ApproachMode.ORBIT_TARGET -> {
                            nextOrbitAngle = (cur.orbitAngleRad + dt * 0.45f) % (2f * PI.toFloat())
                            val orbitR = 55f
                            Vec3(
                                vTgt.pos.x + cos(nextOrbitAngle) * orbitR,
                                vTgt.pos.y + handoffAltF,
                                vTgt.pos.z + sin(nextOrbitAngle) * orbitR
                            )
                        }
                    }
                }

                SimDetectStage.DOWN_REAPPROACH -> {
                    when {
                        nextReappPhase == "BASE" && nextReappBase != null -> nextReappBase
                        nextReappPhase == "OUTBOUND" && nextReappOut != null -> nextReappOut
                        else -> Vec3(vTgt.pos.x, vTgt.pos.y + handoffAltF, vTgt.pos.z)
                    }
                }

                SimDetectStage.GO_AROUND -> {
                    cur.pos + Vec3(sin(cur.headingRad) * 140f, handoffAltF + 6f - aglM, cos(cur.headingRad) * 140f)
                }

                SimDetectStage.STAGE2_COAST -> {
                    cur.pos + Vec3(sin(cur.headingRad) * 120f, 0f, cos(cur.headingRad) * 120f)
                }

                SimDetectStage.S2_INBOUND_SCAN -> {
                    // Fly straight & wings-level toward the first S2 WP (probable catching net) descending cleanly to handoffAltM!
                    nextLoiterCenter ?: firstS2Wp?.let { Vec3(it.pos.x, it.groundY + handoffAltF, it.pos.z) } ?: wpTarget.pos
                }

                SimDetectStage.DUAL_SCAN -> {
                    // Follow Custom S2 Loiter Points (from Map S2_LOITER or in-sim editor) or Auto Snake!
                    if (latestLoiterMode == S2LoiterMode.CUSTOM) {
                        val liveCustom = resolveCustomLoiterWorldPoints(
                            wps = wps,
                            s2Wp = firstS2Wp,
                            approachHdgRad = nextApproachHdg,
                            customOffsets = latestCustomLoiters,
                            handoffAltM = handoffAltF,
                            grid = terrainGrid
                        )
                        if (liveCustom.isNotEmpty()) {
                            nextSnakeWps = liveCustom
                            nextSnakeIdx = nextSnakeIdx.coerceIn(0, liveCustom.lastIndex)
                        }
                    }
                    if (nextSnakeWps.isEmpty()) {
                        startSnakeSearchAroundS2(cur.headingRad)
                    }
                    if (nextSnakeWps.isNotEmpty()) {
                        var sIdx = nextSnakeIdx.coerceIn(0, nextSnakeWps.lastIndex)
                        val prevSnakePt = nextSnakeWps[(sIdx - 1 + nextSnakeWps.size) % nextSnakeWps.size]
                        val curSnakePt = nextSnakeWps[sIdx]
                        val nxtSnakePt = nextSnakeWps[(sIdx + 1) % nextSnakeWps.size]
                        val snakeCaptureR = if (latestFrame.isMultirotor) 14f else 24f

                        if (latestTurnAnticipation && !latestFrame.isMultirotor && nextSnakeWps.size >= 2) {
                            val pred = computePredictiveTurnGuidance(
                                pos = cur.pos,
                                prevPt = prevSnakePt,
                                curPt = curSnakePt,
                                nextPt = nxtSnakePt,
                                airspeedMs = max(cur.airspeedMs, cur.groundSpeedMs),
                                maxBankRad = 0.84f,
                                minCaptureM = snakeCaptureR,
                                isMultirotor = false
                            )
                            nextLeadDistM = pred.leadDistanceM
                            if (pred.shouldAdvance) {
                                sIdx = (sIdx + 1) % nextSnakeWps.size
                                nextSnakeIdx = sIdx
                                nextSnakeWps[sIdx]
                            } else {
                                predictiveRollFfRad = pred.rollFeedForwardRad
                                nextPreBanking = pred.isPreBanking
                                nextPreBankSign = when {
                                    pred.rollFeedForwardRad > 0.04f -> 1
                                    pred.rollFeedForwardRad < -0.04f -> -1
                                    else -> 0
                                }
                                nextCarrotPos = pred.aimPos
                                pred.aimPos
                            }
                        } else {
                            val distSnake = hypot((curSnakePt.x - cur.pos.x).toDouble(), (curSnakePt.z - cur.pos.z).toDouble()).toFloat()
                            if (distSnake < snakeCaptureR) {
                                sIdx = (sIdx + 1) % nextSnakeWps.size
                                nextSnakeIdx = sIdx
                            }
                            nextSnakeWps[sIdx]
                        }
                    } else {
                        nextLoiterCenter ?: wpTarget.pos
                    }
                }

                SimDetectStage.S2_TIMEOUT_RTL -> wps.first().pos

                SimDetectStage.STAGE1_NAV -> {
                    if (latestTurnAnticipation && !latestFrame.isMultirotor) {
                        val prevNavWp = ((targetIdx - 1) downTo 0).firstOrNull { wps[it].action != "S2_LOITER" }?.let { wps[it] } ?: wps.first()
                        val nextNavIdxPreview = ((targetIdx + 1) until wps.size).firstOrNull { wps[it].action != "S2_LOITER" }
                            ?: if (latestLoop) wps.indexOfFirst { it.action != "S2_LOITER" }.takeIf { it >= 0 && it != targetIdx } else null
                        val nextNavWp = nextNavIdxPreview?.let { wps[it] }
                        val pred = computePredictiveTurnGuidance(
                            pos = cur.pos,
                            prevPt = prevNavWp.pos,
                            curPt = wpTarget.pos,
                            nextPt = nextNavWp?.pos,
                            airspeedMs = max(cur.airspeedMs, cur.groundSpeedMs),
                            maxBankRad = 0.84f,
                            minCaptureM = 24f,
                            isMultirotor = false
                        )
                        nextLeadDistM = pred.leadDistanceM
                        stage1PredictiveAdvance = pred.shouldAdvance
                        predictiveRollFfRad = pred.rollFeedForwardRad
                        nextPreBanking = pred.isPreBanking
                        nextPreBankSign = when {
                            pred.rollFeedForwardRad > 0.04f -> 1
                            pred.rollFeedForwardRad < -0.04f -> -1
                            else -> 0
                        }
                        nextCarrotPos = pred.aimPos
                        pred.aimPos
                    } else {
                        wpTarget.pos
                    }
                }

                SimDetectStage.STALL_CRASH, SimDetectStage.NET_CAPTURED -> wpTarget.pos
            }

            val dx = steerTargetPos.x - cur.pos.x
            val dz = steerTargetPos.z - cur.pos.z
            val desiredTrackRad = atan2(dx, dz)
            val desiredTrackDeg = ((Math.toDegrees(desiredTrackRad.toDouble()) + 360.0) % 360.0)

            // Wind vector in world X (East) / Z (North)
            val wxState = latestWeather
            val windBlowToRad = Math.toRadians((wxState.windFromDeg + 180.0) % 360.0).toFloat()
            val windSpeedMs = (wxState.windSpeedKmh / 3.6).toFloat()
            val gustSpreadMs = ((wxState.windGustKmh - wxState.windSpeedKmh).coerceAtLeast(0.0) / 3.6).toFloat()
            val gustWave = (sin((simT * 1.7f).toDouble()) * 0.55 + sin((simT * 3.9f).toDouble()) * 0.45).toFloat()
            val instWindMs = (windSpeedMs + gustSpreadMs * 0.45f * gustWave).coerceAtLeast(0f)
            val windVx = sin(windBlowToRad) * instWindMs
            val windVz = cos(windBlowToRad) * instWindMs

            val baseTargetSpd = if (nextStage == SimDetectStage.STAGE2_FRONT && appCfg.approachMode == ApproachMode.NET_CAPTURE) {
                appCfg.approachSpeedMs.toFloat() * if (nextMotorCut) 0.90f else 1.0f
            } else {
                latestAirspeed
            }
            val testedAf = latestTested
            val maxSpdCap = if (latestFrame.isMultirotor) 22f else 62f
            val commandedAirspeed = if (latestAutoAdjust) {
                (baseTargetSpd + latestWeatherAdj.gust_margin_ms.toFloat() * if (nextStage == SimDetectStage.STAGE2_FRONT) 0.5f else 1.0f).coerceIn(
                    if (latestFrame.isMultirotor) 6f else 10f,
                    maxSpdCap
                )
            } else {
                baseTargetSpd.coerceIn(6f, maxSpdCap)
            }

            val autoFlapTarget = when {
                !latestFlapsEnabled || latestFrame.isMultirotor -> 0f
                nextStage == SimDetectStage.STAGE2_FRONT && appCfg.approachMode == ApproachMode.NET_CAPTURE -> if (nextMotorCut) 90f else 75f
                nextStage == SimDetectStage.DUAL_SCAN || nextStage == SimDetectStage.DOWN_REAPPROACH || nextStage == SimDetectStage.S2_INBOUND_SCAN -> 30f
                abs(cur.rollRad) > 0.45f || cur.airspeedMs < 14f -> 25f
                else -> 0f
            }
            val effFlapPctNow = if (latestFlapsEnabled) max(latestFlapPct, autoFlapTarget) else 0f
            liveAutoFlapPct = effFlapPctNow

            // Dynamic Thrust-vs-Drag Propulsion Integration when a Tested Airframe is active!
            var liveThrottlePct = if (nextMotorCut) 0 else 60
            var isUnderpowered = false
            val effAirspeed: Float = if (testedAf != null && !latestFrame.isMultirotor) {
                val curV = cur.airspeedMs.coerceIn(6f, 65f)
                val massKg = (testedAf.spec.weightGrams / 1000.0).coerceAtLeast(0.1)
                val weightN = massKg * 9.81
                val curBankNz = (1.0 / cos(cur.rollRad.toDouble()).coerceAtLeast(0.25)).coerceIn(1.0, 4.5)
                val rho = ((wxState.pressureHpa * 100.0) / (287.05 * (wxState.tempC + 273.15))).coerceIn(0.85, 1.45)
                val qNow = 0.5 * rho * curV.toDouble() * curV.toDouble()
                val sArea = testedAf.wingAreaM2.coerceAtLeast(0.005)
                val ar = testedAf.aspectRatio.coerceAtLeast(1.0)
                val isWing = latestFrame == FrameType.FLYING_WING
                val eOsw = if (isWing) 0.78 else 0.83
                val cd0 = if (isWing) 0.028 else 0.039
                val activeFlapBoost = if (latestFlapsEnabled && testedAf.flapClBoostMax > 0.0) {
                    testedAf.flapClBoostMax * (effFlapPctNow.toDouble() / 100.0)
                } else {
                    0.0
                }
                val clMax = (if (isWing) 1.15 else 1.38) + activeFlapBoost
                val clNow = ((weightN * curBankNz) / (qNow * sArea).coerceAtLeast(1e-4)).coerceAtMost(clMax * 1.15)
                val cdNow = cd0 + activeFlapBoost * 0.085 + (clNow * clNow) / (PI * eOsw * ar) + if (cur.stallActive) 0.14 else 0.0
                val dragN = qNow * (sArea * cdNow + 0.0045)
                val gravCompN = weightN * sin(cur.pitchRad.toDouble())

                // Dynamic prop thrust available at current airspeed (rolls off smoothly toward propPitchSpeedMs)
                val vPitch = testedAf.propPitchSpeedMs.coerceAtLeast(18.0)
                val maxAvailThrustN = if (nextMotorCut || curV.toDouble() >= vPitch) {
                    0.0
                } else {
                    testedAf.staticThrustN * (1.0 - (curV.toDouble() / vPitch).pow(1.6)).coerceAtLeast(0.0)
                }

                // Autothrottle tries to hold commandedAirspeed; saturates at 100% if motor lacks thrust!
                val desiredAccel = ((commandedAirspeed - curV).toDouble() * 1.45).coerceIn(-6.5, 14.0)
                val reqThrustN = (dragN + gravCompN + massKg * desiredAccel).coerceAtLeast(0.0)
                val actualThrustN = if (nextMotorCut) 0.0 else reqThrustN.coerceIn(0.0, maxAvailThrustN.coerceAtLeast(0.0))

                liveThrottlePct = when {
                    nextMotorCut -> 0
                    maxAvailThrustN <= 0.05 -> 100
                    else -> ((actualThrustN / maxAvailThrustN) * 100.0).roundToInt().coerceIn(0, 100)
                }
                isUnderpowered = !nextMotorCut && !testedAf.canSustainLevelFlight || (!nextMotorCut && reqThrustN > maxAvailThrustN * 1.05 && curV < commandedAirspeed - 0.8f)

                val netAccel = ((actualThrustN - dragN - gravCompN) / massKg).coerceIn(-12.0, 18.0)
                (curV + netAccel.toFloat() * dt).coerceIn(6.0f, 64.0f)
            } else {
                commandedAirspeed
            }

            val legWind = computeLegWindComponents(desiredTrackDeg, wxState, effAirspeed.toDouble())
            val appliedCrabRad = if (latestAutoAdjust && nextStage != SimDetectStage.STAGE2_COAST) {
                Math.toRadians(legWind.crabAngleDeg).toFloat()
            } else {
                0f
            }
            val commandedHeading = wrapPi(desiredTrackRad + appliedCrabRad)
            val headingErr = wrapPi(commandedHeading - cur.headingRad)
            val altErr = steerTargetPos.y - cur.pos.y

            val turbIntensity = when (wxState.turbulenceLevel) {
                "SEVERE" -> 1.0f
                "MODERATE" -> 0.60f
                "LIGHT" -> 0.28f
                else -> 0.06f
            }
            val dampingFactor = if (latestAutoAdjust) 0.42f else 1.0f
            // Scale gust bumpiness realistically by tested airframe wing loading (heavier wing loading cuts through turbulence cleaner)
            val wlGustFactor = if (testedAf != null) {
                (45.0 / testedAf.wingLoadingGDm2.coerceAtLeast(12.0)).pow(0.45).toFloat().coerceIn(0.42f, 1.55f)
            } else {
                1.0f
            }
            val turbRoll = (sin((simT * 5.3f).toDouble()) * 0.6 + sin((simT * 9.1f).toDouble()) * 0.4).toFloat() * 0.14f * turbIntensity * dampingFactor * wlGustFactor
            val turbPitch = (sin((simT * 4.1f + 1.3f).toDouble()) * 0.65 + cos((simT * 7.7f).toDouble()) * 0.35).toFloat() * 0.08f * turbIntensity * dampingFactor * wlGustFactor

            // Evaluate aerodynamic stall condition BEFORE control surface mixing so stalling breaks control authority!
            val rawBaseStallMs = testedAf?.stallSpeedMs ?: if (latestFrame.isMultirotor) 0.0 else 9.0
            // Deployed wing flaps raise CLmax -> genuinely lowers Vstall!
            val flapStallScale = if (testedAf != null && latestFlapsEnabled && effFlapPctNow > 1f && testedAf.flapClBoostMax > 0.0) {
                val baseClMax = if (latestFrame == FrameType.FLYING_WING) 1.15 else 1.38
                val boost = testedAf.flapClBoostMax * (effFlapPctNow.toDouble() / 100.0)
                sqrt(baseClMax / (baseClMax + boost))
            } else {
                1.0
            }
            // High T/W powered propwash/thrust-vectoring offers modest stall margin under throttle, disappearing immediately at MOTOR CUT!
            val poweredStallRelief = if (testedAf != null && !nextMotorCut && liveThrottlePct >= 70 && testedAf.thrustToWeight > 0.9) {
                (1.0 - ((testedAf.thrustToWeight - 0.9) * 0.10 * (liveThrottlePct / 100.0)).coerceIn(0.0, 0.14))
            } else {
                1.0
            }
            val baseStallSpeedMs = rawBaseStallMs * flapStallScale * poweredStallRelief
            val prevBankNz = if (latestFrame.isMultirotor) 1.0 else (1.0 / cos(cur.rollRad.toDouble()).coerceAtLeast(0.25)).coerceIn(1.0, 4.5)
            val stallSpeedEntry = baseStallSpeedMs * sqrt(prevBankNz)
            val nextStallActive = if (!latestFrame.isMultirotor && baseStallSpeedMs > 0.0) {
                if (!cur.stallActive) {
                    effAirspeed.toDouble() < stallSpeedEntry
                } else {
                    // Hysteresis: must recover airspeed cleanly above 1.08x 1G Vstall to break out of stall
                    effAirspeed.toDouble() < baseStallSpeedMs * 1.08
                }
            } else {
                false
            }
            val nextWingDropSign = if (nextStallActive && !cur.stallActive) {
                // Pick wing-drop direction from current bank or slight crosswind bias
                when {
                    abs(cur.rollRad) > 0.06f -> if (cur.rollRad >= 0f) 1f else -1f
                    legWind.crosswindKmh >= 0.0 -> 1f
                    else -> -1f
                }
            } else {
                cur.stallWingDropSign
            }
            val nextStallDuration = if (nextStallActive) cur.stallDurationSec + dt else 0f
            var nextHadStallOnFinal = cur.hadStallOnFinal || (nextStallActive && nextStage == SimDetectStage.STAGE2_FRONT)
            var nextFlightTestFailed = cur.flightTestFailed
            var nextFailureReason = cur.flightTestFailureReason

            val newRoll: Float
            val newPitch: Float
            val newHeading: Float
            val vx: Float
            val vy: Float
            val vz: Float

            if (latestFrame.isMultirotor) {
                val maxTilt = 0.40f
                val yawRate = (headingErr * 2.4f).coerceIn(-2.2f, 2.2f)
                newHeading = wrapPi(cur.headingRad + yawRate * dt)
                val horizDist = hypot(dx.toDouble(), dz.toDouble()).toFloat().coerceAtLeast(1f)
                val cruise = effAirspeed.coerceIn(5f, 22f) * min(1f, horizDist / 25f).coerceAtLeast(0.35f)
                val desiredPitch = (-0.22f * (cruise / 15f) + turbPitch).coerceIn(-maxTilt, maxTilt)
                val desiredRoll = (headingErr * 0.48f + turbRoll).coerceIn(-maxTilt, maxTilt)
                newPitch = cur.pitchRad + (desiredPitch - cur.pitchRad) * min(1f, dt * 5f)
                newRoll = cur.rollRad + (desiredRoll - cur.rollRad) * min(1f, dt * 5f)
                val driftFactor = if (latestAutoAdjust) 0.12f else 0.55f
                vx = (dx / horizDist) * cruise + windVx * driftFactor
                vz = (dz / horizDist) * cruise + windVz * driftFactor
                vy = (altErr * 0.6f).coerceIn(-5f, 5f)
            } else if (nextStallActive) {
                // REALISTIC STALL BREAK: wing drops violently, roll control authority collapses, nose drops, aircraft spins down!
                val stallDeficit = ((stallSpeedEntry - effAirspeed.toDouble()) / stallSpeedEntry.coerceAtLeast(1.0)).coerceIn(0.0, 1.0).toFloat()
                val stallSev = (0.35f + stallDeficit * 2.2f + nextStallDuration * 0.42f).coerceIn(0.35f, 1.0f)

                // Residual aileron/elevon authority drops to ~10% and is overwhelmed by uncommanded wing-drop torque + buffet
                val buffetRoll = (sin((simT * 19.0f).toDouble()) * 0.11 + cos((simT * 29.0f).toDouble()) * 0.06).toFloat()
                val residualRollCmd = (headingErr * 0.18f).coerceIn(-0.15f, 0.15f)
                val uncommandedWingDrop = nextWingDropSign * (0.95f + 0.45f * stallSev) + buffetRoll + residualRollCmd
                newRoll = (cur.rollRad + (uncommandedWingDrop - cur.rollRad) * min(1f, dt * (2.6f + 2.0f * stallSev))).coerceIn(-1.45f, 1.45f)

                // Uncommanded spin yaw departs heading off the mission path
                val spinYawRate = nextWingDropSign * (1.15f + 0.85f * stallSev)
                newHeading = wrapPi(cur.headingRad + spinYawRate * dt)

                // Nose drops sharply (-30 deg to -47 deg), overriding altitude hold!
                val noseDropPitch = -(0.52f + 0.30f * stallSev) + (sin((simT * 15.0f).toDouble()) * 0.05).toFloat()
                newPitch = (cur.pitchRad + (noseDropPitch - cur.pitchRad) * min(1f, dt * 3.8f)).coerceIn(-0.92f, 0.25f)

                // Forward airspeed decays in stall while vertical sink accelerates steeply
                val stalledHorizSpd = effAirspeed * (0.76f - 0.14f * stallSev)
                vx = stalledHorizSpd * cos(newPitch) * sin(newHeading) + windVx
                vz = stalledHorizSpd * cos(newPitch) * cos(newHeading) + windVz
                vy = (effAirspeed * sin(newPitch) - (3.5f + 5.5f * stallSev)).coerceIn(-22.0f, -4.2f)
            } else {
                // Normal attached airflow: crisp fixed-wing control authority
                val maxBank = if (nextStage == SimDetectStage.STAGE2_FRONT || nextStage == SimDetectStage.DOWN_REAPPROACH) 0.88f else 0.84f
                val rollGain = when {
                    nextStage == SimDetectStage.STAGE2_FRONT -> 1.85f
                    nextStage == SimDetectStage.DOWN_REAPPROACH -> 1.70f
                    latestAutoAdjust -> 1.55f
                    else -> 1.25f
                }
                val desiredRoll = (headingErr * rollGain + predictiveRollFfRad + turbRoll).coerceIn(-maxBank, maxBank)
                val rollRespRate = if (nextPreBanking) 8.0f else 6.8f
                newRoll = cur.rollRad + (desiredRoll - cur.rollRad) * min(1f, dt * rollRespRate)
                val turnRate = ((9.81f * tan(newRoll)) / effAirspeed).coerceIn(-1.60f, 1.60f)
                newHeading = wrapPi(cur.headingRad + turnRate * dt)

                val maxPitch = 0.36f
                val desiredPitch = if (nextStage == SimDetectStage.STAGE2_FRONT && appCfg.approachMode == ApproachMode.NET_CAPTURE && vTgt.enabled) {
                    val targetNetY = vTgt.pos.y + captureAltF
                    val idealSlopeY = min(vTgt.pos.y + handoffAltF, targetNetY + distToVTgt * tan(glideSlopeRad))
                    val aimY = if (distToVTgt < 65f) targetNetY else (targetNetY * 0.65f + idealSlopeY * 0.35f)
                    val pathAngle = atan2(aimY - cur.pos.y, distToVTgt.coerceAtLeast(0.8f)).coerceIn(-0.34f, 0.25f)
                    val estGndSpd = hypot((effAirspeed * sin(newHeading) + windVx).toDouble(), (effAirspeed * cos(newHeading) + windVz).toDouble()).toFloat().coerceAtLeast(6f)
                    val reqVy = estGndSpd * tan(pathAngle)
                    val sinP = (reqVy / effAirspeed.coerceAtLeast(6f)).coerceIn(-0.36f, 0.30f)
                    (asin(sinP) + turbPitch * 0.35f).coerceIn(-0.36f, 0.30f)
                } else {
                    (altErr * 0.028f + turbPitch).coerceIn(-maxPitch, maxPitch)
                }
                newPitch = cur.pitchRad + (desiredPitch - cur.pitchRad) * min(1f, dt * 7.5f)

                val airVx = effAirspeed * cos(newPitch) * sin(newHeading)
                val airVz = effAirspeed * cos(newPitch) * cos(newHeading)
                vx = airVx + windVx
                vz = airVz + windVz
                val motorCutGlideCap = if (testedAf != null && nextMotorCut) {
                    -(effAirspeed / testedAf.ldRatio.toFloat().coerceIn(3.5f, 18.0f))
                } else {
                    Float.POSITIVE_INFINITY
                }
                vy = min(effAirspeed * sin(newPitch), motorCutGlideCap)
            }

            // Compute live Flight-Test Structural & Aero Telemetry
            val bankLoadG = when {
                latestFrame.isMultirotor -> 1.0f
                nextStallActive -> 0.55f // Unloaded wing during stall break
                else -> (1.0 / cos(newRoll.toDouble()).coerceAtLeast(0.20)).toFloat().coerceIn(1.0f, 6.0f)
            }
            val pitchRateG = ((newPitch - cur.pitchRad) / dt.coerceAtLeast(0.01f)) * (effAirspeed / 9.81f) * 0.35f
            val liveLoadG = (bankLoadG + pitchRateG).coerceIn(0.2f, 9.5f)
            val peakLoadG = max(cur.peakLoadG, liveLoadG)
            val liveSf = if (testedAf != null) {
                (testedAf.maxSafeG / liveLoadG.toDouble().coerceAtLeast(0.5)).toFloat().coerceIn(0.1f, 25f)
            } else {
                9.9f
            }
            val stallSpeedBank = baseStallSpeedMs * sqrt(bankLoadG.toDouble().coerceAtLeast(1.0))
            val isStallWarn = nextStallActive || (!latestFrame.isMultirotor && baseStallSpeedMs > 0.0 && effAirspeed.toDouble() < stallSpeedBank * 1.06)
            val isOverGWarn = testedAf != null && liveSf < 1.0f
            val livePowerW = if (nextMotorCut) {
                0f
            } else if (testedAf != null) {
                val peakW = (testedAf.motorThrustGrams / 1000.0) * (145.0 + 35.0 * min(testedAf.thrustToWeight, 2.2))
                val weightN = (testedAf.spec.weightGrams / 1000.0) * 9.81
                val dragBaseN = (weightN * liveLoadG.toDouble()) / testedAf.ldRatio.coerceAtLeast(2.5)
                val climbW = weightN * vy.toDouble().coerceAtLeast(0.0)
                val aeroW = (((dragBaseN * effAirspeed.toDouble()) + climbW) / 0.62)
                max(aeroW, peakW * (liveThrottlePct / 100.0).pow(1.4)).toFloat().coerceAtLeast(8f)
            } else {
                0f
            }
            var nextNetImpactVerdict = cur.netImpactVerdict

            val nextX = cur.pos.x + vx * dt
            val nextZ = cur.pos.z + vz * dt
            // Remove artificial 12m safety floor during active stall so plane genuinely crashes into terrain!
            val floorAgl = when {
                nextStallActive -> 0.0f
                nextStage == SimDetectStage.STAGE2_FRONT && appCfg.approachMode == ApproachMode.NET_CAPTURE -> 0.25f
                else -> 12f
            }
            val nextY = (cur.pos.y + vy * dt).coerceAtLeast(planeGroundY + floorAgl)
            var nextPos = Vec3(nextX, nextY, nextZ)

            // Detect Ground Impact from Stall -> FAIL THE FLIGHT TEST IMMEDIATELY!
            if (nextStallActive && nextY <= planeGroundY + 0.45f) {
                nextPos = Vec3(nextX, planeGroundY + 0.4f, nextZ)
                nextStage = SimDetectStage.STALL_CRASH
                nextMotorCut = true
                nextFlightTestFailed = true
                nextFailureReason = "STALL CRASH • AIR ${fmt(effAirspeed.toDouble(), 1)} < VSTALL ${fmt(stallSpeedEntry, 1)} m/s"
                nextNetImpactVerdict = "FAIL — $nextFailureReason"
                isPlaying = false
                onStatus("FLIGHT TEST FAILED: $nextFailureReason")
            }
            val actualTrackRad = atan2(vx, vz)
            val actualGroundSpeed = hypot(vx.toDouble(), vz.toDouble()).toFloat()

            var nextTargetIdx = targetIdx
            val newDistWp = hypot((wpTarget.pos.x - nextX).toDouble(), (wpTarget.pos.z - nextZ).toDouble()).toFloat()
            val captureRadius = if (latestFrame.isMultirotor) 14f else 24f
            if (!nextStallActive && nextStage == SimDetectStage.STAGE1_NAV && (newDistWp < captureRadius || stage1PredictiveAdvance)) {
                if (wpTarget.action == "STAGE2_HANDOFF") {
                    nextS2HandoffReached = true
                    nextLoiterCenter = Vec3(wpTarget.pos.x, wpTarget.groundY + handoffAltF, wpTarget.pos.z)
                    startSnakeSearchAroundS2(cur.headingRad)
                    nextStage = SimDetectStage.DUAL_SCAN
                    nextDownPaused = (latestS2Mode == SimS2CamMode.FRONT)
                    onStatus("S2 WP${wpTarget.seq} reached — Starting Snake Search (${nextSnakeWps.size} pts)")
                } else {
                    val nextNavIdx = ((targetIdx + 1) until wps.size).firstOrNull { wps[it].action != "S2_LOITER" }
                    if (nextNavIdx != null) {
                        nextTargetIdx = nextNavIdx
                        val upcomingWp = wps[nextTargetIdx]
                        if (upcomingWp.action == "STAGE2_HANDOFF") {
                            // Cleared last NAV WP -> arm S2 scan immediately on inbound corridor to probable net at first S2 WP!
                            nextS2HandoffReached = true
                            nextLoiterCenter = Vec3(upcomingWp.pos.x, upcomingWp.groundY + handoffAltF, upcomingWp.pos.z)
                            nextLoiterActive = false
                            nextLoiterElapsed = 0f
                            nextApproachHdg = atan2(upcomingWp.pos.x - nextX, upcomingWp.pos.z - nextZ)
                            nextStage = SimDetectStage.S2_INBOUND_SCAN
                            nextDownPaused = (latestS2Mode == SimS2CamMode.FRONT)
                            onStatus("Cleared last NAV WP${wpTarget.seq} — S2 Scan ARMED inbound to WP${upcomingWp.seq}!")
                        }
                    } else if (latestLoop) {
                        nextTargetIdx = wps.indexOfFirst { it.action != "S2_LOITER" }.coerceAtLeast(0)
                    } else {
                        isPlaying = false
                    }
                }
            } else if (nextStage == SimDetectStage.S2_TIMEOUT_RTL) {
                val homeDist = hypot((wps.first().pos.x - nextX).toDouble(), (wps.first().pos.z - nextZ).toDouble()).toFloat()
                if (homeDist < captureRadius) {
                    if (latestLoop) {
                        nextTargetIdx = if (wps.size > 1) 1 else 0
                        nextS2HandoffReached = false
                        nextLoiterActive = false
                        nextLoiterElapsed = 0f
                        nextSnakeWps = emptyList()
                        nextSnakeIdx = 0
                        nextStage = SimDetectStage.STAGE1_NAV
                        onStatus("Returned Home (WP0) — looping mission")
                    } else {
                        isPlaying = false
                        onStatus("Returned Home (WP0) after S2 search timeout")
                    }
                }
            }

            // Check exact 3D Net-Plane Intersection (45° Angled Ramp OR 90° Vertical) or Overfly completion
            if (nextStage == SimDetectStage.STAGE2_FRONT && vTgt.enabled) {
                val postDist = hypot((vTgt.pos.x - nextPos.x).toDouble(), (vTgt.pos.z - nextPos.z).toDouble()).toFloat()
                val postAglOverNet = (nextPos.y - vTgt.pos.y).coerceAtLeast(0f)

                if (appCfg.approachMode == ApproachMode.NET_CAPTURE) {
                    if (cutDistF > 0f && postDist <= cutDistF && postAglOverNet <= netTopM + 6.0f) {
                        nextMotorCut = true
                    }
                    val d0 = netSignedDist(cur.pos)
                    val d1 = netSignedDist(nextPos)
                    if (d0 <= 0f && d1 >= 0f && (d1 - d0) > 1e-4f) {
                        val hitFrac = ((-d0) / (d1 - d0)).coerceIn(0f, 1f)
                        val hitPos = cur.pos + (nextPos - cur.pos) * hitFrac
                        val hitRight = (hitPos.x - vTgt.pos.x) * appRightX + (hitPos.z - vTgt.pos.z) * appRightZ
                        val hitAgl = (hitPos.y - vTgt.pos.y).coerceAtLeast(0f)
                        if (abs(hitRight) <= netHalfW + 0.5f) {
                            if (hitAgl <= netTopM) {
                                nextPos = hitPos
                                nextStage = SimDetectStage.NET_CAPTURED
                                nextMotorCut = true
                                nextCaptureAgl = hitAgl
                                isPlaying = false
                                if (nextStallActive || nextHadStallOnFinal) {
                                    nextFlightTestFailed = true
                                    nextFailureReason = "STALLED ON FINAL (AIR ${fmt(effAirspeed.toDouble(), 1)} < VSTALL ${fmt(stallSpeedEntry, 1)} m/s)"
                                    nextNetImpactVerdict = "FAIL — STALLED ON APPROACH"
                                    onStatus("FLIGHT TEST FAILED: $nextFailureReason")
                                } else if (testedAf != null) {
                                    val netStress = computeAirframeStress(
                                        spec = testedAf.spec,
                                        loadG = 1.0,
                                        isNetImpact = true,
                                        approachSpeedMs = actualGroundSpeed.toDouble(),
                                        netStopDistM = testedAf.netStopDistM
                                    )
                                    if (netStress.statusLabel == "FAIL") {
                                        nextFlightTestFailed = true
                                        nextFailureReason = "NET IMPACT FAIL (SF ${fmt(netStress.safetyFactor, 2)} @ ${fmt(netStress.netImpactG, 1)}G)"
                                    }
                                    nextNetImpactVerdict = "${netStress.statusLabel} SF ${fmt(netStress.safetyFactor, 2)} (${fmt(netStress.netImpactG, 1)}G • ${fmt(netStress.netImpactForceN, 0)}N)"
                                    onStatus("NET CAPTURED @ ${fmt(hitAgl.toDouble(), 2)}m — Frame $nextNetImpactVerdict")
                                } else {
                                    nextNetImpactVerdict = ""
                                    onStatus("NET CAPTURED (${appCfg.netAngleDeg}°) @ ${fmt(hitAgl.toDouble(), 2)}m AGL (Target ${fmt(appCfg.captureAltM, 1)}m)")
                                }
                            } else {
                                // Passed over the top of the net -> abort & align for another pass
                                val (bPt, iPt) = buildAlignedReapproach()
                                nextReappBase = bPt
                                nextReappOut = iPt
                                nextReappPhase = "BASE"
                                nextStage = SimDetectStage.DOWN_REAPPROACH
                                nextDownPaused = true
                                nextMotorCut = false
                                onStatus("Overshot net (${fmt(hitAgl.toDouble(), 1)}m > ${fmt(netTopM.toDouble(), 1)}m) — re-approaching")
                            }
                        }
                    }
                } else if (appCfg.approachMode == ApproachMode.OVERFLY_HOLD && postDist < 18f) {
                    nextStage = SimDetectStage.STAGE2_COAST
                }
            }

            val s2Active = nextS2HandoffReached

            // Servo PWM mixing (reflects visual tracking turns + turbulence damping live!)
            val pNorm = (newPitch / 0.35f).coerceIn(-1f, 1f) * if (latestInvertPitch) -1f else 1f
            val elevonRollCmd = (newRoll + predictiveRollFfRad * 0.55f) / 0.72f
            val rNorm = elevonRollCmd.coerceIn(-1f, 1f) * if (latestInvertRoll) -1f else 1f
            val yNorm = (headingErr / 1.2f).coerceIn(-1f, 1f)
            val autoFlapDyn = when {
                !latestFlapsEnabled || latestFrame.isMultirotor -> 0f
                nextStage == SimDetectStage.STAGE2_FRONT && appCfg.approachMode == ApproachMode.NET_CAPTURE -> if (nextMotorCut) 90f else 75f
                nextStage == SimDetectStage.DUAL_SCAN || nextStage == SimDetectStage.DOWN_REAPPROACH || nextStage == SimDetectStage.S2_INBOUND_SCAN -> 30f
                else -> max(
                    ((abs(cur.rollRad) - 0.18f) / 0.55f).coerceIn(0f, 1f) * 32f,
                    ((16f - cur.airspeedMs) / 6f).coerceIn(0f, 1f) * 25f
                )
            }
            val effFlapDyn = if (latestFlapsEnabled) max(latestFlapPct, autoFlapDyn) else 0f
            liveAutoFlapPct = effFlapDyn
            val flapDelta = if (latestFlapsEnabled) (effFlapDyn / 100f * 360f).roundToInt() else 0
            val flapRollAssist = if (latestFlapsEnabled) (rNorm * 180f).roundToInt() else 0
            val flapPitchAssist = if (latestFlapsEnabled) (pNorm * 120f).roundToInt() else 0

            val ch2: Int
            val ch3: Int
            val ch4: Int
            val ch5: Int

            when (latestFrame) {
                FrameType.FLYING_WING -> {
                    ch2 = (1500f + pNorm * 320f + rNorm * 320f).roundToInt().coerceIn(1000, 2000)
                    ch3 = (1500f + pNorm * 320f - rNorm * 320f).roundToInt().coerceIn(1000, 2000)
                    ch4 = (1500 + flapDelta + flapPitchAssist + flapRollAssist).coerceIn(1000, 2000)
                    ch5 = (1500 - flapDelta - flapPitchAssist + flapRollAssist).coerceIn(1000, 2000)
                }

                FrameType.STANDARD_PLANE -> {
                    ch2 = (1500f + rNorm * 400f).roundToInt().coerceIn(1000, 2000)
                    ch3 = (1500f + pNorm * 400f).roundToInt().coerceIn(1000, 2000)
                    ch4 = (1500f + yNorm * 360f).roundToInt().coerceIn(1000, 2000)
                    ch5 = (1500 + flapDelta + flapPitchAssist).coerceIn(1000, 2000)
                }

                FrameType.VTAIL_PLANE -> {
                    ch2 = (1500f + rNorm * 400f).roundToInt().coerceIn(1000, 2000)
                    ch3 = (1500f + pNorm * 300f + yNorm * 300f).roundToInt().coerceIn(1000, 2000)
                    ch4 = (1500f + pNorm * 300f - yNorm * 300f).roundToInt().coerceIn(1000, 2000)
                    ch5 = (1500 + flapDelta + flapPitchAssist).coerceIn(1000, 2000)
                }

                FrameType.QUADROTOR -> {
                    ch2 = (1500f - pNorm * 280f).roundToInt().coerceIn(1000, 2000)
                    ch3 = (1500f + yNorm * 260f).roundToInt().coerceIn(1000, 2000)
                    ch4 = if (s2Active) 1900 else 1100
                    ch5 = 1500
                }
            }

            frameCounter += 1
            val nextTrail = if (frameCounter % 3 == 0) {
                (cur.trail + nextPos).takeLast(95)
            } else {
                cur.trail
            }

            flight = SimFlightState(
                pos = nextPos,
                headingRad = newHeading,
                trackRad = actualTrackRad,
                crabDeg = Math.toDegrees(wrapPi(newHeading - actualTrackRad).toDouble()).toFloat(),
                airspeedMs = effAirspeed,
                groundSpeedMs = actualGroundSpeed,
                crosswindKmh = legWind.crosswindKmh.toFloat(),
                headwindKmh = legWind.headwindKmh.toFloat(),
                pitchRad = newPitch,
                rollRad = newRoll,
                rotorSpinRad = (cur.rotorSpinRad + dt * if (nextMotorCut) 0f else (6f + 24f * (liveThrottlePct / 100f))) % (2f * PI.toFloat()),
                simTimeSec = simT,
                targetWpIdx = nextTargetIdx,
                distToTargetM = newDistWp,
                stage2Active = s2Active,
                s2HandoffReached = nextS2HandoffReached,
                distToS2HandoffM = distToS2Handoff,
                s2LoiterCenter = nextLoiterCenter,
                s2LoiterActive = nextLoiterActive,
                s2LoiterElapsedSec = nextLoiterElapsed,
                s2SnakeWaypoints = nextSnakeWps,
                s2SnakeWpIdx = nextSnakeIdx,
                s2ApproachHdgRad = nextApproachHdg,
                isPreBankingTurn = nextPreBanking,
                preBankSign = nextPreBankSign,
                activeLeadDistM = nextLeadDistM,
                predictiveCarrotPos = nextCarrotPos,
                detectStage = nextStage,
                downS2Paused = nextDownPaused,
                frontSeesTarget = frontSees,
                downSeesTarget = downSees,
                frontConsecHits = nextFrontHits,
                downConsecHits = nextDownHits,
                lastFrontHitSimT = nextLastFrontHit,
                reapproachBasePos = nextReappBase,
                reapproachOutboundPos = nextReappOut,
                reapproachPhase = nextReappPhase,
                distToVirtualTargetM = distToVTgt,
                detectSteerBearingErrDeg = Math.toDegrees(headingErr.toDouble()).toFloat(),
                motorCutActive = nextMotorCut,
                captureAglM = nextCaptureAgl,
                orbitAngleRad = nextOrbitAngle,
                liveLoadG = liveLoadG,
                peakLoadG = peakLoadG,
                liveStructuralSf = liveSf,
                livePowerW = livePowerW,
                liveThrottlePct = liveThrottlePct,
                isUnderpowered = isUnderpowered,
                isStallWarning = isStallWarn,
                isOverGWarning = isOverGWarn,
                stallActive = nextStallActive,
                stallDurationSec = nextStallDuration,
                stallWingDropSign = nextWingDropSign,
                hadStallOnFinal = nextHadStallOnFinal,
                flightTestFailed = nextFlightTestFailed,
                flightTestFailureReason = nextFailureReason,
                netImpactVerdict = nextNetImpactVerdict,
                ch2Pwm = ch2,
                ch3Pwm = ch3,
                ch4Pwm = ch4,
                ch5Pwm = ch5,
                trail = nextTrail
            )

            // v6.1 Step Matching FC Copilot Algorithm + Dynamic 3D Sim Battery Energy Drain
            val simCopilotNext = simCopilotController.step(
                dtSec = dt.toDouble(),
                missionSeq = nextTargetIdx,
                groundSpeedMs = actualGroundSpeed.toDouble(),
                turnAngleDeg = 60.0,
                piAlive = latestFaultPiAlive,
                orbMapLocked = latestFaultVisionValid && aglM >= 15f,
                visionValid = latestFaultVisionValid,
                gpsHealthy = !latestFaultGpsSpoof,
                gpsSpoofed = latestFaultGpsSpoof,
                netLocked = (nextStage == SimDetectStage.STAGE2_FRONT || nextStage == SimDetectStage.DOWN_REAPPROACH) && latestFaultPiAlive && latestFaultVisionValid,
                distToNetM = distToVTgt.toDouble(),
                lowBattRtl = simBatteryState.lowBattRtl,
                simMotorCut = nextMotorCut
            )
            copilotState = simCopilotNext
            simBatteryState = simBatteryEstimator.stepSim(
                dtSec = dt.toDouble(),
                throttlePct = if (liveThrottlePct > 0) liveThrottlePct.toDouble() else simCopilotNext.commandedThrottlePct,
                pitchDeg = Math.toDegrees(newPitch.toDouble()),
                rollDeg = Math.toDegrees(newRoll.toDouble()),
                speedMs = actualGroundSpeed.toDouble(),
                stage = nextStage.name,
                motorCut = nextMotorCut,
                measuredPropWatts = if (livePowerW > 1f) livePowerW.toDouble() else null
            )

            // Stream throttled servo commands (~6.5 Hz) to Computer if bench mirroring is active
            if (latestLiveServo) {
                val now = System.currentTimeMillis()
                val channelPayload = when (latestFrame) {
                    FrameType.FLYING_WING -> if (latestFlapsEnabled) {
                        mapOf(2 to ch2, 3 to ch3, 4 to ch4, 5 to ch5)
                    } else {
                        mapOf(2 to ch2, 3 to ch3)
                    }
                    FrameType.STANDARD_PLANE, FrameType.VTAIL_PLANE -> if (latestFlapsEnabled) {
                        mapOf(2 to ch2, 3 to ch3, 4 to ch4, 5 to ch5)
                    } else {
                        mapOf(2 to ch2, 3 to ch3, 4 to ch4)
                    }
                    FrameType.QUADROTOR -> mapOf(2 to ch2, 3 to ch3)
                }
                val changedEnough = channelPayload.any { (k, v) ->
                    abs(v - (lastSentMap[k] ?: 1500)) >= 8
                }
                if (now - lastSendMs >= 150L && (changedEnough || now - lastSendMs >= 450L)) {
                    lastSendMs = now
                    lastSentMap = channelPayload
                    apiClient.sendSimServos(channels = channelPayload, durationMs = 450) { ok, body ->
                        mainHandler.post {
                            if (ok) {
                                servoTxCount += 1
                                val chKeys = channelPayload.keys.sorted().joinToString(",") { "CH$it" }
                                lastServoTxStatus = "TX #$servoTxCount ($chKeys)"
                            } else {
                                lastServoTxStatus = "TX Err: ${body.take(26)}"
                            }
                        }
                    }
                }
            }

            delay(33L)
        }
    }

    LaunchedEffect(isPlaying, liveServoEnabled) {
        if ((!isPlaying || !liveServoEnabled) && propRemovedConfirmed && !telemetry.fc.armed && servoTxCount > 0) {
            apiClient.centerServos { ok, _ ->
                mainHandler.post {
                    lastServoTxStatus = if (ok) "Centered (1500 µs)" else "Center skipped"
                }
            }
        }
    }

    DisposableEffect(Unit) {
        onDispose {
            isPlaying = false
            satTextureBitmap?.recycle()
            satTextureBitmap = null
            if (liveServoEnabled && !telemetry.fc.armed) {
                apiClient.centerServos { _, _ -> }
            }
        }
    }

    Row(modifier = Modifier.fillMaxSize(), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        // Left: Interactive 3D Viewport with Sky, Wind, Dual-Cam FOVs, Virtual Target & Teardrop Path
        Surface(
            color = Color.Transparent,
            shape = RoundedCornerShape(12.dp),
            border = GlassCardBorder,
            modifier = Modifier
                .weight(1.42f)
                .fillMaxHeight()
                .clip(RoundedCornerShape(12.dp))
                .clipToBounds()
        ) {
            Box(modifier = Modifier.fillMaxSize()) {
                AnimatedSkyBackdrop(
                    weather = weather,
                    enabled = skyThemeEnabled,
                    modifier = Modifier.fillMaxSize()
                )

                if (simWaypoints.size < 2) {
                    Column(
                        modifier = Modifier
                            .align(Alignment.Center)
                            .background(Color(0xB80A1829), RoundedCornerShape(12.dp))
                            .padding(16.dp),
                        horizontalAlignment = Alignment.CenterHorizontally,
                        verticalArrangement = Arrangement.spacedBy(8.dp)
                    ) {
                        Icon(Icons.Default.Flight, contentDescription = null, tint = Color(0xFF4FC3F7), modifier = Modifier.size(36.dp))
                        Text(
                            "Mark at least 2 waypoints on the Map tab to simulate flight & virtual target detection.",
                            color = Color.White,
                            fontSize = 13.sp
                        )
                        Button(onClick = onLoadDemoWaypoints) {
                            Text("Load 4-Point Demo Route")
                        }
                    }
                } else {
                    Canvas(
                        modifier = Modifier
                            .fillMaxSize()
                            .pointerInput(camMode) {
                                detectDragGestures { change, dragAmount ->
                                    change.consume()
                                    orbitYawDeg = (orbitYawDeg + dragAmount.x * 0.35f) % 360f
                                    orbitPitchDeg = (orbitPitchDeg + dragAmount.y * 0.25f).coerceIn(8f, 82f)
                                    if (camMode == SimCamMode.CHASE) {
                                        camMode = SimCamMode.ORBIT
                                    }
                                }
                            }
                    ) {
                        drawSim3DScene(
                            frameType = frameType,
                            wps = simWaypoints,
                            grid = terrainGrid,
                            satBitmap = if (showSatTexture) satTextureBitmap else null,
                            satPaint = if (showSatTexture) satPaint else null,
                            showGridLines = showDemGrid,
                            showWindVectors = showWindVectors,
                            showCameraFov = showCameraFov,
                            virtualTarget = virtualTarget,
                            simS2CamMode = simS2CamMode,
                            approachConfig = approachConfig,
                            testedAirframe = if (useTestedCadModel) testedAirframe else null,
                            weather = weather,
                            reliefScale = demReliefScale,
                            flight = flight,
                            showWingFlaps = wingFlapsEnabled,
                            flapDeployPct = if (wingFlapsEnabled) max(flapDeployPct, liveAutoFlapPct) else 0f,
                            showTailXRay = showTailXRay,
                            s2LoiterMode = s2LoiterMode,
                            customLoiterOffsets = customLoiterOffsets,
                            selectedLoiterPtIdx = selectedLoiterPtIdx,
                            camMode = camMode,
                            orbitYawDeg = orbitYawDeg,
                            orbitPitchDeg = orbitPitchDeg,
                            orbitDistScale = orbitDistScale
                        )
                    }

                    // Top-Left Camera Mode Bar
                    Surface(
                        color = Color(0xCC0A1828),
                        shape = RoundedCornerShape(10.dp),
                        border = GlassCardBorder,
                        modifier = Modifier.align(Alignment.TopStart).padding(6.dp)
                    ) {
                        Row(
                            modifier = Modifier.padding(horizontal = 6.dp, vertical = 3.dp),
                            horizontalArrangement = Arrangement.spacedBy(4.dp),
                            verticalAlignment = Alignment.CenterVertically
                        ) {
                            SimCamMode.entries.forEach { mode ->
                                FilterChip(
                                    selected = camMode == mode,
                                    onClick = { camMode = mode },
                                    label = { Text(mode.label, fontSize = 10.sp) },
                                    modifier = Modifier.height(26.dp)
                                )
                            }
                            if (camMode != SimCamMode.CHASE) {
                                IconButton(
                                    onClick = { orbitDistScale = (orbitDistScale * 0.82f).coerceIn(0.35f, 2.5f) },
                                    modifier = Modifier.size(26.dp)
                                ) {
                                    Icon(Icons.Default.ZoomIn, contentDescription = "Zoom in", modifier = Modifier.size(16.dp))
                                }
                                IconButton(
                                    onClick = { orbitDistScale = (orbitDistScale * 1.22f).coerceIn(0.35f, 2.5f) },
                                    modifier = Modifier.size(26.dp)
                                ) {
                                    Icon(Icons.Default.ZoomOut, contentDescription = "Zoom out", modifier = Modifier.size(16.dp))
                                }
                            }
                        }
                    }

                    // Top-Right Overlay Toggles + Compact Attitude HUD
                    Column(
                        horizontalAlignment = Alignment.End,
                        verticalArrangement = Arrangement.spacedBy(4.dp),
                        modifier = Modifier.align(Alignment.TopEnd).padding(6.dp)
                    ) {
                        Surface(
                            color = Color(0xCC0A1828),
                            shape = RoundedCornerShape(10.dp),
                            border = GlassCardBorder
                        ) {
                            Row(
                                modifier = Modifier.padding(horizontal = 6.dp, vertical = 3.dp),
                                horizontalArrangement = Arrangement.spacedBy(4.dp),
                                verticalAlignment = Alignment.CenterVertically
                            ) {
                                if (testedAirframe != null) {
                                    FilterChip(
                                        selected = useTestedCadModel,
                                        onClick = { useTestedCadModel = !useTestedCadModel },
                                        label = { Text("CAD", fontSize = 10.sp) },
                                        modifier = Modifier.height(24.dp)
                                    )
                                    if (testedAirframe.tailMechanismRig != null) {
                                        FilterChip(
                                            selected = showTailXRay,
                                            onClick = { showTailXRay = !showTailXRay },
                                            label = { Text("Tail", fontSize = 10.sp) },
                                            modifier = Modifier.height(24.dp)
                                        )
                                    }
                                }
                                FilterChip(
                                    selected = showCameraFov,
                                    onClick = { showCameraFov = !showCameraFov },
                                    label = { Text("FOV", fontSize = 10.sp) },
                                    modifier = Modifier.height(24.dp)
                                )
                                FilterChip(
                                    selected = showWindVectors,
                                    onClick = { showWindVectors = !showWindVectors },
                                    label = { Text("Wind", fontSize = 10.sp) },
                                    modifier = Modifier.height(24.dp)
                                )
                                FilterChip(
                                    selected = showSatTexture && satTextureBitmap != null,
                                    enabled = satTextureBitmap != null,
                                    onClick = { showSatTexture = !showSatTexture },
                                    label = { Text("Sat", fontSize = 10.sp) },
                                    modifier = Modifier.height(24.dp)
                                )
                                FilterChip(
                                    selected = showDemGrid,
                                    onClick = { showDemGrid = !showDemGrid },
                                    label = { Text("Grid", fontSize = 10.sp) },
                                    modifier = Modifier.height(24.dp)
                                )
                            }
                        }

                        Surface(
                            color = Color(0xCC0A1828),
                            shape = RoundedCornerShape(8.dp),
                            border = GlassCardBorder
                        ) {
                            val hdgDeg = ((Math.toDegrees(flight.headingRad.toDouble()) + 360.0) % 360.0)
                            val trkDeg = ((Math.toDegrees(flight.trackRad.toDouble()) + 360.0) % 360.0)
                            Column(
                                modifier = Modifier.padding(horizontal = 8.dp, vertical = 4.dp),
                                horizontalAlignment = Alignment.End
                            ) {
                                Text(
                                    text = "ROLL ${Math.toDegrees(flight.rollRad.toDouble()).roundToInt()}° | " +
                                        "PITCH ${Math.toDegrees(flight.pitchRad.toDouble()).roundToInt()}° | " +
                                        "HDG ${fmt(hdgDeg, 1)}° (Trk ${fmt(trkDeg, 0)}°)",
                                    color = Color(0xFFE1F5FE),
                                    fontSize = 10.sp,
                                    fontWeight = FontWeight.SemiBold
                                )
                                Text(
                                    text = "AIR ${fmt(flight.airspeedMs.toDouble(), 1)} m/s | " +
                                        "GND ${fmt(flight.groundSpeedMs.toDouble(), 1)} m/s | " +
                                        "TURB ${weather.turbulenceLevel}",
                                    color = Color(0xFF80DEEA),
                                    fontSize = 10.sp
                                )
                                if (testedAirframe != null) {
                                    val envColor = when {
                                        flight.isStallWarning || flight.isOverGWarning -> Color(0xFFFF5252)
                                        flight.liveStructuralSf < 1.5f -> Color(0xFFFFCA28)
                                        else -> Color(0xFF69F0AE)
                                    }
                                    val alertTag = when {
                                        flight.isStallWarning -> "STALL! "
                                        flight.isOverGWarning -> "OVER-G! "
                                        flight.isPreBankingTurn -> if (flight.preBankSign >= 0) "PRE-BANK R (LEAD ${flight.activeLeadDistM.roundToInt()}m) | " else "PRE-BANK L (LEAD ${flight.activeLeadDistM.roundToInt()}m) | "
                                        else -> ""
                                    }
                                    val thrTag = if (flight.motorCutActive) "CUT" else "${flight.liveThrottlePct}%"
                                    Text(
                                        text = "${alertTag}THR $thrTag (T/W ${fmt(testedAirframe.thrustToWeight, 2)}) | " +
                                            "LOAD ${fmt(flight.liveLoadG.toDouble(), 1)}G | VSTALL ${fmt(testedAirframe.stallSpeedMs, 1)} | ${flight.livePowerW.roundToInt()}W",
                                        color = envColor,
                                        fontSize = 10.sp,
                                        fontWeight = FontWeight.Bold
                                    )
                                }
                                val battHudColor = when {
                                    simBatteryState.lowBattRtl || copilotState.watchdogTripped -> Color(0xFFFF5252)
                                    simBatteryState.socPct < 35.0 -> Color(0xFFFFCA28)
                                    else -> Color(0xFF69F0AE)
                                }
                                Text(
                                    text = "BATT ${fmt(simBatteryState.estRemainingMin, 1)}m (${simBatteryState.socPct.roundToInt()}% • ${fmt(simBatteryState.vbat, 1)}V ${fmt(simBatteryState.amps, 1)}A) | " +
                                        "FC ${copilotState.fcMode.name} SRC${copilotState.ekfSource.id}",
                                    color = battHudColor,
                                    fontSize = 10.sp,
                                    fontWeight = FontWeight.Bold
                                )
                            }
                        }
                    }

                    // Bottom-Right Live Flight Test / S1-S2 State Badge
                    val hasS2Wp = simWaypoints.any { it.action == "STAGE2_HANDOFF" }
                    if (virtualTarget.enabled || hasS2Wp || flight.stallActive || flight.flightTestFailed || flight.detectStage == SimDetectStage.STALL_CRASH) {
                        val badgeColor = when {
                            flight.detectStage == SimDetectStage.STALL_CRASH || flight.flightTestFailed -> Color(0xF0B71C1C)
                            flight.stallActive -> Color(0xF0D32F2F)
                            flight.detectStage == SimDetectStage.STAGE1_NAV -> Color(0xD4102840)
                            flight.detectStage == SimDetectStage.S2_INBOUND_SCAN -> Color(0xE600695C)
                            flight.detectStage == SimDetectStage.NET_CAPTURED -> Color(0xEB2E7D32)
                            flight.detectStage == SimDetectStage.GO_AROUND -> Color(0xEBAD1457)
                            flight.detectStage == SimDetectStage.S2_TIMEOUT_RTL -> Color(0xEB455A64)
                            flight.detectStage == SimDetectStage.STAGE2_FRONT -> if (flight.motorCutActive) Color(0xEBC62828) else Color(0xE6BF360C)
                            flight.detectStage == SimDetectStage.DOWN_REAPPROACH -> Color(0xE67B1FA2)
                            flight.detectStage == SimDetectStage.STAGE2_COAST -> Color(0xE6E65100)
                            else -> Color(0xD4004D40)
                        }
                        val titleLine = when {
                            flight.detectStage == SimDetectStage.STALL_CRASH -> "FLIGHT TEST FAILED • STALL CRASH"
                            flight.stallActive -> "STALL BREAK • WING DROP / NOSE DOWN"
                            flight.detectStage == SimDetectStage.NET_CAPTURED && flight.flightTestFailed -> "FLIGHT TEST FAILED • NET CAPTURE"
                            flight.detectStage == SimDetectStage.STAGE1_NAV -> {
                                val distTxt = if (flight.distToS2HandoffM >= 0f) "${flight.distToS2HandoffM.roundToInt()}m to S2" else "No S2 WP"
                                "STAGE1_NAV • $distTxt"
                            }
                            flight.detectStage == SimDetectStage.S2_INBOUND_SCAN -> {
                                val distTxt = if (flight.distToS2HandoffM >= 0f) "${flight.distToS2HandoffM.roundToInt()}m to Net WP" else "Scanning"
                                "S2 INBOUND SCAN • $distTxt"
                            }
                            flight.detectStage == SimDetectStage.DUAL_SCAN -> {
                                val timerTxt = if (approachConfig.searchTimeoutSec > 0) {
                                    "${flight.s2LoiterElapsedSec.roundToInt()}/${approachConfig.searchTimeoutSec}s"
                                } else {
                                    "${flight.s2LoiterElapsedSec.roundToInt()}s"
                                }
                                val legTxt = if (flight.s2SnakeWaypoints.isNotEmpty()) " [P${flight.s2SnakeWpIdx + 1}/${flight.s2SnakeWaypoints.size}]" else ""
                                val modeName = if (s2LoiterMode == S2LoiterMode.CUSTOM) "CUSTOM LOITER" else "SNAKE SEARCH"
                                "S2 $modeName$legTxt • $timerTxt"
                            }
                            flight.detectStage == SimDetectStage.S2_TIMEOUT_RTL -> "S2 TIMEOUT • RETURNING HOME"
                            flight.detectStage == SimDetectStage.DOWN_REAPPROACH -> "DOWN_REAPPROACH [${flight.reapproachPhase}] • ${flight.distToVirtualTargetM.roundToInt()}m"
                            flight.detectStage == SimDetectStage.NET_CAPTURED -> "NET_CAPTURED @ ${fmt(flight.captureAglM.toDouble(), 1)}m"
                            else -> {
                                val cutTxt = if (flight.motorCutActive) " [MOTOR CUT]" else ""
                                val tgtTxt = if (virtualTarget.enabled) " • ${flight.distToVirtualTargetM.roundToInt()}m" else " • Scanning"
                                "${flight.detectStage.label}$cutTxt$tgtTxt"
                            }
                        }
                        Surface(
                            color = badgeColor,
                            shape = RoundedCornerShape(10.dp),
                            border = GlassCardBorder,
                            modifier = Modifier.align(Alignment.BottomEnd).padding(6.dp)
                        ) {
                            Column(
                                modifier = Modifier.padding(horizontal = 8.dp, vertical = 5.dp),
                                horizontalAlignment = Alignment.End
                            ) {
                                Text(
                                    text = titleLine,
                                    color = Color.White,
                                    fontSize = 10.sp,
                                    fontWeight = FontWeight.Bold
                                )
                                val subLine = when {
                                    flight.detectStage == SimDetectStage.STALL_CRASH ->
                                        flight.flightTestFailureReason.ifEmpty { "Airframe stalled and impacted terrain" }
                                    flight.stallActive ->
                                        "Loss of roll control! Increase airspeed or scale up wing area"
                                    flight.detectStage == SimDetectStage.NET_CAPTURED && flight.flightTestFailed ->
                                        flight.flightTestFailureReason.ifEmpty { flight.netImpactVerdict }
                                    flight.detectStage == SimDetectStage.STAGE1_NAV ->
                                        "Front & Down S2: STANDBY (Arms right after last NAV WP)"
                                    flight.detectStage == SimDetectStage.S2_INBOUND_SCAN ->
                                        "Scanning straight into S2 WP @ ${approachConfig.handoffAltM}m (probable net)"
                                    flight.detectStage == SimDetectStage.DUAL_SCAN ->
                                        if (s2LoiterMode == S2LoiterMode.CUSTOM) "Following Custom Loiter Points around S2 @ ${approachConfig.handoffAltM}m" else "Auto Snake Search around S2 (R=${approachConfig.loiterRadiusM}m @ ${approachConfig.handoffAltM}m)"
                                    flight.detectStage == SimDetectStage.S2_TIMEOUT_RTL ->
                                        "No target spotted in ${approachConfig.searchTimeoutSec}s • Flying to WP0"
                                    flight.detectStage == SimDetectStage.NET_CAPTURED ->
                                        if (flight.netImpactVerdict.isNotEmpty()) "Net Impact: ${flight.netImpactVerdict}" else "Net Recovery Complete • Motor Cut 0% THR"
                                    flight.motorCutActive ->
                                        "MOTOR CUT ACTIVE (0% THR) • Gliding to ${fmt(approachConfig.captureAltM, 1)}m Net"
                                    else ->
                                        "Mode: ${approachConfig.approachMode.shortLabel} • Down S2: ${if (flight.downS2Paused) "PAUSED" else "SCAN"} • Err ${flight.detectSteerBearingErrDeg.roundToInt()}°"
                                }
                                Text(
                                    text = subLine,
                                    color = Color(0xFFE1F5FE),
                                    fontSize = 9.sp
                                )
                            }
                        }
                    }

                    // Bottom-Left Flight Track Weather & Crab Pill
                    val baseElev = terrainGrid?.baseElevationM ?: 0f
                    val targetWp = simWaypoints.getOrNull(flight.targetWpIdx)
                    val crabSign = if (flight.crabDeg >= 0f) "+" else ""
                    Surface(
                        color = Color(0xD40A1828),
                        shape = RoundedCornerShape(10.dp),
                        border = GlassCardBorder,
                        modifier = Modifier.align(Alignment.BottomStart).padding(6.dp)
                    ) {
                        Column(modifier = Modifier.padding(horizontal = 8.dp, vertical = 5.dp)) {
                            Text(
                                text = "TRACK WEATHER • ${if (weatherAutoAdjust) "Auto-Crab $crabSign${fmt(flight.crabDeg.toDouble(), 1)}°" else "Auto-Adjust OFF"}",
                                color = if (weatherAutoAdjust) Color(0xFF4FC3F7) else Color(0xFFFFAB40),
                                fontSize = 10.sp,
                                fontWeight = FontWeight.Bold
                            )
                            Text(
                                text = "X-Wind ${abs(flight.crosswindKmh).roundToInt()} km/h • " +
                                    "ALT ${(flight.pos.y + baseElev).roundToInt()}m • WP${targetWp?.seq ?: 0} (${flight.distToTargetM.roundToInt()}m)",
                                color = Color(0xFFE0F2F1),
                                fontSize = 10.sp
                            )
                        }
                    }
                }
            }
        }

        // Right: Glass Control Panel with 3 Tabs (Weather | Detect | Servos)
        Card(
            colors = glassCardColors(),
            border = GlassCardBorder,
            modifier = Modifier.weight(1f).fillMaxHeight()
        ) {
            Column(
                modifier = Modifier
                    .fillMaxSize()
                    .padding(8.dp),
                verticalArrangement = Arrangement.spacedBy(5.dp)
            ) {
                // Playback + Section Switcher
                Row(
                    verticalAlignment = Alignment.CenterVertically,
                    horizontalArrangement = Arrangement.spacedBy(3.dp)
                ) {
                    Button(
                        onClick = {
                            if (simWaypoints.size >= 2) {
                                if (!isPlaying && (flight.detectStage == SimDetectStage.STALL_CRASH || flight.detectStage == SimDetectStage.NET_CAPTURED)) {
                                    resetFlightToStart(simWaypoints)
                                }
                                isPlaying = !isPlaying
                                onStatus(if (isPlaying) "3D Simulation running (${frameType.displayName})" else "3D Simulation paused")
                            }
                        },
                        enabled = simWaypoints.size >= 2,
                        modifier = Modifier.height(32.dp),
                        contentPadding = PaddingValues(horizontal = 8.dp, vertical = 2.dp)
                    ) {
                        Icon(
                            if (isPlaying) Icons.Default.Pause else Icons.Default.PlayArrow,
                            contentDescription = null,
                            modifier = Modifier.size(16.dp)
                        )
                        Spacer(Modifier.width(2.dp))
                        Text(if (isPlaying) "Pause" else "Fly", fontSize = 11.sp)
                    }
                    OutlinedButton(
                        onClick = {
                            isPlaying = false
                            resetFlightToStart(simWaypoints)
                            onStatus("3D Simulation reset to WP0")
                        },
                        enabled = simWaypoints.isNotEmpty(),
                        modifier = Modifier.height(32.dp),
                        contentPadding = PaddingValues(horizontal = 6.dp, vertical = 2.dp)
                    ) {
                        Icon(Icons.Default.Replay, contentDescription = "Reset", modifier = Modifier.size(15.dp))
                    }
                    Spacer(Modifier.weight(1f))
                    FilterChip(
                        selected = rightPanelTab == 0,
                        onClick = { rightPanelTab = 0 },
                        label = { Text("Wx", fontSize = 9.sp) },
                        modifier = Modifier.height(28.dp)
                    )
                    FilterChip(
                        selected = rightPanelTab == 1,
                        onClick = { rightPanelTab = 1 },
                        label = { Text("Det", fontSize = 9.sp) },
                        modifier = Modifier.height(28.dp)
                    )
                    FilterChip(
                        selected = rightPanelTab == 2,
                        onClick = { rightPanelTab = 2 },
                        label = { Text("Srv", fontSize = 9.sp) },
                        modifier = Modifier.height(28.dp)
                    )
                    FilterChip(
                        selected = rightPanelTab == 3,
                        onClick = { rightPanelTab = 3 },
                        label = { Text("Copilot", fontSize = 9.sp) },
                        modifier = Modifier.height(28.dp)
                    )
                }

                HorizontalDivider(color = Color(0x3381D4FA))

                when (rightPanelTab) {
                    0 -> {
                        // Weather Impact & Computer Adjustments View
                        Column(
                            modifier = Modifier
                                .weight(1f)
                                .verticalScroll(rememberScrollState()),
                            verticalArrangement = Arrangement.spacedBy(6.dp)
                        ) {
                            val hazardColor = when (weatherAdjustments.hazard_index) {
                                "EXTREME" -> Color(0xFFEF5350)
                                "HIGH" -> Color(0xFFFFA726)
                                "MODERATE" -> Color(0xFFFFEE58)
                                else -> Color(0xFF66BB6A)
                            }

                            Surface(
                                color = Color(0x66122942),
                                shape = RoundedCornerShape(8.dp),
                                border = GlassCardBorder,
                                modifier = Modifier.fillMaxWidth()
                            ) {
                                Column(modifier = Modifier.padding(8.dp), verticalArrangement = Arrangement.spacedBy(2.dp)) {
                                    Row(verticalAlignment = Alignment.CenterVertically) {
                                        Text("EXPECTED WEATHER AT TRACK", fontWeight = FontWeight.Bold, fontSize = 11.sp, color = Color(0xFF81D4FA))
                                        Spacer(Modifier.weight(1f))
                                        Text(weather.source, fontSize = 9.sp, color = MaterialTheme.colorScheme.onSurfaceVariant)
                                    }
                                    Text(
                                        "Wind: ${fmt(weather.windSpeedKmh, 1)} km/h from ${weather.windFromDeg.roundToInt()}° ${compassDir(weather.windFromDeg)}  •  Gusts ${fmt(weather.windGustKmh, 0)} km/h",
                                        fontSize = 11.sp
                                    )
                                    Text(
                                        "Sky: ${weatherCodeSummary(weather.weatherCode)} (${weather.cloudCoverPct}%)  •  Turb: ${weather.turbulenceLevel}",
                                        fontSize = 11.sp
                                    )
                                    val daSign = if (weatherAdjustments.density_alt_delta_m >= 0) "+" else ""
                                    Text(
                                        "Temp: ${fmt(weather.tempC, 1)}°C  •  ${fmt(weather.pressureHpa, 0)} hPa  •  Density Alt $daSign${weatherAdjustments.density_alt_delta_m}m",
                                        fontSize = 11.sp
                                    )
                                    Text(
                                        "Hazard Index: ${weatherAdjustments.hazard_index} (Limit < ${weatherAdjustments.gust_failsafe_limit_kmh.roundToInt()} km/h)",
                                        fontSize = 11.sp,
                                        fontWeight = FontWeight.Bold,
                                        color = hazardColor
                                    )
                                }
                            }

                            Surface(
                                color = Color(0x66122942),
                                shape = RoundedCornerShape(8.dp),
                                border = GlassCardBorder,
                                modifier = Modifier.fillMaxWidth()
                            ) {
                                Column(modifier = Modifier.padding(8.dp), verticalArrangement = Arrangement.spacedBy(2.dp)) {
                                    Row(verticalAlignment = Alignment.CenterVertically) {
                                        Text(
                                            text = if (weatherAutoAdjust) "COMPUTER AUTO-ADJUSTMENTS (ACTIVE)" else "COMPUTER AUTO-ADJUSTMENTS (OFF)",
                                            fontWeight = FontWeight.Bold,
                                            fontSize = 11.sp,
                                            color = if (weatherAutoAdjust) Color(0xFF80DEEA) else Color(0xFFFFAB40),
                                            modifier = Modifier.weight(1f)
                                        )
                                        Switch(
                                            checked = weatherAutoAdjust,
                                            onCheckedChange = onWeatherAutoAdjustChange
                                        )
                                    }
                                    val crabStr = if (weatherAdjustments.recommended_crab_deg >= 0) "+${fmt(weatherAdjustments.recommended_crab_deg, 1)}°" else "${fmt(weatherAdjustments.recommended_crab_deg, 1)}°"
                                    val steerHdg = ((weatherAdjustments.track_heading_deg + weatherAdjustments.recommended_crab_deg + 360.0) % 360.0)
                                    Text("• Crosswind Crab: $crabStr (Steer ${fmt(steerHdg, 1)}° for Track ${fmt(weatherAdjustments.track_heading_deg, 0)}°)", fontSize = 10.sp)
                                    Text("• Airspeed Target: ${fmt(weatherAdjustments.target_airspeed_ms, 1)} m/s (+${fmt(weatherAdjustments.gust_margin_ms, 1)} m/s gust margin)", fontSize = 10.sp)
                                    Text("• Autopilot Gain: ${weatherAdjustments.autopilot_gain_mode} (Roll/Pitch Damping)", fontSize = 10.sp)
                                    Text("• Motor Power Comp: +${fmt(weatherAdjustments.motor_power_comp_pct, 1)}% (Density Alt + Headwind)", fontSize = 10.sp)
                                    Text(
                                        "• Failsafe Rule: ${weatherAdjustments.failsafe_action} (Gusts ${fmt(weather.windGustKmh, 0)} / ${weatherAdjustments.gust_failsafe_limit_kmh.roundToInt()} km/h)",
                                        fontSize = 10.sp,
                                        color = if (weatherAdjustments.failsafe_action == "ABORT_OR_RTL") Color(0xFFEF5350) else Color(0xFF81C784)
                                    )
                                }
                            }

                            Row(horizontalArrangement = Arrangement.spacedBy(4.dp), modifier = Modifier.fillMaxWidth()) {
                                Button(
                                    onClick = onPushWeatherToComputer,
                                    modifier = Modifier.weight(1f).height(34.dp),
                                    contentPadding = PaddingValues(horizontal = 6.dp, vertical = 2.dp)
                                ) {
                                    Text("Apply to Computer", fontSize = 10.sp, maxLines = 1)
                                }
                                OutlinedButton(
                                    onClick = onOpenWeatherOverride,
                                    modifier = Modifier.weight(1f).height(34.dp),
                                    contentPadding = PaddingValues(horizontal = 6.dp, vertical = 2.dp)
                                ) {
                                    Text("Manual Override", fontSize = 10.sp, maxLines = 1)
                                }
                            }
                            OutlinedButton(
                                onClick = onRefreshWeather,
                                modifier = Modifier.fillMaxWidth().height(32.dp),
                                contentPadding = PaddingValues(horizontal = 8.dp, vertical = 2.dp)
                            ) {
                                Icon(Icons.Default.CloudSync, contentDescription = null, modifier = Modifier.size(15.dp))
                                Spacer(Modifier.width(4.dp))
                                Text("Fetch Live Track Forecast (Open-Meteo 80m)", fontSize = 10.sp, maxLines = 1)
                            }
                        }
                    }

                    1 -> {
                        // Virtual Target Detection & Dual-Camera Steering Tab
                        Column(
                            modifier = Modifier
                                .weight(1f)
                                .verticalScroll(rememberScrollState()),
                            verticalArrangement = Arrangement.spacedBy(6.dp)
                        ) {
                            Surface(
                                color = Color(0x66122942),
                                shape = RoundedCornerShape(8.dp),
                                border = GlassCardBorder,
                                modifier = Modifier.fillMaxWidth()
                            ) {
                                Column(modifier = Modifier.padding(8.dp), verticalArrangement = Arrangement.spacedBy(3.dp)) {
                                    Row(verticalAlignment = Alignment.CenterVertically) {
                                        Text("DUAL-CAM S2 STATE MACHINE", fontWeight = FontWeight.Bold, fontSize = 11.sp, color = Color(0xFF81D4FA))
                                        Spacer(Modifier.weight(1f))
                                        val stColor = when (flight.detectStage) {
                                            SimDetectStage.STAGE1_NAV -> Color(0xFF90CAF9)
                                            SimDetectStage.S2_INBOUND_SCAN -> Color(0xFF26A69A)
                                            SimDetectStage.NET_CAPTURED -> Color(0xFF66BB6A)
                                            SimDetectStage.GO_AROUND -> Color(0xFFFF80AB)
                                            SimDetectStage.STAGE2_FRONT -> Color(0xFFFF7043)
                                            SimDetectStage.DOWN_REAPPROACH -> Color(0xFFCE93D8)
                                            SimDetectStage.STAGE2_COAST -> Color(0xFFFFB74D)
                                            SimDetectStage.STALL_CRASH -> Color(0xFFFF5252)
                                            SimDetectStage.S2_TIMEOUT_RTL -> Color(0xFFB0BEC5)
                                            SimDetectStage.DUAL_SCAN -> Color(0xFF80DEEA)
                                        }
                                        Text(flight.detectStage.label, fontSize = 10.sp, fontWeight = FontWeight.Bold, color = stColor)
                                    }
                                    val downS2StatusTxt = when {
                                        !flight.s2HandoffReached -> "STANDBY (S1 ORB only — unlocks after S2 Handoff)"
                                        flight.downS2Paused -> "PAUSED (100% Front)"
                                        else -> "ACTIVE (Interleaved)"
                                    }
                                    Text(
                                        "Downward OV9281 S2: $downS2StatusTxt",
                                        fontSize = 10.sp,
                                        color = if (!flight.s2HandoffReached) Color(0xFF90CAF9) else if (flight.downS2Paused) Color(0xFFFFB74D) else Color(0xFF81C784)
                                    )
                                    val frontCamStatus = when {
                                        !flight.s2HandoffReached -> "STANDBY (After S2)"
                                        flight.frontSeesTarget -> "TARGET IN CONE"
                                        else -> "Scanning"
                                    }
                                    val downCamStatus = when {
                                        !flight.s2HandoffReached -> "S1 ORB Only"
                                        flight.downSeesTarget -> "SPOTTED UNDER WING"
                                        flight.downS2Paused -> "Idle/Open"
                                        else -> "Scanning"
                                    }
                                    Text(
                                        "Front Cam: $frontCamStatus  •  Down Cam: $downCamStatus",
                                        fontSize = 10.sp
                                    )
                                    val steerText = when (flight.detectStage) {
                                        SimDetectStage.STAGE1_NAV -> "STAGE 1 NAV (WP${simWaypoints.getOrNull(flight.targetWpIdx)?.seq ?: 0}) • S2 arms after last NAV WP"
                                        SimDetectStage.S2_INBOUND_SCAN -> "S2 INBOUND SCAN → Probable Net at WP${simWaypoints.firstOrNull { it.action == "STAGE2_HANDOFF" }?.seq ?: 0}"
                                        SimDetectStage.NET_CAPTURED -> "Captured in Net @ ${fmt(flight.captureAglM.toDouble(), 1)}m AGL (Motor Cut)"
                                        SimDetectStage.GO_AROUND -> "GO-AROUND: Climbing back to ${approachConfig.handoffAltM}m search alt"
                                        SimDetectStage.STAGE2_FRONT -> if (flight.motorCutActive) {
                                            "MOTOR CUT (0% THR) • Final Glide to ${fmt(approachConfig.captureAltM, 1)}m Net"
                                        } else {
                                            "FRONT LOCK (${approachConfig.approachMode.label}) • Err ${flight.detectSteerBearingErrDeg.roundToInt()}°"
                                        }
                                        SimDetectStage.DOWN_REAPPROACH -> "TEARDROP RE-APPROACH (${flight.reapproachPhase} @ ${approachConfig.handoffAltM}m)"
                                        SimDetectStage.STAGE2_COAST -> "GRACE COAST (Hold Heading 1.5s)"
                                        SimDetectStage.STALL_CRASH -> "FLIGHT TEST FAILED: ${flight.flightTestFailureReason}"
                                        SimDetectStage.S2_TIMEOUT_RTL -> "TIMEOUT RTL: Returning Home to WP0"
                                        SimDetectStage.DUAL_SCAN -> "SNAKE SEARCH (${flight.s2SnakeWpIdx + 1}/${flight.s2SnakeWaypoints.size.coerceAtLeast(1)} • ${flight.s2LoiterElapsedSec.roundToInt()}s)"
                                    }
                                    Text(steerText, fontSize = 10.sp, fontWeight = FontWeight.SemiBold, color = Color(0xFFE1F5FE))
                                }
                            }

                            // S2 Handoff Gate Quick Actions & Virtual Target Scenarios
                            Text("S2 Handoff & Virtual Net Targets", fontWeight = FontWeight.Bold, fontSize = 11.sp)
                            Row(horizontalArrangement = Arrangement.spacedBy(4.dp), modifier = Modifier.fillMaxWidth()) {
                                Button(
                                    onClick = { spawnNetAtS2Wp(lateralOffsetM = 0f, alongOffsetM = 0f, labelPrefix = "Net @ S2 WP") },
                                    enabled = simWaypoints.size >= 2,
                                    colors = ButtonDefaults.buttonColors(containerColor = Color(0xFF00838F), contentColor = Color.White),
                                    modifier = Modifier.weight(1f).height(34.dp),
                                    contentPadding = PaddingValues(horizontal = 4.dp, vertical = 2.dp)
                                ) {
                                    Text("Net at S2 WP", fontSize = 10.sp, maxLines = 1)
                                }
                                OutlinedButton(
                                    onClick = { jumpToS2Handoff() },
                                    enabled = simWaypoints.size >= 2,
                                    modifier = Modifier.weight(1f).height(34.dp),
                                    contentPadding = PaddingValues(horizontal = 4.dp, vertical = 2.dp)
                                ) {
                                    Text("Jump to S2", fontSize = 10.sp, maxLines = 1)
                                }
                            }

                            Row(horizontalArrangement = Arrangement.spacedBy(4.dp), modifier = Modifier.fillMaxWidth()) {
                                Button(
                                    onClick = { spawnVirtualTargetRelative(aheadM = 175f, rightM = 22f, presetLabel = "Front Ahead") },
                                    enabled = simWaypoints.size >= 2,
                                    modifier = Modifier.weight(1f).height(34.dp),
                                    contentPadding = PaddingValues(horizontal = 4.dp, vertical = 2.dp)
                                ) {
                                    Text("Front Ahead", fontSize = 10.sp, maxLines = 1)
                                }
                                Button(
                                    onClick = { spawnVirtualTargetRelative(aheadM = 6f, rightM = 8f, presetLabel = "Under Wing") },
                                    enabled = simWaypoints.size >= 2,
                                    colors = ButtonDefaults.buttonColors(containerColor = Color(0xFF7B1FA2), contentColor = Color.White),
                                    modifier = Modifier.weight(1f).height(34.dp),
                                    contentPadding = PaddingValues(horizontal = 4.dp, vertical = 2.dp)
                                ) {
                                    Text("Under Wing", fontSize = 10.sp, maxLines = 1)
                                }
                            }

                            Row(horizontalArrangement = Arrangement.spacedBy(4.dp), modifier = Modifier.fillMaxWidth()) {
                                OutlinedButton(
                                    onClick = { spawnNetAtS2Wp(lateralOffsetM = 58f, alongOffsetM = 20f, labelPrefix = "Offset Net WP") },
                                    enabled = simWaypoints.size >= 2,
                                    modifier = Modifier.weight(1f).height(32.dp),
                                    contentPadding = PaddingValues(horizontal = 4.dp, vertical = 2.dp)
                                ) {
                                    Text("Net Offset", fontSize = 10.sp, maxLines = 1)
                                }
                                OutlinedButton(
                                    onClick = {
                                        if (virtualTarget.enabled) {
                                            virtualTarget = virtualTarget.copy(hideUntilSimTime = flight.simTimeSec + 2.5f)
                                            onStatus("Target hidden for 2.5s — testing STAGE2_COAST -> RESUME_STAGE1")
                                        }
                                    },
                                    enabled = virtualTarget.enabled,
                                    modifier = Modifier.weight(1f).height(32.dp),
                                    contentPadding = PaddingValues(horizontal = 4.dp, vertical = 2.dp)
                                ) {
                                    Text("Drop Lock", fontSize = 10.sp, maxLines = 1)
                                }
                                OutlinedButton(
                                    onClick = {
                                        virtualTarget = VirtualTargetState()
                                        onStatus("Cleared virtual target")
                                    },
                                    enabled = virtualTarget.enabled,
                                    modifier = Modifier.height(32.dp),
                                    contentPadding = PaddingValues(horizontal = 8.dp, vertical = 2.dp)
                                ) {
                                    Text("Clear", fontSize = 10.sp)
                                }
                            }

                            HorizontalDivider(color = Color(0x3381D4FA))

                            // S2 Camera Mode & Teardrop Offset
                            Row(
                                verticalAlignment = Alignment.CenterVertically,
                                horizontalArrangement = Arrangement.spacedBy(4.dp)
                            ) {
                                Text("S2 Mode:", fontSize = 11.sp)
                                SimS2CamMode.entries.forEach { m ->
                                    FilterChip(
                                        selected = simS2CamMode == m,
                                        onClick = { simS2CamMode = m },
                                        label = { Text(m.label, fontSize = 10.sp) },
                                        modifier = Modifier.height(28.dp)
                                    )
                                }
                            }

                            Text("Teardrop Offset: ${reapproachOffsetM.roundToInt()} m  •  S2 Alt: ${approachConfig.handoffAltM} m", style = MaterialTheme.typography.bodySmall)
                            Row(horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                                Slider(
                                    value = reapproachOffsetM,
                                    onValueChange = { reapproachOffsetM = it },
                                    valueRange = 80f..200f,
                                    modifier = Modifier.weight(1f).height(26.dp)
                                )
                                Slider(
                                    value = approachConfig.handoffAltM.toFloat(),
                                    onValueChange = { onApproachConfigChange(approachConfig.copy(handoffAltM = it.roundToInt())) },
                                    valueRange = 15f..100f,
                                    modifier = Modifier.weight(1f).height(26.dp)
                                )
                            }

                            HorizontalDivider(color = Color(0x3381D4FA))

                            // Manual Approach-on-Detection (Net Recovery) Tuning
                            Text("Approach on Detection", fontWeight = FontWeight.Bold, fontSize = 11.sp, color = Color(0xFF81D4FA))
                            Row(horizontalArrangement = Arrangement.spacedBy(4.dp)) {
                                ApproachMode.entries.forEach { m ->
                                    FilterChip(
                                        selected = approachConfig.approachMode == m,
                                        onClick = { onApproachConfigChange(approachConfig.copy(approachMode = m)) },
                                        label = { Text(m.shortLabel, fontSize = 10.sp) },
                                        modifier = Modifier.height(26.dp)
                                    )
                                }
                                Spacer(Modifier.weight(1f))
                                FilledTonalButton(
                                    onClick = {
                                        val cfg = VisionConfig(
                                            stage1 = Stage1Config(),
                                            stage2 = Stage2Config(
                                                cam_mode = simS2CamMode.name,
                                                reapproach_offset_m = reapproachOffsetM.roundToInt(),
                                                handoff_alt_m = approachConfig.handoffAltM,
                                                approach_mode = approachConfig.approachMode.name,
                                                capture_alt_m = approachConfig.captureAltM,
                                                net_angle_deg = approachConfig.netAngleDeg,
                                                glide_slope_deg = approachConfig.glideSlopeDeg,
                                                approach_speed_ms = approachConfig.approachSpeedMs,
                                                motor_cut_dist_m = approachConfig.motorCutDistM,
                                                min_go_around_alt_m = approachConfig.minGoAroundAltM,
                                                s2_loiter_radius_m = approachConfig.loiterRadiusM,
                                                s2_search_timeout_s = approachConfig.searchTimeoutSec
                                            )
                                        )
                                        apiClient.updateVisionConfig(cfg) { ok, body ->
                                            onStatus(if (ok) "Approach config applied to Computer" else "Config err: $body")
                                        }
                                    },
                                    contentPadding = PaddingValues(horizontal = 8.dp, vertical = 0.dp),
                                    modifier = Modifier.height(26.dp)
                                ) {
                                    Text("Apply → PC", fontSize = 9.sp)
                                }
                            }

                            if (approachConfig.approachMode == ApproachMode.NET_CAPTURE) {
                                Row(
                                    verticalAlignment = Alignment.CenterVertically,
                                    horizontalArrangement = Arrangement.spacedBy(4.dp)
                                ) {
                                    Text("Net Tilt:", fontSize = 10.sp)
                                    listOf(Pair(45, "45° Angled"), Pair(90, "90° Vertical")).forEach { (deg, lbl) ->
                                        FilterChip(
                                            selected = approachConfig.netAngleDeg == deg,
                                            onClick = { onApproachConfigChange(approachConfig.copy(netAngleDeg = deg)) },
                                            label = { Text(lbl, fontSize = 10.sp) },
                                            modifier = Modifier.height(26.dp)
                                        )
                                    }
                                }
                                Text(
                                    "Net Alt: ${fmt(approachConfig.captureAltM, 1)}m  •  Glide: ${fmt(approachConfig.glideSlopeDeg, 0)}°  •  Spd: ${fmt(approachConfig.approachSpeedMs, 0)} m/s",
                                    style = MaterialTheme.typography.bodySmall
                                )
                                Row(horizontalArrangement = Arrangement.spacedBy(4.dp)) {
                                    Slider(
                                        value = approachConfig.captureAltM.toFloat(),
                                        onValueChange = {
                                            val snapped = (it * 2f).roundToInt() / 2.0
                                            onApproachConfigChange(approachConfig.copy(captureAltM = snapped))
                                        },
                                        valueRange = 1f..12f,
                                        modifier = Modifier.weight(1f).height(26.dp)
                                    )
                                    Slider(
                                        value = approachConfig.glideSlopeDeg.toFloat(),
                                        onValueChange = { onApproachConfigChange(approachConfig.copy(glideSlopeDeg = it.roundToInt().toDouble())) },
                                        valueRange = 5f..20f,
                                        modifier = Modifier.weight(1f).height(26.dp)
                                    )
                                    Slider(
                                        value = approachConfig.approachSpeedMs.toFloat().coerceIn(10f, 48f),
                                        onValueChange = { onApproachConfigChange(approachConfig.copy(approachSpeedMs = it.roundToInt().toDouble())) },
                                        valueRange = 10f..48f,
                                        modifier = Modifier.weight(1f).height(26.dp)
                                    )
                                }
                                Text(
                                    "Motor Cut Dist: ${if (approachConfig.motorCutDistM == 0) "OFF" else "${approachConfig.motorCutDistM} m"}",
                                    style = MaterialTheme.typography.bodySmall
                                )
                                Slider(
                                    value = approachConfig.motorCutDistM.toFloat(),
                                    onValueChange = { onApproachConfigChange(approachConfig.copy(motorCutDistM = it.roundToInt())) },
                                    valueRange = 0f..35f,
                                    modifier = Modifier.height(26.dp)
                                )
                            }

                            // ===== CUSTOMIZABLE S2 LOITER PATH AROUND S2 WP =====
                            val mapLoiterCount = simWaypoints.count { it.action == "S2_LOITER" }
                            Surface(
                                color = Color(0x550C2B33),
                                shape = RoundedCornerShape(8.dp),
                                border = GlassCardBorder,
                                modifier = Modifier.fillMaxWidth()
                            ) {
                                Column(modifier = Modifier.padding(7.dp), verticalArrangement = Arrangement.spacedBy(4.dp)) {
                                    Row(verticalAlignment = Alignment.CenterVertically, horizontalArrangement = Arrangement.spacedBy(4.dp)) {
                                        Text(
                                            "S2 Loiter Path",
                                            fontWeight = FontWeight.Bold,
                                            fontSize = 11.sp,
                                            color = Color(0xFF69F0AE),
                                            modifier = Modifier.weight(1f)
                                        )
                                        S2LoiterMode.entries.forEach { lm ->
                                            FilterChip(
                                                selected = s2LoiterMode == lm,
                                                onClick = { s2LoiterMode = lm },
                                                label = { Text(lm.label, fontSize = 9.sp, maxLines = 1) },
                                                modifier = Modifier.height(24.dp)
                                            )
                                        }
                                    }

                                    if (s2LoiterMode == S2LoiterMode.CUSTOM) {
                                        val srcNote = when {
                                            customLoiterOffsets.isNotEmpty() -> "Editing ${customLoiterOffsets.size} custom points around S2 WP (or Clear to use Map LOITER pins)"
                                            mapLoiterCount > 0 -> "Using $mapLoiterCount Map S2 LOITER waypoints (tap + Add Pt to override here)"
                                            else -> "No custom points — add points below or place LOITER pins on Map tab"
                                        }
                                        Text(srcNote, fontSize = 9.sp, color = Color(0xFFB0BEC5))

                                        Row(horizontalArrangement = Arrangement.spacedBy(3.dp), modifier = Modifier.fillMaxWidth()) {
                                            FilledTonalButton(
                                                onClick = {
                                                    val idxNext = customLoiterOffsets.size
                                                    val ang = idxNext * (2.0 * PI / 6.0)
                                                    val r = approachConfig.loiterRadiusM.toFloat().coerceIn(45f, 120f)
                                                    val nextPt = CustomLoiterOffset(
                                                        alongM = (cos(ang) * r).roundToInt().toFloat(),
                                                        acrossM = (sin(ang) * r).roundToInt().toFloat(),
                                                        altAglM = approachConfig.handoffAltM.toFloat()
                                                    )
                                                    customLoiterOffsets = customLoiterOffsets + nextPt
                                                    selectedLoiterPtIdx = customLoiterOffsets.lastIndex
                                                    onStatus("Added custom loiter point P${customLoiterOffsets.size} around S2 WP")
                                                },
                                                modifier = Modifier.weight(1.1f).height(26.dp),
                                                contentPadding = PaddingValues(horizontal = 4.dp, vertical = 0.dp)
                                            ) { Text("+ Add Pt", fontSize = 9.sp, maxLines = 1) }

                                            OutlinedButton(
                                                onClick = {
                                                    val r = approachConfig.loiterRadiusM.toFloat().coerceIn(45f, 130f)
                                                    val alt = approachConfig.handoffAltM.toFloat()
                                                    customLoiterOffsets = listOf(
                                                        CustomLoiterOffset(r, -r, alt),
                                                        CustomLoiterOffset(r, r, alt),
                                                        CustomLoiterOffset(-r, r, alt),
                                                        CustomLoiterOffset(-r, -r, alt)
                                                    )
                                                    selectedLoiterPtIdx = 0
                                                    onStatus("Loaded 4-point Box loiter around S2 WP")
                                                },
                                                modifier = Modifier.weight(0.9f).height(26.dp),
                                                contentPadding = PaddingValues(horizontal = 4.dp, vertical = 0.dp)
                                            ) { Text("Box (4)", fontSize = 9.sp, maxLines = 1) }

                                            OutlinedButton(
                                                onClick = {
                                                    val r = approachConfig.loiterRadiusM.toFloat().coerceIn(45f, 130f)
                                                    val alt = approachConfig.handoffAltM.toFloat()
                                                    customLoiterOffsets = listOf(
                                                        CustomLoiterOffset(r, 0f, alt),
                                                        CustomLoiterOffset(r, r * 0.85f, alt),
                                                        CustomLoiterOffset(-r, r * 0.85f, alt),
                                                        CustomLoiterOffset(-r, -r * 0.85f, alt),
                                                        CustomLoiterOffset(r, -r * 0.85f, alt),
                                                        CustomLoiterOffset(-r, 0f, alt)
                                                    )
                                                    selectedLoiterPtIdx = 0
                                                    onStatus("Loaded 6-point editable Snake path around S2 WP")
                                                },
                                                modifier = Modifier.weight(1f).height(26.dp),
                                                contentPadding = PaddingValues(horizontal = 4.dp, vertical = 0.dp)
                                            ) { Text("Snake (6)", fontSize = 9.sp, maxLines = 1) }

                                            OutlinedButton(
                                                onClick = {
                                                    customLoiterOffsets = emptyList()
                                                    selectedLoiterPtIdx = 0
                                                    onStatus(if (mapLoiterCount > 0) "Cleared in-sim points — using $mapLoiterCount Map LOITER pins" else "Cleared custom loiter points")
                                                },
                                                modifier = Modifier.height(26.dp),
                                                contentPadding = PaddingValues(horizontal = 6.dp, vertical = 0.dp)
                                            ) { Text("Clear", fontSize = 9.sp) }
                                        }

                                        if (customLoiterOffsets.isNotEmpty()) {
                                            val safeSel = selectedLoiterPtIdx.coerceIn(0, customLoiterOffsets.lastIndex)
                                            customLoiterOffsets.chunked(5).forEachIndexed { rowIdx, rowPts ->
                                                Row(horizontalArrangement = Arrangement.spacedBy(3.dp), modifier = Modifier.fillMaxWidth()) {
                                                    rowPts.forEachIndexed { colIdx, _ ->
                                                        val pIdx = rowIdx * 5 + colIdx
                                                        FilterChip(
                                                            selected = pIdx == safeSel,
                                                            onClick = { selectedLoiterPtIdx = pIdx },
                                                            label = { Text("P${pIdx + 1}", fontSize = 9.sp) },
                                                            modifier = Modifier.weight(1f).height(24.dp)
                                                        )
                                                    }
                                                }
                                            }
                                            val selPt = customLoiterOffsets[safeSel]
                                            Row(verticalAlignment = Alignment.CenterVertically) {
                                                Text(
                                                    "P${safeSel + 1}: Fwd ${selPt.alongM.roundToInt()}m • Side ${selPt.acrossM.roundToInt()}m • Alt ${selPt.altAglM.roundToInt()}m",
                                                    fontSize = 9.sp,
                                                    fontWeight = FontWeight.Bold,
                                                    color = Color(0xFFFFEE58),
                                                    modifier = Modifier.weight(1f)
                                                )
                                                TextButton(
                                                    onClick = {
                                                        customLoiterOffsets = customLoiterOffsets.filterIndexed { idx, _ -> idx != safeSel }
                                                        selectedLoiterPtIdx = (safeSel - 1).coerceAtLeast(0)
                                                    },
                                                    contentPadding = PaddingValues(horizontal = 4.dp, vertical = 0.dp),
                                                    modifier = Modifier.height(20.dp)
                                                ) { Text("Del", fontSize = 9.sp, color = Color(0xFFEF5350)) }
                                            }
                                            Row(horizontalArrangement = Arrangement.spacedBy(4.dp)) {
                                                Slider(
                                                    value = selPt.alongM.coerceIn(-220f, 220f),
                                                    onValueChange = { v ->
                                                        val snapped = (v / 5f).roundToInt() * 5f
                                                        customLoiterOffsets = customLoiterOffsets.mapIndexed { idx, pt -> if (idx == safeSel) pt.copy(alongM = snapped) else pt }
                                                    },
                                                    valueRange = -220f..220f,
                                                    modifier = Modifier.weight(1f).height(22.dp)
                                                )
                                                Slider(
                                                    value = selPt.acrossM.coerceIn(-220f, 220f),
                                                    onValueChange = { v ->
                                                        val snapped = (v / 5f).roundToInt() * 5f
                                                        customLoiterOffsets = customLoiterOffsets.mapIndexed { idx, pt -> if (idx == safeSel) pt.copy(acrossM = snapped) else pt }
                                                    },
                                                    valueRange = -220f..220f,
                                                    modifier = Modifier.weight(1f).height(22.dp)
                                                )
                                                Slider(
                                                    value = selPt.altAglM.coerceIn(15f, 120f),
                                                    onValueChange = { v ->
                                                        val snapped = (v / 5f).roundToInt() * 5f
                                                        customLoiterOffsets = customLoiterOffsets.mapIndexed { idx, pt -> if (idx == safeSel) pt.copy(altAglM = snapped) else pt }
                                                    },
                                                    valueRange = 15f..120f,
                                                    modifier = Modifier.weight(0.75f).height(22.dp)
                                                )
                                            }
                                        }
                                    }
                                }
                            }

                            Text(
                                "S2 Loiter R: ${approachConfig.loiterRadiusM}m  •  Wait: ${if (approachConfig.searchTimeoutSec == 0) "∞ (Hold)" else "${approachConfig.searchTimeoutSec}s → RTL"}",
                                style = MaterialTheme.typography.bodySmall
                            )
                            Row(horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                                Slider(
                                    value = approachConfig.loiterRadiusM.toFloat(),
                                    onValueChange = { onApproachConfigChange(approachConfig.copy(loiterRadiusM = it.roundToInt())) },
                                    valueRange = 35f..140f,
                                    modifier = Modifier.weight(1f).height(26.dp)
                                )
                                Slider(
                                    value = approachConfig.searchTimeoutSec.toFloat(),
                                    onValueChange = {
                                        val snapped = (it / 15f).roundToInt() * 15
                                        onApproachConfigChange(approachConfig.copy(searchTimeoutSec = snapped))
                                    },
                                    valueRange = 0f..180f,
                                    modifier = Modifier.weight(1f).height(26.dp)
                                )
                            }

                            HorizontalDivider(color = Color(0x3381D4FA))

                            // Live Control Surface Readout right under Detect so user sees servo response!
                            Text("Live Steering Output (${frameType.shortLabel})", fontWeight = FontWeight.Bold, fontSize = 11.sp)
                            ServoBarRow("CH2 ${frameType.ch2Label}", flight.ch2Pwm, Color(0xFF4FC3F7))
                            ServoBarRow("CH3 ${frameType.ch3Label}", flight.ch3Pwm, Color(0xFF81C784))
                            if (wingFlapsEnabled && !frameType.isMultirotor) {
                                if (frameType == FrameType.FLYING_WING) {
                                    ServoBarRow("CH4 ${frameType.ch4Label}", flight.ch4Pwm, Color(0xFFFFB74D))
                                }
                                ServoBarRow("CH5 ${frameType.ch5Label}", flight.ch5Pwm, Color(0xFFFF8A65))
                            }
                        }
                    }

                    2 -> {
                        // Servos, Bench Output & Flight Tuning View
                        Column(
                            modifier = Modifier
                                .weight(1f)
                                .verticalScroll(rememberScrollState()),
                            verticalArrangement = Arrangement.spacedBy(5.dp)
                        ) {
                            if (testedAirframe != null) {
                                Surface(
                                    color = Color(0x660D2B3E),
                                    shape = RoundedCornerShape(8.dp),
                                    border = GlassCardBorder,
                                    modifier = Modifier.fillMaxWidth()
                                ) {
                                    Column(modifier = Modifier.padding(7.dp), verticalArrangement = Arrangement.spacedBy(2.dp)) {
                                        Row(verticalAlignment = Alignment.CenterVertically) {
                                            Text(
                                                text = if (flight.flightTestFailed) "FLIGHT TEST FAILED" else "TESTED AIRFRAME ACTIVE",
                                                fontWeight = FontWeight.Bold,
                                                fontSize = 10.sp,
                                                color = if (flight.flightTestFailed) Color(0xFFFF5252) else Color(0xFF69F0AE),
                                                modifier = Modifier.weight(1f)
                                            )
                                            TextButton(
                                                onClick = onClearTestedAirframe,
                                                contentPadding = PaddingValues(horizontal = 6.dp, vertical = 0.dp),
                                                modifier = Modifier.height(22.dp)
                                            ) {
                                                Text("Revert", fontSize = 9.sp, color = Color(0xFFFFAB40))
                                            }
                                        }
                                        Text(
                                            text = "${testedAirframe.sourceLabel} • ${testedAirframe.spec.weightGrams}g (${testedAirframe.spec.wingspanMm}×${testedAirframe.spec.lengthMm}mm)",
                                            fontSize = 10.sp,
                                            maxLines = 1
                                        )
                                        if (testedAirframe.movingSurfaces.isNotEmpty()) {
                                            Text(
                                                text = "Live 3D Hinges: ${testedAirframe.movingSurfaces.joinToString(", ") { it.role.shortLabel }}",
                                                fontSize = 9.sp,
                                                color = Color(0xFFFFCA28),
                                                maxLines = 1
                                            )
                                        }
                                        testedAirframe.tailMechanismRig?.let { rig ->
                                            Text(
                                                text = "MC-01P90 Tail Rig: 2×SDS2101 (${rig.config.layout.shortLabel}) • ${rig.config.bayDiameterMm.roundToInt()}mm Bay",
                                                fontSize = 9.sp,
                                                color = Color(0xFF69F0AE),
                                                maxLines = 1
                                            )
                                        }
                                        Text(
                                            text = "Vstall ${fmt(testedAirframe.stallSpeedMs, 1)} • Vmax ${fmt(if (testedAirframe.canSustainLevelFlight) testedAirframe.maxLevelSpeedMs else testedAirframe.topThrustLimitedSpeedMs, 1)} m/s • Peak ${fmt(flight.peakLoadG.toDouble(), 1)}G / ${fmt(testedAirframe.maxSafeG, 1)}G",
                                            fontSize = 10.sp,
                                            color = Color(0xFF80DEEA)
                                        )
                                        Row(verticalAlignment = Alignment.CenterVertically, horizontalArrangement = Arrangement.spacedBy(3.dp)) {
                                            Text(
                                                text = "Thrust ${testedAirframe.motorThrustGrams}g (T/W ${fmt(testedAirframe.thrustToWeight, 2)})",
                                                fontSize = 10.sp,
                                                fontWeight = FontWeight.Bold,
                                                color = if (testedAirframe.canSustainLevelFlight) Color(0xFFFFD54F) else Color(0xFFFF5252),
                                                modifier = Modifier.weight(1f)
                                            )
                                            listOf(0.8, 1.4, 2.0).forEach { pTw ->
                                                FilterChip(
                                                    selected = abs(testedAirframe.thrustToWeight - pTw) < 0.08,
                                                    onClick = {
                                                        val nt = (testedAirframe.spec.weightGrams * pTw).roundToInt().coerceIn(100, 40000)
                                                        onUpdateMotorThrust(nt)
                                                    },
                                                    label = { Text("${fmt(pTw, 1)}x", fontSize = 9.sp) },
                                                    modifier = Modifier.height(22.dp)
                                                )
                                            }
                                        }
                                        Slider(
                                            value = testedAirframe.thrustToWeight.toFloat().coerceIn(0.25f, 2.50f),
                                            onValueChange = { sTw ->
                                                val snapped = (sTw * 20f).roundToInt() / 20.0
                                                val nt = (testedAirframe.spec.weightGrams * snapped).roundToInt().coerceIn(100, 40000)
                                                onUpdateMotorThrust(nt)
                                            },
                                            valueRange = 0.25f..2.50f,
                                            modifier = Modifier.height(24.dp)
                                        )
                                    }
                                }
                            }

                            Text("Real-Time Outputs (${frameType.displayName})", fontWeight = FontWeight.Bold, fontSize = 12.sp)
                            ServoBarRow("CH2 ${frameType.ch2Label}", flight.ch2Pwm, Color(0xFF4FC3F7))
                            ServoBarRow("CH3 ${frameType.ch3Label}", flight.ch3Pwm, Color(0xFF81C784))

                            if (frameType == FrameType.STANDARD_PLANE || frameType == FrameType.VTAIL_PLANE) {
                                ServoBarRow("CH4 ${frameType.ch4Label}", flight.ch4Pwm, Color(0xFFFFB74D))
                            }

                            if (!frameType.isMultirotor) {
                                val flapTitle = if (frameType == FrameType.FLYING_WING) {
                                    "Future Wing Flaps (CH4/CH5)"
                                } else {
                                    "Wing Flaps (CH5)"
                                }
                                Row(verticalAlignment = Alignment.CenterVertically, modifier = Modifier.fillMaxWidth()) {
                                    Text(flapTitle, fontSize = 11.sp, fontWeight = FontWeight.Medium, modifier = Modifier.weight(1f))
                                    Switch(
                                        checked = wingFlapsEnabled,
                                        onCheckedChange = { enabled ->
                                            wingFlapsEnabled = enabled
                                            if (!enabled) {
                                                flapDeployPct = 0f
                                                liveAutoFlapPct = 0f
                                                flight = flight.copy(
                                                    ch4Pwm = if (frameType == FrameType.FLYING_WING) 1500 else flight.ch4Pwm,
                                                    ch5Pwm = 1500
                                                )
                                            }
                                        }
                                    )
                                }

                                if (wingFlapsEnabled) {
                                    val effShowPct = max(flapDeployPct, liveAutoFlapPct)
                                    Text("Flap Deflection: ${flapDeployPct.roundToInt()}% (Live ${effShowPct.roundToInt()}%)", style = MaterialTheme.typography.bodySmall)
                                    Slider(
                                        value = flapDeployPct,
                                        onValueChange = {
                                            flapDeployPct = it
                                            val d = (max(it, liveAutoFlapPct) / 100f * 400f).roundToInt()
                                            flight = if (frameType == FrameType.FLYING_WING) {
                                                flight.copy(ch4Pwm = (1500 + d).coerceIn(1000, 2000), ch5Pwm = (1500 - d).coerceIn(1000, 2000))
                                            } else {
                                                flight.copy(ch5Pwm = (1500 + d).coerceIn(1000, 2000))
                                            }
                                        },
                                        valueRange = 0f..100f,
                                        modifier = Modifier.height(28.dp)
                                    )
                                    if (frameType == FrameType.FLYING_WING) {
                                        ServoBarRow("CH4 ${frameType.ch4Label}", flight.ch4Pwm, Color(0xFFFFB74D))
                                    }
                                    ServoBarRow("CH5 ${frameType.ch5Label}", flight.ch5Pwm, Color(0xFFFF8A65))
                                }
                            } else {
                                ServoBarRow("CH4 ${frameType.ch4Label}", flight.ch4Pwm, Color(0xFFFFB74D))
                            }

                            HorizontalDivider(color = Color(0x3381D4FA))

                            Text("Live Servo Output (Bench)", fontWeight = FontWeight.Bold, fontSize = 12.sp)
                            Row(verticalAlignment = Alignment.CenterVertically, modifier = Modifier.height(26.dp)) {
                                Checkbox(
                                    checked = propRemovedConfirmed,
                                    onCheckedChange = {
                                        propRemovedConfirmed = it
                                        if (!it) liveServoEnabled = false
                                    },
                                    enabled = !telemetry.fc.armed
                                )
                                Text(
                                    "Propeller(s) removed (bench test only)",
                                    style = MaterialTheme.typography.bodySmall,
                                    color = Color(0xFFFFB74D)
                                )
                            }

                            Row(verticalAlignment = Alignment.CenterVertically) {
                                Column(modifier = Modifier.weight(1f)) {
                                    Text("Send live PWM to Computer", fontSize = 11.sp, fontWeight = FontWeight.Medium)
                                    Text(lastServoTxStatus, fontSize = 10.sp, color = MaterialTheme.colorScheme.onSurfaceVariant)
                                }
                                Switch(
                                    checked = liveServoEnabled,
                                    onCheckedChange = { enabled ->
                                        liveServoEnabled = enabled
                                        lastServoTxStatus = if (enabled) "Streaming on Fly..." else "Stopped"
                                    },
                                    enabled = propRemovedConfirmed && !telemetry.fc.armed
                                )
                            }

                            HorizontalDivider(color = Color(0x3381D4FA))

                            Text("Base Speed: ${airspeedMs.roundToInt()} m/s  •  Sim: ${fmt(simSpeed.toDouble(), 1)}x", style = MaterialTheme.typography.bodySmall)
                            Row(horizontalArrangement = Arrangement.spacedBy(4.dp), verticalAlignment = Alignment.CenterVertically) {
                                Slider(
                                    value = airspeedMs.coerceIn(if (frameType.isMultirotor) 5f else 10f, if (frameType.isMultirotor) 22f else 60f),
                                    onValueChange = { airspeedMs = it },
                                    valueRange = if (frameType.isMultirotor) 5f..22f else 10f..60f,
                                    modifier = Modifier.weight(1f).height(28.dp)
                                )
                                listOf(0.5f, 1f, 2f).forEach { spd ->
                                    FilterChip(
                                        selected = abs(simSpeed - spd) < 0.05f,
                                        onClick = { simSpeed = spd },
                                        label = { Text("${spd}x", fontSize = 10.sp) },
                                        modifier = Modifier.height(26.dp)
                                    )
                                }
                            }

                            Row(horizontalArrangement = Arrangement.spacedBy(4.dp), modifier = Modifier.fillMaxWidth()) {
                                FilterChip(
                                    selected = invertPitch,
                                    onClick = { invertPitch = !invertPitch },
                                    label = { Text("Inv Pitch", fontSize = 10.sp) },
                                    modifier = Modifier.height(28.dp)
                                )
                                FilterChip(
                                    selected = invertRoll,
                                    onClick = { invertRoll = !invertRoll },
                                    label = { Text("Inv Roll", fontSize = 10.sp) },
                                    modifier = Modifier.height(28.dp)
                                )
                                FilterChip(
                                    selected = turnAnticipationEnabled,
                                    onClick = { turnAnticipationEnabled = !turnAnticipationEnabled },
                                    label = { Text("Turn Lead", fontSize = 10.sp) },
                                    modifier = Modifier.height(28.dp)
                                )
                                FilterChip(
                                    selected = loopRoute,
                                    onClick = { loopRoute = !loopRoute },
                                    label = { Text("Loop", fontSize = 10.sp) },
                                    modifier = Modifier.height(28.dp)
                                )
                            }
                        }
                    }

                    else -> {
                        // v6.1 Autonomous FC Copilot Algorithm, Fault Injection & Battery Flight-Time Tab
                        Column(
                            modifier = Modifier
                                .weight(1f)
                                .verticalScroll(rememberScrollState()),
                            verticalArrangement = Arrangement.spacedBy(6.dp)
                        ) {
                            Sim3DCopilotAndBatteryHud(
                                copilotState = copilotState,
                                simBattery = simBatteryState,
                                profile = batteryProfile,
                                preflight = preflightEndurance,
                                onTogglePiAlive = {
                                    faultPiAlive = !faultPiAlive
                                    onStatus(
                                        if (!faultPiAlive) "Fault Injected: Pi 5 OFFLINE (Lua Watchdog triggers in 3.5s)"
                                        else "Pi 5 Companion RESTORED (resuming optical supervision)"
                                    )
                                },
                                onToggleGpsSpoof = {
                                    faultGpsSpoofed = !faultGpsSpoofed
                                    onStatus(
                                        if (faultGpsSpoofed) "Fault Injected: GPS SPOOFED (forcing EKF3 SRC2 Vision guard)"
                                        else "GPS Spoof cleared"
                                    )
                                },
                                onToggleVisionValid = {
                                    faultVisionValid = !faultVisionValid
                                    onStatus(
                                        if (!faultVisionValid) "Fault Injected: Down/Front Camera DROPOUT"
                                        else "Vision stream restored"
                                    )
                                },
                                onConfigureBattery = onOpenBatteryConfig,
                                modifier = Modifier.fillMaxWidth()
                            )

                            OutlinedButton(
                                onClick = {
                                    simBatteryState = simBatteryEstimator.resetSim(1.0)
                                    faultPiAlive = true
                                    faultGpsSpoofed = false
                                    faultVisionValid = true
                                    onStatus("Reset 3D Sim battery to 100% & cleared faults")
                                },
                                modifier = Modifier.fillMaxWidth().height(30.dp),
                                contentPadding = PaddingValues(horizontal = 8.dp, vertical = 2.dp)
                            ) {
                                Text("Reset Pack 100% & Clear Faults", fontSize = 10.sp)
                            }

                            Surface(
                                color = Color(0x990A1C30),
                                shape = RoundedCornerShape(8.dp),
                                border = GlassCardBorder,
                                modifier = Modifier.fillMaxWidth()
                            ) {
                                Column(
                                    modifier = Modifier.padding(8.dp),
                                    verticalArrangement = Arrangement.spacedBy(2.dp)
                                ) {
                                    Text(
                                        text = "Pre-Flight FC Mission (${simUnifiedItems.size} MAVLink Items)",
                                        fontSize = 10.sp,
                                        fontWeight = FontWeight.Bold,
                                        color = Color(0xFF81D4FA)
                                    )
                                    if (simUnifiedItems.isEmpty()) {
                                        Text(
                                            text = "Add waypoints on Map (or load Demo Route) to preview full TO→S1→S2→LOITER→DO_JUMP→LAND sequence.",
                                            fontSize = 9.sp,
                                            color = Color(0xFFB0BEC5)
                                        )
                                    } else {
                                        simUnifiedItems.forEach { item ->
                                            val extra = when (item.cmd) {
                                                MissionCmd.DO_JUMP -> " → SEQ ${item.p1.toInt()} (${item.p2.toInt()}x loops)"
                                                MissionCmd.NAV_TAKEOFF -> " @ ${item.altM.roundToInt()}m (pitch ${item.p1.roundToInt()}°)"
                                                MissionCmd.RTL -> " (Home)"
                                                else -> " @ ${item.altM.roundToInt()}m"
                                            }
                                            Text(
                                                text = "SEQ ${item.seq}: ${item.cmd.tag}$extra",
                                                fontSize = 9.sp,
                                                color = when (item.cmd) {
                                                    MissionCmd.S2_WP -> Color(0xFFFFCA28)
                                                    MissionCmd.S2_LOITER, MissionCmd.DO_JUMP -> Color(0xFF69F0AE)
                                                    MissionCmd.NAV_LAND, MissionCmd.DO_LAND_START, MissionCmd.RTL -> Color(0xFFFF8A65)
                                                    else -> Color(0xFFE1F5FE)
                                                }
                                            )
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
    }
}

@Composable
private fun ServoBarRow(label: String, pwm: Int, barColor: Color) {
    val fraction = ((pwm - 1000f) / 1000f).coerceIn(0f, 1f)
    Column(verticalArrangement = Arrangement.spacedBy(1.dp)) {
        Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
            Text(label, fontSize = 11.sp, color = MaterialTheme.colorScheme.onSurfaceVariant)
            Text("$pwm µs", fontSize = 11.sp, fontWeight = FontWeight.Bold)
        }
        Box(
            modifier = Modifier
                .fillMaxWidth()
                .height(7.dp)
                .background(Color(0xFF1D354A), RoundedCornerShape(4.dp))
        ) {
            Box(
                modifier = Modifier
                    .align(Alignment.Center)
                    .width(2.dp)
                    .fillMaxHeight()
                    .background(Color(0x88FFFFFF))
            )
            val delta = fraction - 0.5f
            if (abs(delta) > 0.005f) {
                Row(modifier = Modifier.fillMaxSize()) {
                    if (delta < 0f) {
                        Spacer(Modifier.weight((0.5f + delta).coerceAtLeast(0.001f)))
                        Box(
                            modifier = Modifier
                                .weight((-delta).coerceAtLeast(0.001f))
                                .fillMaxHeight()
                                .background(barColor, RoundedCornerShape(3.dp))
                        )
                        Spacer(Modifier.weight(0.5f))
                    } else {
                        Spacer(Modifier.weight(0.5f))
                        Box(
                            modifier = Modifier
                                .weight(delta.coerceAtLeast(0.001f))
                                .fillMaxHeight()
                                .background(barColor, RoundedCornerShape(3.dp))
                        )
                        Spacer(Modifier.weight((0.5f - delta).coerceAtLeast(0.001f)))
                    }
                }
            }
        }
    }
}

private fun buildSceneFromWaypoints(
    waypoints: List<Waypoint>,
    mapFile: File?,
    demFile: File?
): BuiltScene3D {
    val originLat = waypoints.map { it.lat }.average()
    val originLon = waypoints.map { it.lon }.average()
    val metersPerDegLat = 111320.0
    val metersPerDegLon = 111320.0 * cos(Math.toRadians(originLat)).coerceAtLeast(0.1)

    val rawCoords = waypoints.map { wp ->
        val x = ((wp.lon - originLon) * metersPerDegLon).toFloat()
        val z = ((wp.lat - originLat) * metersPerDegLat).toFloat()
        Triple(wp, x, z)
    }

    val padM = 180f
    val minX = rawCoords.minOf { it.second } - padM
    val maxX = rawCoords.maxOf { it.second } + padM
    val minZ = rawCoords.minOf { it.third } - padM
    val maxZ = rawCoords.maxOf { it.third } + padM

    val gridSize = 21
    val rawHeights = FloatArray(gridSize * gridSize)
    var hasDem = false
    var minElev = Float.MAX_VALUE

    for (iz in 0 until gridSize) {
        val z = minZ + (maxZ - minZ) * (iz.toFloat() / (gridSize - 1))
        val lat = originLat + z / metersPerDegLat
        for (ix in 0 until gridSize) {
            val x = minX + (maxX - minX) * (ix.toFloat() / (gridSize - 1))
            val lon = originLon + x / metersPerDegLon
            val elev = if (demFile != null && demFile.exists()) {
                runCatching { queryTerrariumElevationMeters(demFile, lat, lon) }.getOrNull()?.toFloat()
            } else {
                null
            }
            val h = if (elev != null) {
                hasDem = true
                elev
            } else {
                0f
            }
            rawHeights[iz * gridSize + ix] = h
            if (h < minElev) minElev = h
        }
    }
    if (minElev == Float.MAX_VALUE) minElev = 0f

    val relHeights = FloatArray(rawHeights.size) { i -> (rawHeights[i] - minElev).coerceAtLeast(0f) }

    val wps3D = rawCoords.map { (wp, x, z) ->
        val wpElev = if (hasDem && demFile != null) {
            runCatching { queryTerrariumElevationMeters(demFile, wp.lat, wp.lon) }.getOrNull()?.toFloat() ?: minElev
        } else {
            minElev
        }
        val groundY = (wpElev - minElev).coerceAtLeast(0f)
        SimWaypoint3D(
            seq = wp.seq,
            pos = Vec3(x, groundY + wp.alt_m.toFloat(), z),
            groundY = groundY,
            aglMeters = wp.alt_m,
            action = wp.action
        )
    }

    val latSouth = originLat + minZ / metersPerDegLat
    val latNorth = originLat + maxZ / metersPerDegLat
    val lonWest = originLon + minX / metersPerDegLon
    val lonEast = originLon + maxX / metersPerDegLon

    val stitched = if (mapFile != null && mapFile.exists()) {
        runCatching {
            stitchOfflineSatelliteBitmap(mapFile, latSouth, latNorth, lonWest, lonEast, texSize = 768)
        }.getOrNull()
    } else {
        null
    }

    val grid = TerrainGrid(
        size = gridSize,
        minX = minX,
        maxX = maxX,
        minZ = minZ,
        maxZ = maxZ,
        heights = relHeights,
        baseElevationM = minElev,
        hasRealDem = hasDem,
        satZoomUsed = stitched?.second ?: -1,
        satTilesStitched = stitched?.third ?: 0
    )
    return BuiltScene3D(wps3D, grid, stitched?.first)
}

private fun stitchOfflineSatelliteBitmap(
    mapFile: File,
    latSouth: Double,
    latNorth: Double,
    lonWest: Double,
    lonEast: Double,
    texSize: Int
): Triple<Bitmap, Int, Int>? {
    val db = SQLiteDatabase.openDatabase(mapFile.absolutePath, null, SQLiteDatabase.OPEN_READONLY)
    return db.use { sqlite ->
        val zooms = mutableListOf<Int>()
        sqlite.rawQuery("SELECT DISTINCT zoom_level FROM tiles ORDER BY zoom_level DESC", null).use { c ->
            while (c.moveToNext()) zooms.add(c.getInt(0))
        }
        if (zooms.isEmpty()) return@use null

        var bestZoom = -1
        for (z in zooms) {
            val x0 = floor(lonToTileXFloat(lonWest, z)).toInt()
            val x1 = floor(lonToTileXFloat(lonEast, z)).toInt()
            val y0 = floor(latToTileYFloat(latNorth, z)).toInt()
            val y1 = floor(latToTileYFloat(latSouth, z)).toInt()
            val countX = abs(x1 - x0) + 1
            val countY = abs(y1 - y0) + 1
            if (countX * countY > 64 && z != zooms.last()) continue

            val tmsMin = (1 shl z) - 1 - max(y0, y1)
            val tmsMax = (1 shl z) - 1 - min(y0, y1)
            var found = 0
            sqlite.rawQuery(
                "SELECT COUNT(*) FROM tiles WHERE zoom_level = ? AND tile_column BETWEEN ? AND ? AND tile_row BETWEEN ? AND ?",
                arrayOf(z.toString(), min(x0, x1).toString(), max(x0, x1).toString(), tmsMin.toString(), tmsMax.toString())
            ).use { c ->
                if (c.moveToFirst()) found = c.getInt(0)
            }
            if (found > 0) {
                bestZoom = z
                break
            }
        }
        if (bestZoom < 0) return@use null

        val fxMin = lonToTileXFloat(lonWest, bestZoom)
        val fxMax = lonToTileXFloat(lonEast, bestZoom)
        val fyMin = latToTileYFloat(latNorth, bestZoom)
        val fyMax = latToTileYFloat(latSouth, bestZoom)
        val spanX = (fxMax - fxMin).coerceAtLeast(1e-6)
        val spanY = (fyMax - fyMin).coerceAtLeast(1e-6)

        val minTx = floor(fxMin).toInt()
        val maxTx = floor(fxMax).toInt()
        val minTy = floor(fyMin).toInt()
        val maxTy = floor(fyMax).toInt()

        val outBmp = Bitmap.createBitmap(texSize, texSize, Bitmap.Config.ARGB_8888)
        val canvas = AndroidCanvas(outBmp)
        canvas.drawColor(AndroidColor.rgb(20, 32, 42))
        val drawPaint = AndroidPaint(AndroidPaint.FILTER_BITMAP_FLAG)
        var drawnCount = 0

        for (tx in minTx..maxTx) {
            for (tyXyz in minTy..maxTy) {
                val tyTms = (1 shl bestZoom) - 1 - tyXyz
                var blob: ByteArray? = null
                sqlite.rawQuery(
                    "SELECT tile_data FROM tiles WHERE zoom_level = ? AND tile_column = ? AND tile_row = ?",
                    arrayOf(bestZoom.toString(), tx.toString(), tyTms.toString())
                ).use { c ->
                    if (c.moveToFirst()) blob = c.getBlob(0)
                }
                val bytes = blob ?: continue
                val tileBmp = BitmapFactory.decodeByteArray(bytes, 0, bytes.size) ?: continue
                try {
                    val left = (((tx - fxMin) / spanX) * texSize).toFloat()
                    val right = (((tx + 1 - fxMin) / spanX) * texSize).toFloat()
                    val top = (((tyXyz - fyMin) / spanY) * texSize).toFloat()
                    val bottom = (((tyXyz + 1 - fyMin) / spanY) * texSize).toFloat()
                    canvas.drawBitmap(
                        tileBmp,
                        Rect(0, 0, tileBmp.width, tileBmp.height),
                        RectF(left, top, right, bottom),
                        drawPaint
                    )
                    drawnCount += 1
                } finally {
                    tileBmp.recycle()
                }
            }
        }

        if (drawnCount == 0) {
            outBmp.recycle()
            null
        } else {
            Triple(outBmp, bestZoom, drawnCount)
        }
    }
}

private fun DrawScope.drawSim3DScene(
    frameType: FrameType,
    wps: List<SimWaypoint3D>,
    grid: TerrainGrid?,
    satBitmap: Bitmap?,
    satPaint: AndroidPaint?,
    showGridLines: Boolean,
    showWindVectors: Boolean,
    showCameraFov: Boolean,
    virtualTarget: VirtualTargetState,
    simS2CamMode: SimS2CamMode,
    approachConfig: ApproachConfig,
    testedAirframe: TestedAirframeProfile?,
    weather: FlightWeather,
    reliefScale: Float,
    flight: SimFlightState,
    showWingFlaps: Boolean,
    flapDeployPct: Float = 0f,
    showTailXRay: Boolean = false,
    s2LoiterMode: S2LoiterMode = S2LoiterMode.CUSTOM,
    customLoiterOffsets: List<CustomLoiterOffset> = emptyList(),
    selectedLoiterPtIdx: Int = 0,
    camMode: SimCamMode,
    orbitYawDeg: Float,
    orbitPitchDeg: Float,
    orbitDistScale: Float
) {
    val spanX = if (grid != null) (grid.maxX - grid.minX) else 300f
    val spanZ = if (grid != null) (grid.maxZ - grid.minZ) else 300f
    val routeSpan = max(spanX, spanZ).coerceAtLeast(200f)

    fun scaledGroundY(rawRelY: Float): Float = rawRelY * reliefScale
    fun scaledAirPos(pos: Vec3, groundY: Float): Vec3 {
        val agl = pos.y - groundY
        return Vec3(pos.x, scaledGroundY(groundY) + agl, pos.z)
    }

    val planeGround = grid?.let { sampleGridHeight(it, flight.pos.x, flight.pos.z) } ?: 0f
    val planeVisPos = scaledAirPos(flight.pos, planeGround)

    val avgTerrainY = if (grid != null && grid.heights.isNotEmpty()) {
        scaledGroundY(grid.heights.average().toFloat())
    } else {
        0f
    }
    val routeCenter = if (grid != null) {
        Vec3((grid.minX + grid.maxX) * 0.5f, avgTerrainY + 35f, (grid.minZ + grid.maxZ) * 0.5f)
    } else {
        Vec3(0f, 40f, 0f)
    }

    val forwardPlane = Vec3(
        sin(flight.headingRad) * cos(flight.pitchRad),
        sin(flight.pitchRad),
        cos(flight.headingRad) * cos(flight.pitchRad)
    ).normalized()

    val (camPos, camTarget) = when (camMode) {
        SimCamMode.CHASE -> {
            val back = Vec3(sin(flight.trackRad), 0f, cos(flight.trackRad))
            val pos = planeVisPos - back * 68f + Vec3(0f, 26f, 0f)
            val tgt = planeVisPos + forwardPlane * 40f
            Pair(pos, tgt)
        }

        SimCamMode.ORBIT -> {
            val dist = routeSpan * 0.88f * orbitDistScale
            val yawR = Math.toRadians(orbitYawDeg.toDouble()).toFloat()
            val pitchR = Math.toRadians(orbitPitchDeg.toDouble()).toFloat()
            val offset = Vec3(
                dist * cos(pitchR) * sin(yawR),
                dist * sin(pitchR),
                dist * cos(pitchR) * cos(yawR)
            )
            Pair(routeCenter + offset, routeCenter)
        }

        SimCamMode.OVERVIEW -> {
            val dist = routeSpan * 1.05f * orbitDistScale
            val pos = routeCenter + Vec3(0f, dist * 0.94f, -dist * 0.42f)
            Pair(pos, routeCenter)
        }
    }

    val camForward = (camTarget - camPos).normalized()
    val worldUp = Vec3(0f, 1f, 0f)
    val camRight = worldUp.cross(camForward).normalized()
    val camUp = camForward.cross(camRight).normalized()

    val focal = min(size.width, size.height) * 0.92f
    val cx = size.width * 0.5f
    val cy = size.height * 0.52f

    fun project(p: Vec3): ProjectedPoint? {
        val rel = p - camPos
        val zCam = rel.dot(camForward)
        if (zCam <= 2.0f) return null
        val xCam = rel.dot(camRight)
        val yCam = rel.dot(camUp)
        val sx = cx + (xCam / zCam) * focal
        val sy = cy - (yCam / zCam) * focal
        return ProjectedPoint(sx, sy, zCam)
    }

    fun drawPoly3D(pts: List<Vec3>, fill: Color, stroke: Color, strokeW: Float = 2.0f) {
        val projected = pts.mapNotNull { project(it) }
        if (projected.size != pts.size) return
        val path = Path().apply {
            moveTo(projected[0].x, projected[0].y)
            for (i in 1 until projected.size) {
                lineTo(projected[i].x, projected[i].y)
            }
            close()
        }
        drawPath(path, color = fill)
        drawPath(path, color = stroke, style = Stroke(width = strokeW))
    }

    // 1. Project & Render 3D DEM Terrain Mesh with Draped Offline Satellite Texture
    if (grid != null) {
        val n = grid.size
        val maxH = grid.heights.maxOrNull()?.coerceAtLeast(1f) ?: 1f
        val projGrid = Array(n * n) { idx ->
            val iz = idx / n
            val ix = idx % n
            val x = grid.minX + (grid.maxX - grid.minX) * (ix.toFloat() / (n - 1))
            val z = grid.minZ + (grid.maxZ - grid.minZ) * (iz.toFloat() / (n - 1))
            val y = scaledGroundY(grid.heights[idx])
            project(Vec3(x, y, z))
        }

        val quads = ArrayList<SortedQuad>((n - 1) * (n - 1))
        for (iz in 0 until n - 1) {
            for (ix in 0 until n - 1) {
                val i00 = iz * n + ix
                val i10 = iz * n + (ix + 1)
                val i11 = (iz + 1) * n + (ix + 1)
                val i01 = (iz + 1) * n + ix
                val p00 = projGrid[i00] ?: continue
                val p10 = projGrid[i10] ?: continue
                val p11 = projGrid[i11] ?: continue
                val p01 = projGrid[i01] ?: continue
                val avgDepth = (p00.depth + p10.depth + p11.depth + p01.depth) * 0.25f
                val avgH = (grid.heights[i00] + grid.heights[i10] + grid.heights[i11] + grid.heights[i01]) * 0.25f
                quads.add(SortedQuad(ix, iz, avgDepth, p00, p10, p11, p01, avgH))
            }
        }
        quads.sortByDescending { it.depth }

        if (satBitmap != null && satPaint != null && quads.isNotEmpty()) {
            val texW = satBitmap.width.toFloat()
            val texH = satBitmap.height.toFloat()
            val invN = 1f / (n - 1).toFloat()
            val numVerts = quads.size * 6
            val verts = FloatArray(numVerts * 2)
            val texs = FloatArray(numVerts * 2)
            val indices = ShortArray(numVerts) { it.toShort() }
            var vi = 0

            for (q in quads) {
                val u0 = q.ix * invN * texW
                val u1 = (q.ix + 1) * invN * texW
                val v0 = (1f - q.iz * invN) * texH
                val v1 = (1f - (q.iz + 1) * invN) * texH

                verts[vi] = q.p00.x; verts[vi + 1] = q.p00.y; texs[vi] = u0; texs[vi + 1] = v0; vi += 2
                verts[vi] = q.p10.x; verts[vi + 1] = q.p10.y; texs[vi] = u1; texs[vi + 1] = v0; vi += 2
                verts[vi] = q.p11.x; verts[vi + 1] = q.p11.y; texs[vi] = u1; texs[vi + 1] = v1; vi += 2

                verts[vi] = q.p00.x; verts[vi + 1] = q.p00.y; texs[vi] = u0; texs[vi + 1] = v0; vi += 2
                verts[vi] = q.p11.x; verts[vi + 1] = q.p11.y; texs[vi] = u1; texs[vi + 1] = v1; vi += 2
                verts[vi] = q.p01.x; verts[vi + 1] = q.p01.y; texs[vi] = u0; texs[vi + 1] = v1; vi += 2
            }

            runCatching {
                drawIntoCanvas { composeCanvas ->
                    composeCanvas.nativeCanvas.drawVertices(
                        AndroidCanvas.VertexMode.TRIANGLES,
                        vi,
                        verts,
                        0,
                        texs,
                        0,
                        null,
                        0,
                        indices,
                        0,
                        numVerts,
                        satPaint
                    )
                }
            }
        } else if (quads.isNotEmpty()) {
            for (q in quads) {
                val hRatio = (q.avgHeight / maxH).coerceIn(0f, 1f)
                val fill = if (grid.hasRealDem) {
                    Color(
                        red = 0.14f + 0.34f * hRatio,
                        green = 0.34f + 0.24f * (1f - abs(hRatio - 0.35f)),
                        blue = 0.24f + 0.14f * (1f - hRatio),
                        alpha = 0.78f
                    )
                } else {
                    Color(0x99162D42)
                }
                val path = Path().apply {
                    moveTo(q.p00.x, q.p00.y)
                    lineTo(q.p10.x, q.p10.y)
                    lineTo(q.p11.x, q.p11.y)
                    lineTo(q.p01.x, q.p01.y)
                    close()
                }
                drawPath(path, color = fill)
            }
        }

        if (showGridLines) {
            val lineAlpha = if (satBitmap != null) 0.22f else 0.42f
            for (iz in 0 until n) {
                for (ix in 0 until n) {
                    val idx = iz * n + ix
                    val p0 = projGrid[idx] ?: continue
                    val hRatio = (grid.heights[idx] / maxH).coerceIn(0f, 1f)
                    val lineColor = if (grid.hasRealDem) {
                        Color(
                            red = 0.30f + 0.55f * hRatio,
                            green = 0.78f - 0.20f * hRatio,
                            blue = 0.48f,
                            alpha = lineAlpha
                        )
                    } else {
                        Color(0xFF4FC3F7).copy(alpha = lineAlpha)
                    }
                    if (ix + 1 < n) {
                        projGrid[idx + 1]?.let { pR ->
                            drawLine(lineColor, Offset(p0.x, p0.y), Offset(pR.x, pR.y), strokeWidth = 1.1f)
                        }
                    }
                    if (iz + 1 < n) {
                        projGrid[idx + n]?.let { pD ->
                            drawLine(lineColor, Offset(p0.x, p0.y), Offset(pD.x, pD.y), strokeWidth = 1.1f)
                        }
                    }
                }
            }
        }
    }

    // 2. Draw Dual-Camera 3D FOV Footprints (Downward OV9281 + Front Detection Cone)
    if (showCameraFov) {
        val aglM = (flight.pos.y - planeGround).coerceAtLeast(15f)
        val gY = scaledGroundY(planeGround) + 1.5f
        val fwd = Vec3(sin(flight.headingRad), 0f, cos(flight.headingRad))
        val right = Vec3(cos(flight.headingRad), 0f, -sin(flight.headingRad))

        // 2a. Downward OV9281 ground footprint
        if (simS2CamMode != SimS2CamMode.FRONT) {
            val hw = aglM * tan(Math.toRadians(37.5)).toFloat()
            val hl = aglM * tan(Math.toRadians(29.0)).toFloat()
            val baseC = Vec3(flight.pos.x, gY, flight.pos.z)
            val dQuad = listOf(
                baseC + fwd * hl - right * hw,
                baseC + fwd * hl + right * hw,
                baseC - fwd * hl + right * hw,
                baseC - fwd * hl - right * hw
            )
            val downFill = when {
                !flight.s2HandoffReached -> Color(0x1426C6DA) // Stage 1 ORB nav only (S2 off)
                flight.downSeesTarget -> Color(0x44CE93D8)
                flight.downS2Paused -> Color(0x1490A4AE)
                else -> Color(0x2866BB6A)
            }
            val downStroke = when {
                !flight.s2HandoffReached -> Color(0x7726C6DA)
                flight.downSeesTarget -> Color(0xEECE93D8)
                flight.downS2Paused -> Color(0x5590A4AE)
                else -> Color(0xAA66BB6A)
            }
            drawPoly3D(dQuad, downFill, downStroke, strokeW = 1.6f)
        }

        // 2b. Front Camera forward detection cone (dim grey standby in STAGE1_NAV; bright cyan/orange after S2 handoff!)
        if (simS2CamMode != SimS2CamMode.DOWN) {
            val nearR = (aglM * 0.42f).coerceIn(22f, 55f)
            val farR = 175f
            val tanHalf = tan(Math.toRadians(30.0)).toFloat()
            val baseC = Vec3(flight.pos.x, gY, flight.pos.z)
            val fQuad = listOf(
                baseC + fwd * nearR - right * (nearR * tanHalf),
                baseC + fwd * nearR + right * (nearR * tanHalf),
                baseC + fwd * farR + right * (farR * tanHalf),
                baseC + fwd * farR - right * (farR * tanHalf)
            )
            val frontLocked = flight.detectStage == SimDetectStage.STAGE2_FRONT
            val frontFill = when {
                !flight.s2HandoffReached -> Color(0x0D90A4AE)
                frontLocked -> Color(0x38FF7043)
                else -> Color(0x224FC3F7)
            }
            val frontStroke = when {
                !flight.s2HandoffReached -> Color(0x4490A4AE)
                frontLocked -> Color(0xEEFF7043)
                else -> Color(0x994FC3F7)
            }
            drawPoly3D(fQuad, frontFill, frontStroke, strokeW = if (frontLocked) 2.2f else 1.5f)
        }
    }

    // 3. Draw 3D Virtual Target Beacon & Teardrop Re-Approach Path
    if (virtualTarget.enabled) {
        val tgtGroundY = scaledGroundY(virtualTarget.pos.y)
        val tgtGroundPos = Vec3(virtualTarget.pos.x, tgtGroundY + 1.5f, virtualTarget.pos.z)
        val tgtTopPos = Vec3(virtualTarget.pos.x, tgtGroundY + 26f, virtualTarget.pos.z)
        val isHidden = flight.simTimeSec < virtualTarget.hideUntilSimTime

        val pBase = project(tgtGroundPos)
        val pTop = project(tgtTopPos)
        val tgtColor = when {
            isHidden -> Color(0x6690A4AE)
            flight.detectStage == SimDetectStage.STAGE2_FRONT -> Color(0xFFFF5722)
            flight.detectStage == SimDetectStage.DOWN_REAPPROACH -> Color(0xFFE040FB)
            else -> Color(0xFFFFCA28)
        }

        // Concentric target ring on ground
        val pulse = 1.0f + 0.18f * sin((flight.simTimeSec * 6.0f).toDouble()).toFloat()
        val ringPts = (0 until 12).map { k ->
            val a = k * (2f * PI.toFloat() / 12f)
            Vec3(virtualTarget.pos.x + cos(a) * 14f * pulse, tgtGroundY + 2f, virtualTarget.pos.z + sin(a) * 14f * pulse)
        }
        drawPoly3D(ringPts, tgtColor.copy(alpha = 0.25f), tgtColor, strokeW = 2.2f)

        val netCenterY = tgtGroundY + approachConfig.captureAltM.toFloat()
        val pNetCenter = project(Vec3(virtualTarget.pos.x, netCenterY, virtualTarget.pos.z))

        if (approachConfig.approachMode == ApproachMode.NET_CAPTURE) {
            // Draw 3D Recovery Net (45° Angled Ramp or 90° Vertical) + Ground "X" Apron for Downward Cam
            val appFwd = Vec3(sin(virtualTarget.approachHeadingRad), 0f, cos(virtualTarget.approachHeadingRad))
            val appBack = Vec3(-appFwd.x, 0f, -appFwd.z)
            val netRight = Vec3(cos(virtualTarget.approachHeadingRad), 0f, -sin(virtualTarget.approachHeadingRad))
            val netHalfW = 7.0f
            val capAlt = approachConfig.captureAltM.toFloat()
            val netH = max(3.5f, capAlt + 2.2f)
            val invTanTilt = if (approachConfig.netAngleDeg == 45) 1.0f else 0.0f

            // Bottom edge anchored in front (-capAlt * invTanTilt), top edge leaned back (+(netH - capAlt) * invTanTilt)
            // so the configured aim point (virtualTarget.pos + captureAltM) sits EXACTLY on the net face!
            val baseCenter = Vec3(virtualTarget.pos.x, tgtGroundY, virtualTarget.pos.z) + appFwd * (-capAlt * invTanTilt)
            val topCenter = Vec3(virtualTarget.pos.x, tgtGroundY + netH, virtualTarget.pos.z) + appFwd * ((netH - capAlt) * invTanTilt)

            val bl = baseCenter - netRight * netHalfW
            val br = baseCenter + netRight * netHalfW
            val tr = topCenter + netRight * netHalfW
            val tl = topCenter - netRight * netHalfW

            // 1. Flat Ground "X" Apron right in front of the net base (for downward OV9281 visibility)
            val apronFront = baseCenter + appBack * 7.5f + Vec3(0f, 0.35f, 0f)
            val apronBack = baseCenter + appBack * 0.6f + Vec3(0f, 0.35f, 0f)
            val aFL = apronFront - netRight * 3.6f
            val aFR = apronFront + netRight * 3.6f
            val aBR = apronBack + netRight * 3.6f
            val aBL = apronBack - netRight * 3.6f
            drawPoly3D(listOf(aFL, aFR, aBR, aBL), Color(0x55FF6D00), Color(0xDDFFD180), strokeW = 1.6f)
            val pAFL = project(aFL); val pAFR = project(aFR); val pABR = project(aBR); val pABL = project(aBL)
            if (pAFL != null && pABR != null) {
                drawLine(Color(0xEEFFFFFF), Offset(pAFL.x, pAFL.y), Offset(pABR.x, pABR.y), strokeWidth = 2.2f)
            }
            if (pAFR != null && pABL != null) {
                drawLine(Color(0xEEFFFFFF), Offset(pAFR.x, pAFR.y), Offset(pABL.x, pABL.y), strokeWidth = 2.2f)
            }

            // 2. Rear support struts when angled at 45°
            if (approachConfig.netAngleDeg == 45) {
                val tlGround = Vec3(tl.x, tgtGroundY, tl.z)
                val trGround = Vec3(tr.x, tgtGroundY, tr.z)
                val pTL = project(tl); val pTLG = project(tlGround)
                val pTR = project(tr); val pTRG = project(trGround)
                if (pTL != null && pTLG != null) drawLine(Color(0xCCCFD8DC), Offset(pTL.x, pTL.y), Offset(pTLG.x, pTLG.y), strokeWidth = 2.2f)
                if (pTR != null && pTRG != null) drawLine(Color(0xCCCFD8DC), Offset(pTR.x, pTR.y), Offset(pTRG.x, pTRG.y), strokeWidth = 2.2f)
            }

            // 3. Main 3D Recovery Net face (45° ramp or 90° upright)
            val netFill = if (flight.detectStage == SimDetectStage.NET_CAPTURED) Color(0x6666BB6A) else Color(0x48FF7043)
            val netStroke = if (flight.detectStage == SimDetectStage.NET_CAPTURED) Color(0xFF69F0AE) else Color(0xFFFFAB40)
            drawPoly3D(listOf(bl, br, tr, tl), netFill, netStroke, strokeW = 2.8f)

            // Inner mesh lines along the sloped plane
            for (k in 1..3) {
                val frac = k / 4f
                val mL = project(bl + (tl - bl) * frac)
                val mR = project(br + (tr - br) * frac)
                if (mL != null && mR != null) {
                    drawLine(netStroke.copy(alpha = 0.55f), Offset(mL.x, mL.y), Offset(mR.x, mR.y), strokeWidth = 1.2f)
                }
                val vBot = project(bl + (br - bl) * frac)
                val vTop = project(tl + (tr - tl) * frac)
                if (vBot != null && vTop != null) {
                    drawLine(netStroke.copy(alpha = 0.55f), Offset(vBot.x, vBot.y), Offset(vTop.x, vTop.y), strokeWidth = 1.2f)
                }
            }

            // High-visibility "X" target marker centered on the net face at captureAltM
            val aimFrac = (capAlt / netH).coerceIn(0.15f, 0.85f)
            val xSpan = 0.16f
            val xBL = bl + (tl - bl) * (aimFrac - xSpan).coerceAtLeast(0.05f) + (br - bl) * 0.36f
            val xTR = bl + (tl - bl) * (aimFrac + xSpan).coerceAtMost(0.95f) + (br - bl) * 0.64f
            val xBR = bl + (tl - bl) * (aimFrac - xSpan).coerceAtLeast(0.05f) + (br - bl) * 0.64f
            val xTL = bl + (tl - bl) * (aimFrac + xSpan).coerceAtMost(0.95f) + (br - bl) * 0.36f
            val pxBL = project(xBL); val pxTR = project(xTR); val pxBR = project(xBR); val pxTL = project(xTL)
            if (pxBL != null && pxTR != null) drawLine(Color(0xFFFFEA00), Offset(pxBL.x, pxBL.y), Offset(pxTR.x, pxTR.y), strokeWidth = 2.6f)
            if (pxBR != null && pxTL != null) drawLine(Color(0xFFFFEA00), Offset(pxBR.x, pxBR.y), Offset(pxTL.x, pxTL.y), strokeWidth = 2.6f)

            // 4. Ideal glide-slope approach corridor extending back from the net aim point
            val glideLen = ((approachConfig.handoffAltM - approachConfig.captureAltM).coerceAtLeast(10.0) /
                tan(Math.toRadians(approachConfig.glideSlopeDeg)).coerceAtLeast(0.08)).toFloat().coerceIn(40f, 240f)
            val glideStart = Vec3(virtualTarget.pos.x, netCenterY, virtualTarget.pos.z) +
                appBack * glideLen + Vec3(0f, (approachConfig.handoffAltM - approachConfig.captureAltM).toFloat().coerceAtLeast(8f), 0f)
            val pGlideStart = project(glideStart)
            if (pNetCenter != null && pGlideStart != null) {
                drawLine(Color(0x9980DEEA), Offset(pGlideStart.x, pGlideStart.y), Offset(pNetCenter.x, pNetCenter.y), strokeWidth = 2.0f)
            }
        } else if (pBase != null && pTop != null) {
            drawLine(tgtColor, Offset(pBase.x, pBase.y), Offset(pTop.x, pTop.y), strokeWidth = 3.2f)
            drawCircle(tgtColor, radius = 7.5f, center = Offset(pTop.x, pTop.y))
        }

        // Draw glowing target lock line from aircraft nose to net center / target
        val planeCenter = project(planeVisPos)
        val lockAimP = if (approachConfig.approachMode == ApproachMode.NET_CAPTURE) pNetCenter else pBase
        if (!isHidden && flight.detectStage == SimDetectStage.STAGE2_FRONT && planeCenter != null && lockAimP != null) {
            drawLine(
                color = if (flight.motorCutActive) Color(0xFFFF1744) else Color(0xEEFF5722),
                start = Offset(planeCenter.x, planeCenter.y),
                end = Offset(lockAimP.x, lockAimP.y),
                strokeWidth = 3.0f,
                cap = StrokeCap.Round
            )
        }

        // Draw 3D Aligned Re-Approach Path (Aircraft -> Base -> IAF -> Final to Net)
        val baseRePos = flight.reapproachBasePos
        val outPos = flight.reapproachOutboundPos
        if (flight.detectStage == SimDetectStage.DOWN_REAPPROACH && outPos != null) {
            val outGround = grid?.let { sampleGridHeight(it, outPos.x, outPos.z) } ?: 0f
            val outVis = scaledAirPos(outPos, outGround)
            val tgtAirVis = Vec3(virtualTarget.pos.x, tgtGroundY + approachConfig.handoffAltM.toFloat(), virtualTarget.pos.z)
            val pOut = project(outVis)
            val pTgtAir = project(tgtAirVis)
            if (baseRePos != null && flight.reapproachPhase == "BASE") {
                val baseGround = grid?.let { sampleGridHeight(it, baseRePos.x, baseRePos.z) } ?: 0f
                val pBaseRe = project(scaledAirPos(baseRePos, baseGround))
                if (planeCenter != null && pBaseRe != null) {
                    drawLine(Color(0xEEE040FB), Offset(planeCenter.x, planeCenter.y), Offset(pBaseRe.x, pBaseRe.y), strokeWidth = 3.0f, cap = StrokeCap.Round)
                }
                if (pBaseRe != null && pOut != null) {
                    drawCircle(Color(0xFFCE93D8), radius = 5.5f, center = Offset(pBaseRe.x, pBaseRe.y))
                    drawLine(Color(0xEEE040FB), Offset(pBaseRe.x, pBaseRe.y), Offset(pOut.x, pOut.y), strokeWidth = 3.0f, cap = StrokeCap.Round)
                }
            } else if (planeCenter != null && pOut != null && flight.reapproachPhase == "OUTBOUND") {
                drawLine(Color(0xEEE040FB), Offset(planeCenter.x, planeCenter.y), Offset(pOut.x, pOut.y), strokeWidth = 3.2f, cap = StrokeCap.Round)
            }
            if (pOut != null && pTgtAir != null) {
                drawCircle(Color(0xFFE040FB), radius = 6.5f, center = Offset(pOut.x, pOut.y))
                drawLine(Color(0xEEFFCA28), Offset(pOut.x, pOut.y), Offset(pTgtAir.x, pTgtAir.y), strokeWidth = 3.2f, cap = StrokeCap.Round)
            }
        }
    }

    // 4. Draw 3D Animated Wind Streamline Arrows
    if (showWindVectors && weather.windSpeedKmh >= 3.0) {
        val windToRad = Math.toRadians((weather.windFromDeg + 180.0) % 360.0).toFloat()
        val windDir = Vec3(sin(windToRad), 0f, cos(windToRad))
        val windPerp = Vec3(cos(windToRad), 0f, -sin(windToRad))
        val arrowLen = (24f + weather.windSpeedKmh.toFloat() * 0.9f).coerceIn(24f, 65f)
        val windColor = when {
            weather.windGustKmh >= 42.0 -> Color(0xCCFF7043)
            weather.windSpeedKmh >= 22.0 -> Color(0xCCE1F5FE)
            else -> Color(0x99B3E5FC)
        }
        val travel = ((flight.simTimeSec * (weather.windSpeedKmh.toFloat() * 0.9f)) % 60f) - 30f
        for (lane in -2..2) {
            val basePt = planeVisPos + windPerp * (lane * 28f) + windDir * travel + Vec3(0f, 8f, 0f)
            val tailP = project(basePt - windDir * (arrowLen * 0.5f))
            val tipP = project(basePt + windDir * (arrowLen * 0.5f))
            if (tailP != null && tipP != null) {
                drawLine(windColor, Offset(tailP.x, tailP.y), Offset(tipP.x, tipP.y), strokeWidth = 2.4f, cap = StrokeCap.Round)
                val dx2 = tipP.x - tailP.x
                val dy2 = tipP.y - tailP.y
                val len2 = hypot(dx2.toDouble(), dy2.toDouble()).toFloat().coerceAtLeast(1f)
                val ux = dx2 / len2
                val uy = dy2 / len2
                val headSize = 8f
                val leftWing = Offset(tipP.x - ux * headSize - uy * headSize * 0.55f, tipP.y - uy * headSize + ux * headSize * 0.55f)
                val rightWing = Offset(tipP.x - ux * headSize + uy * headSize * 0.55f, tipP.y - uy * headSize - ux * headSize * 0.55f)
                drawLine(windColor, Offset(tipP.x, tipP.y), leftWing, strokeWidth = 2.2f, cap = StrokeCap.Round)
                drawLine(windColor, Offset(tipP.x, tipP.y), rightWing, strokeWidth = 2.2f, cap = StrokeCap.Round)
            }
        }
    }

    // 5. Draw 3D Waypoint Pillars & Connected Flight Route
    for (i in wps.indices) {
        val wp = wps[i]
        val wpGroundY = scaledGroundY(wp.groundY)
        val wpAirPos = scaledAirPos(wp.pos, wp.groundY)
        val groundP = project(Vec3(wp.pos.x, wpGroundY, wp.pos.z))
        val airP = project(wpAirPos)
        val isS2 = wp.action == "STAGE2_HANDOFF"
        val isMapLoiter = wp.action == "S2_LOITER"
        val isTarget = i == flight.targetWpIdx
        val pillarColor = when {
            isS2 -> Color(0xFFFF7043)
            isMapLoiter -> Color(0xFF69F0AE)
            isTarget -> Color(0xFFFFEE58)
            else -> Color(0xFF4DD0E1)
        }

        if (isS2) {
            val gateColor = if (flight.s2HandoffReached) Color(0xFF66BB6A) else Color(0xFFFF9100)
            val gateRing = (0 until 16).map { k ->
                val a = k * (2f * PI.toFloat() / 16f)
                Vec3(wp.pos.x + cos(a) * 30f, wpGroundY + 1.8f, wp.pos.z + sin(a) * 30f)
            }
            drawPoly3D(gateRing, gateColor.copy(alpha = 0.16f), gateColor.copy(alpha = 0.85f), strokeW = 2.0f)

            // Draw 3D airborne Custom S2 Loiter Path (or Auto Snake) around S2 WP!
            val snakeAltM = approachConfig.handoffAltM.toFloat()
            val prevNavWp = ((i - 1) downTo 0).firstOrNull { wps[it].action != "S2_LOITER" }?.let { wps[it] } ?: wps.first()
            val previewHdg = if (flight.s2LoiterActive) flight.s2ApproachHdgRad else atan2(wp.pos.x - prevNavWp.pos.x, wp.pos.z - prevNavWp.pos.z)
            val customPreviewPts = if (s2LoiterMode == S2LoiterMode.CUSTOM) {
                resolveCustomLoiterWorldPoints(
                    wps = wps,
                    s2Wp = wp,
                    approachHdgRad = previewHdg,
                    customOffsets = customLoiterOffsets,
                    handoffAltM = snakeAltM,
                    grid = grid
                )
            } else {
                emptyList()
            }
            val snakePts = when {
                s2LoiterMode == S2LoiterMode.CUSTOM && customPreviewPts.isNotEmpty() -> customPreviewPts
                flight.s2SnakeWaypoints.isNotEmpty() -> flight.s2SnakeWaypoints
                else -> buildS2SnakeSearchPath(
                    center = Vec3(wp.pos.x, wp.groundY + snakeAltM, wp.pos.z),
                    approachHdgRad = previewHdg,
                    handoffAltM = snakeAltM,
                    searchRadiusM = approachConfig.loiterRadiusM.toFloat().coerceIn(35f, 150f),
                    cruiseSpeedMs = flight.airspeedMs.coerceIn(12f, 32f),
                    isMultirotor = frameType.isMultirotor
                )
            }
            val snakeActive = flight.s2LoiterActive && flight.detectStage == SimDetectStage.DUAL_SCAN
            val isCustomDraw = s2LoiterMode == S2LoiterMode.CUSTOM && customPreviewPts.isNotEmpty()
            val snakeBaseCol = if (snakeActive) Color(0xEE00E676) else if (isCustomDraw) Color(0xBB69F0AE) else Color(0x5580DEEA)
            for (k in snakePts.indices) {
                val aPt = snakePts[k]
                val bPt = snakePts[(k + 1) % snakePts.size]
                val aGnd = grid?.let { sampleGridHeight(it, aPt.x, aPt.z) } ?: wp.groundY
                val bGnd = grid?.let { sampleGridHeight(it, bPt.x, bPt.z) } ?: wp.groundY
                val pA = project(scaledAirPos(aPt, aGnd))
                val pB = project(scaledAirPos(bPt, bGnd))
                if (pA != null && pB != null) {
                    val isCurLeg = snakeActive && ((k + 1) % snakePts.size == flight.s2SnakeWpIdx)
                    drawLine(
                        color = if (isCurLeg) Color(0xFFFFEA00) else snakeBaseCol,
                        start = Offset(pA.x, pA.y),
                        end = Offset(pB.x, pB.y),
                        strokeWidth = if (isCurLeg) 3.2f else if (snakeActive || isCustomDraw) 2.2f else 1.3f,
                        cap = StrokeCap.Round
                    )
                }
                // Draw vertical ground drop pillars & vertex markers for editable Custom Loiter Points!
                if (isCustomDraw && pA != null) {
                    val pAGnd = project(Vec3(aPt.x, scaledGroundY(aGnd), aPt.z))
                    val isSelCustom = customLoiterOffsets.isNotEmpty() && k == selectedLoiterPtIdx.coerceIn(0, customLoiterOffsets.lastIndex)
                    val ptCol = when {
                        snakeActive && k == flight.s2SnakeWpIdx -> Color(0xFFFFEA00)
                        isSelCustom -> Color(0xFFFFAB40)
                        else -> Color(0xFF69F0AE)
                    }
                    if (pAGnd != null) {
                        drawLine(ptCol.copy(alpha = 0.55f), Offset(pAGnd.x, pAGnd.y), Offset(pA.x, pA.y), strokeWidth = 1.6f)
                        drawCircle(ptCol.copy(alpha = 0.55f), radius = 3.2f, center = Offset(pAGnd.x, pAGnd.y))
                    }
                    drawCircle(ptCol, radius = if (isSelCustom || (snakeActive && k == flight.s2SnakeWpIdx)) 6.0f else 4.2f, center = Offset(pA.x, pA.y))
                } else if (snakeActive && k == flight.s2SnakeWpIdx && pA != null) {
                    drawCircle(Color(0xFFFFEA00), radius = 5.0f, center = Offset(pA.x, pA.y))
                }
            }
        }
        if (groundP != null && airP != null) {
            drawLine(pillarColor.copy(alpha = 0.7f), Offset(groundP.x, groundP.y), Offset(airP.x, airP.y), strokeWidth = 2.6f)
            drawCircle(pillarColor.copy(alpha = 0.55f), radius = 4.5f, center = Offset(groundP.x, groundP.y))
        }
        if (airP != null) {
            drawCircle(pillarColor, radius = if (isTarget) 8.5f else 6f, center = Offset(airP.x, airP.y))
        }

        if (!isMapLoiter) {
            val nextNavIdx = ((i + 1) until wps.size).firstOrNull { wps[it].action != "S2_LOITER" }
            if (nextNavIdx != null) {
                val nextWp = wps[nextNavIdx]
                val nextAirP = project(scaledAirPos(nextWp.pos, nextWp.groundY))
                if (airP != null && nextAirP != null) {
                    drawLine(Color(0xDD00E5FF), Offset(airP.x, airP.y), Offset(nextAirP.x, nextAirP.y), strokeWidth = 3.2f, cap = StrokeCap.Round)
                }
            }
        }
    }

    // 5b. Draw Predictive Turn-Lead Carrot & Pre-Bank Cue when deflecting early for an upcoming corner
    flight.predictiveCarrotPos?.let { carrot ->
        val cGnd = grid?.let { sampleGridHeight(it, carrot.x, carrot.z) } ?: planeGround
        val carrotP = project(scaledAirPos(carrot, cGnd))
        val acP = project(planeVisPos)
        if (carrotP != null && acP != null) {
            val leadCol = if (flight.isPreBankingTurn) Color(0xEEFFAB40) else Color(0x664DD0E1)
            drawLine(leadCol, Offset(acP.x, acP.y), Offset(carrotP.x, carrotP.y), strokeWidth = if (flight.isPreBankingTurn) 2.2f else 1.2f, cap = StrokeCap.Round)
            drawCircle(leadCol, radius = if (flight.isPreBankingTurn) 5.5f else 3.5f, center = Offset(carrotP.x, carrotP.y))
        }
    }

    // 6. Draw Aircraft Flight Trail
    if (flight.trail.size >= 2) {
        for (i in 1 until flight.trail.size) {
            val pA = flight.trail[i - 1]
            val pB = flight.trail[i]
            val gA = grid?.let { sampleGridHeight(it, pA.x, pA.z) } ?: 0f
            val gB = grid?.let { sampleGridHeight(it, pB.x, pB.z) } ?: 0f
            val a = project(scaledAirPos(pA, gA))
            val b = project(scaledAirPos(pB, gB))
            if (a != null && b != null) {
                val alpha = (i.toFloat() / flight.trail.size) * 0.85f
                drawLine(Color(0xFFFFCA28).copy(alpha = alpha), Offset(a.x, a.y), Offset(b.x, b.y), strokeWidth = 2.8f)
            }
        }
    }

    // 7. Draw Ground Shadow & Crab Heading Vector
    val shadowP = project(Vec3(flight.pos.x, scaledGroundY(planeGround), flight.pos.z))
    val planeCenterP = project(planeVisPos)
    if (flight.detectStage == SimDetectStage.STALL_CRASH) {
        val crashY = scaledGroundY(planeGround) + 1.2f
        val crashRing = (0 until 14).map { k ->
            val a = k * (2f * PI.toFloat() / 14f)
            Vec3(flight.pos.x + cos(a) * 14f, crashY, flight.pos.z + sin(a) * 14f)
        }
        drawPoly3D(crashRing, Color(0x55FF1744), Color(0xFFFF5252), strokeW = 2.6f)
        val x1 = project(Vec3(flight.pos.x - 10f, crashY + 0.5f, flight.pos.z - 10f))
        val x2 = project(Vec3(flight.pos.x + 10f, crashY + 0.5f, flight.pos.z + 10f))
        val x3 = project(Vec3(flight.pos.x - 10f, crashY + 0.5f, flight.pos.z + 10f))
        val x4 = project(Vec3(flight.pos.x + 10f, crashY + 0.5f, flight.pos.z - 10f))
        if (x1 != null && x2 != null) drawLine(Color(0xFFFF5252), Offset(x1.x, x1.y), Offset(x2.x, x2.y), strokeWidth = 3.0f)
        if (x3 != null && x4 != null) drawLine(Color(0xFFFF5252), Offset(x3.x, x3.y), Offset(x4.x, x4.y), strokeWidth = 3.0f)
    }
    if (shadowP != null && planeCenterP != null) {
        drawLine(Color(0x88FFFFFF), Offset(shadowP.x, shadowP.y), Offset(planeCenterP.x, planeCenterP.y), strokeWidth = 1.6f)
        drawCircle(Color(0xBB000000), radius = 7.5f, center = Offset(shadowP.x, shadowP.y))
    }

    if (abs(flight.crabDeg) >= 2.0f && planeCenterP != null) {
        val noseTip = project(planeVisPos + Vec3(sin(flight.headingRad), 0f, cos(flight.headingRad)) * 22f)
        val trackTip = project(planeVisPos + Vec3(sin(flight.trackRad), 0f, cos(flight.trackRad)) * 26f)
        if (trackTip != null) {
            drawLine(Color(0xCC00E5FF), Offset(planeCenterP.x, planeCenterP.y), Offset(trackTip.x, trackTip.y), strokeWidth = 2.5f)
        }
        if (noseTip != null) {
            drawLine(Color(0xEEFFCA28), Offset(planeCenterP.x, planeCenterP.y), Offset(noseTip.x, noseTip.y), strokeWidth = 2.5f)
        }
    }

    // 8. Draw Frame-Specific 3D Aircraft + Animated Control Surfaces
    val planeScale = if (camMode == SimCamMode.CHASE) 1.0f else (routeSpan / 260f).coerceIn(1.0f, 3.2f)
    fun localToWorld(lx: Float, ly: Float, lz: Float): Vec3 {
        val sx = lx * planeScale
        val sy = ly * planeScale
        val sz = lz * planeScale

        val cr = cos(flight.rollRad)
        val sr = sin(flight.rollRad)
        val x1 = sx * cr + sy * sr
        val y1 = -sx * sr + sy * cr
        val z1 = sz

        val cp = cos(flight.pitchRad)
        val sp = sin(flight.pitchRad)
        val x2 = x1
        val y2 = y1 * cp + z1 * sp
        val z2 = -y1 * sp + z1 * cp

        val cyw = cos(flight.headingRad)
        val syw = sin(flight.headingRad)
        val wx = x2 * cyw + z2 * syw
        val wy = y2
        val wz = -x2 * syw + z2 * cyw

        return planeVisPos + Vec3(wx, wy, wz)
    }

    if (testedAirframe != null && (testedAirframe.simTris.isNotEmpty() || testedAirframe.movingSurfaces.isNotEmpty()) && frameType != FrameType.QUADROTOR) {
        val refHalf = max(testedAirframe.halfSpanM, testedAirframe.halfLenM).coerceAtLeast(0.12f)
        val meshWorldScale = 8.4f / refHalf
        val lightDir = Vec3(0.42f, 0.85f, 0.35f).normalized()
        val flexRatio = (flight.liveLoadG / testedAirframe.maxSafeG.toFloat().coerceAtLeast(1.5f)).coerceIn(0f, 1.4f)
        val wingFlexUnits = (flexRatio * 0.95f).coerceIn(0f, 1.4f)

        val totalEstTris = testedAirframe.simTris.size + testedAirframe.movingSurfaces.sumOf { it.tris.size }
        val simTris = ArrayList<SimCadTri>(totalEstTris)

        fun xformRigid(v: Vec3f): Vec3 {
            val sf = (abs(v.x) / testedAirframe.halfSpanM.coerceAtLeast(0.08f)).coerceIn(0f, 1.2f)
            val flexY = wingFlexUnits * sf * sf
            return localToWorld(v.x * meshWorldScale, v.y * meshWorldScale + flexY, v.z * meshWorldScale)
        }

        fun pushProjectedTri(wa: Vec3, wb: Vec3, wc: Vec3, baseCol: Color, triAlpha: Float = 0.97f) {
            val pa = project(wa) ?: return
            val pb = project(wb) ?: return
            val pc = project(wc) ?: return
            val n = (wb - wa).cross(wc - wa).normalized()
            val shade = (0.38f + 0.62f * abs(n.dot(lightDir))).coerceIn(0.30f, 1.0f)
            val shaded = Color(
                red = (baseCol.red * shade).coerceIn(0f, 1f),
                green = (baseCol.green * shade).coerceIn(0f, 1f),
                blue = (baseCol.blue * shade).coerceIn(0f, 1f),
                alpha = triAlpha
            )
            val depth = (pa.depth + pb.depth + pc.depth) / 3f
            simTris.add(SimCadTri(Offset(pa.x, pa.y), Offset(pb.x, pb.y), Offset(pc.x, pc.y), depth, shaded))
        }

        val hasTailRig = testedAirframe.tailMechanismRig != null && showTailXRay

        // 1. Rigid body triangles (fuselage shell goes translucent when Tail X-Ray is enabled!)
        for (tri in testedAirframe.simTris) {
            val baseCol = when {
                flight.detectStage == SimDetectStage.STALL_CRASH || flight.stallActive || flight.isOverGWarning -> Color(0xFFEF5350)
                flight.isStallWarning -> Color(0xFFFFA726)
                flight.detectStage == SimDetectStage.NET_CAPTURED -> if (flight.flightTestFailed) Color(0xFFEF5350) else Color(0xFF66BB6A)
                tri.partTag == 1 -> Color(0xFFECEFF1)
                tri.partTag == 2 -> Color(0xFFFFB74D)
                else -> Color(0xFF42A5F5)
            }
            val aVal = if (hasTailRig && tri.partTag == 1) 0.28f else 0.97f
            pushProjectedTri(xformRigid(tri.a), xformRigid(tri.b), xformRigid(tri.c), baseCol, triAlpha = aVal)
        }

        // 2. Live Hinged Moving Surfaces (rotated in real-time from CH2/CH3/CH4/CH5/Flaps/Throttle!)
        val ch2Norm = ((flight.ch2Pwm - 1500f) / 500f).coerceIn(-1f, 1f)
        val ch3Norm = ((flight.ch3Pwm - 1500f) / 500f).coerceIn(-1f, 1f)
        val ch4Norm = ((flight.ch4Pwm - 1500f) / 500f).coerceIn(-1f, 1f)
        val flapNorm = if (showWingFlaps) (flapDeployPct / 100f).coerceIn(0f, 1f) else 0f

        for (surf in testedAirframe.movingSurfaces) {
            val angleRad = when (surf.role) {
                ControlSurfaceRole.PROPELLER -> flight.rotorSpinRad
                ControlSurfaceRole.LEFT_ELEVON -> ch2Norm * surf.maxDeflectRad
                ControlSurfaceRole.RIGHT_ELEVON -> ch3Norm * surf.maxDeflectRad
                ControlSurfaceRole.LEFT_AILERON -> ch2Norm * surf.maxDeflectRad
                ControlSurfaceRole.RIGHT_AILERON -> -ch2Norm * surf.maxDeflectRad
                ControlSurfaceRole.ELEVATOR -> ch3Norm * surf.maxDeflectRad
                ControlSurfaceRole.RUDDER -> ch4Norm * surf.maxDeflectRad
                ControlSurfaceRole.LEFT_FLAP, ControlSurfaceRole.RIGHT_FLAP -> flapNorm * surf.maxDeflectRad
                ControlSurfaceRole.FIXED -> 0f
            } * if (surf.invertDeflect && surf.role != ControlSurfaceRole.PROPELLER) -1f else 1f

            val surfCol = when (surf.role) {
                ControlSurfaceRole.LEFT_ELEVON, ControlSurfaceRole.LEFT_AILERON -> Color(0xFFFF7043)
                ControlSurfaceRole.RIGHT_ELEVON, ControlSurfaceRole.RIGHT_AILERON -> Color(0xFF66BB6A)
                ControlSurfaceRole.LEFT_FLAP, ControlSurfaceRole.RIGHT_FLAP -> Color(0xFFFFCA28)
                ControlSurfaceRole.ELEVATOR, ControlSurfaceRole.RUDDER -> Color(0xFFFFAB40)
                ControlSurfaceRole.PROPELLER -> if (flight.motorCutActive) Color(0xFF90A4AE) else Color(0xFFFFEE58)
                ControlSurfaceRole.FIXED -> Color(0xFF42A5F5)
            }

            for (tri in surf.tris) {
                val ra = rotateAroundAxis(tri.a, surf.hingePivot, surf.hingeAxis, angleRad)
                val rb = rotateAroundAxis(tri.b, surf.hingePivot, surf.hingeAxis, angleRad)
                val rc = rotateAroundAxis(tri.c, surf.hingePivot, surf.hingeAxis, angleRad)
                pushProjectedTri(xformRigid(ra), xformRigid(rb), xformRigid(rc), surfCol)
            }
        }

        // 3. Live MC-01P90 Dual-Servo Taileron Rig (SDS2101 servos, rotating horns, articulated pushrods & torque shafts!)
        val tailRigFrame = testedAirframe.tailMechanismRig?.let { rig ->
            buildTailMechanismFrame(
                cfg = rig.config,
                centerOffsetMm = rig.centerOffsetMm,
                leftCmdNorm = ch2Norm,
                rightCmdNorm = ch3Norm,
                fitsInBay = true
            )
        }
        if (tailRigFrame != null && showTailXRay) {
            for (sTri in tailRigFrame.servoBodyTris) {
                pushProjectedTri(xformRigid(sTri.a), xformRigid(sTri.b), xformRigid(sTri.c), Color(0xFF263238), triAlpha = 0.98f)
            }
        }

        simTris.sortByDescending { it.depth }
        for (st in simTris) {
            val path = Path().apply {
                moveTo(st.p0.x, st.p0.y)
                lineTo(st.p1.x, st.p1.y)
                lineTo(st.p2.x, st.p2.y)
                close()
            }
            drawPath(path, color = st.fill)
            drawPath(path, color = st.fill, style = Stroke(width = 0.65f))
        }

        if (tailRigFrame != null && showTailXRay) {
            for (ln in tailRigFrame.lines) {
                val pA = project(xformRigid(ln.a)) ?: continue
                val pB = project(xformRigid(ln.b)) ?: continue
                val (col, w) = when (ln.kind) {
                    0 -> Color(0x8869F0AE) to 1.3f
                    1 -> Color(0xCCFF5252) to 1.8f
                    2 -> Color(0xFFFF7043) to 2.8f
                    3 -> Color(0xFF69F0AE) to 2.8f
                    4 -> Color(0xFFFFEA00) to 2.2f
                    5 -> Color(0xFF00E5FF) to 2.4f
                    else -> Color(0xFFE0E0E0) to 2.6f
                }
                drawLine(col, Offset(pA.x, pA.y), Offset(pB.x, pB.y), strokeWidth = w, cap = StrokeCap.Round)
            }
        }
        return
    }

    if (frameType == FrameType.QUADROTOR) {
        val arms = listOf(
            Pair(localToWorld(-4.6f, 0f, 4.6f), localToWorld(4.6f, 0f, -4.6f)),
            Pair(localToWorld(4.6f, 0f, 4.6f), localToWorld(-4.6f, 0f, -4.6f))
        )
        arms.forEach { (a, b) ->
            val pa = project(a)
            val pb = project(b)
            if (pa != null && pb != null) {
                drawLine(Color(0xFFECEFF1), Offset(pa.x, pa.y), Offset(pb.x, pb.y), strokeWidth = 5f, cap = StrokeCap.Round)
            }
        }
        val body = listOf(
            localToWorld(0f, 0.5f, 3.0f),
            localToWorld(2.0f, 0.3f, 0.6f),
            localToWorld(1.5f, 0.2f, -2.2f),
            localToWorld(-1.5f, 0.2f, -2.2f),
            localToWorld(-2.0f, 0.3f, 0.6f)
        )
        drawPoly3D(body, Color(0xEE42A5F5), Color.White)

        val rotorCenters = listOf(
            Triple(-4.6f, 0.6f, 4.6f),
            Triple(4.6f, 0.6f, 4.6f),
            Triple(-4.6f, 0.6f, -4.6f),
            Triple(4.6f, 0.6f, -4.6f)
        )
        rotorCenters.forEachIndexed { idx, (rx, ry, rz) ->
            val isFront = rz > 0f
            val discColor = if (isFront) Color(0x66FF7043) else Color(0x6666BB6A)
            val ringPts = (0 until 10).map { k ->
                val ang = k * (2f * PI.toFloat() / 10f)
                localToWorld(rx + cos(ang) * 2.4f, ry, rz + sin(ang) * 2.4f)
            }
            drawPoly3D(ringPts, discColor, Color.White.copy(alpha = 0.8f))
            val bladeAng = flight.rotorSpinRad * if (idx % 2 == 0) 1f else -1f
            val b1 = project(localToWorld(rx + cos(bladeAng) * 2.3f, ry + 0.1f, rz + sin(bladeAng) * 2.3f))
            val b2 = project(localToWorld(rx - cos(bladeAng) * 2.3f, ry + 0.1f, rz - sin(bladeAng) * 2.3f))
            if (b1 != null && b2 != null) {
                drawLine(Color.White, Offset(b1.x, b1.y), Offset(b2.x, b2.y), strokeWidth = 2.4f)
            }
        }
        return
    }

    val leftWing = listOf(
        localToWorld(-0.9f, 0f, 2.2f),
        localToWorld(-8.5f, 0.3f, -1.2f),
        localToWorld(-8.5f, 0.3f, -3.0f),
        localToWorld(-0.9f, 0f, -1.8f)
    )
    val rightWing = listOf(
        localToWorld(0.9f, 0f, 2.2f),
        localToWorld(8.5f, 0.3f, -1.2f),
        localToWorld(8.5f, 0.3f, -3.0f),
        localToWorld(0.9f, 0f, -1.8f)
    )
    val wingFillColor = when {
        flight.detectStage == SimDetectStage.STALL_CRASH || flight.stallActive -> Color(0xEEEF5350)
        flight.isStallWarning -> Color(0xEEFFA726)
        else -> Color(0xEE42A5F5)
    }
    drawPoly3D(leftWing, wingFillColor, Color.White)
    drawPoly3D(rightWing, wingFillColor, Color.White)

    if (showWingFlaps) {
        val flapDrop = -(abs(flight.ch5Pwm - 1500f) / 400f).coerceIn(0f, 1f) * 1.4f
        drawPoly3D(
            listOf(
                localToWorld(-1.2f, 0f, -1.8f),
                localToWorld(-5.0f, 0.2f, -2.4f),
                localToWorld(-5.0f, 0.2f + flapDrop, -3.6f),
                localToWorld(-1.2f, flapDrop, -3.0f)
            ),
            Color(0xEEFFB74D),
            Color.White
        )
        drawPoly3D(
            listOf(
                localToWorld(1.2f, 0f, -1.8f),
                localToWorld(5.0f, 0.2f, -2.4f),
                localToWorld(5.0f, 0.2f + flapDrop, -3.6f),
                localToWorld(1.2f, flapDrop, -3.0f)
            ),
            Color(0xEEFF8A65),
            Color.White
        )
    }

    val fuselage = listOf(
        localToWorld(0f, 0.2f, 7.5f),
        localToWorld(1.1f, 0f, 2.5f),
        localToWorld(0.8f, 0f, -6.5f),
        localToWorld(-0.8f, 0f, -6.5f),
        localToWorld(-1.1f, 0f, 2.5f)
    )
    drawPoly3D(fuselage, Color(0xF5ECEFF1), Color(0xFF263238))

    when (frameType) {
        FrameType.FLYING_WING -> {
            val leftDeflY = ((flight.ch2Pwm - 1500f) / 500f) * 1.4f
            val rightDeflY = ((flight.ch3Pwm - 1500f) / 500f) * 1.4f
            drawPoly3D(
                listOf(
                    localToWorld(-0.8f, 0.1f, -5.0f),
                    localToWorld(-4.2f, 0.6f, -6.0f),
                    localToWorld(-4.2f, 0.6f + leftDeflY, -7.6f),
                    localToWorld(-0.8f, 0.1f + leftDeflY, -7.0f)
                ),
                Color(0xEEFF7043),
                Color.White
            )
            drawPoly3D(
                listOf(
                    localToWorld(0.8f, 0.1f, -5.0f),
                    localToWorld(4.2f, 0.6f, -6.0f),
                    localToWorld(4.2f, 0.6f + rightDeflY, -7.6f),
                    localToWorld(0.8f, 0.1f + rightDeflY, -7.0f)
                ),
                Color(0xEE66BB6A),
                Color.White
            )
            drawPoly3D(
                listOf(
                    localToWorld(0f, 0.2f, -4.0f),
                    localToWorld(0f, 2.6f, -6.8f),
                    localToWorld(0f, 0.2f, -7.0f)
                ),
                Color(0xEEFFCA28),
                Color.White
            )
        }

        FrameType.STANDARD_PLANE -> {
            val ailDefl = ((flight.ch2Pwm - 1500f) / 500f) * 1.2f
            drawPoly3D(
                listOf(
                    localToWorld(-5.2f, 0.2f, -2.4f),
                    localToWorld(-8.3f, 0.3f, -3.0f),
                    localToWorld(-8.3f, 0.3f + ailDefl, -4.0f),
                    localToWorld(-5.2f, 0.2f + ailDefl, -3.4f)
                ),
                Color(0xEEFF7043),
                Color.White
            )
            drawPoly3D(
                listOf(
                    localToWorld(5.2f, 0.2f, -2.4f),
                    localToWorld(8.3f, 0.3f, -3.0f),
                    localToWorld(8.3f, 0.3f - ailDefl, -4.0f),
                    localToWorld(5.2f, 0.2f - ailDefl, -3.4f)
                ),
                Color(0xEEFF7043),
                Color.White
            )
            val elevDefl = ((flight.ch3Pwm - 1500f) / 500f) * 1.4f
            drawPoly3D(
                listOf(
                    localToWorld(-4.0f, 0.2f, -5.5f),
                    localToWorld(4.0f, 0.2f, -5.5f),
                    localToWorld(4.0f, 0.2f + elevDefl, -7.4f),
                    localToWorld(-4.0f, 0.2f + elevDefl, -7.4f)
                ),
                Color(0xEE66BB6A),
                Color.White
            )
            val rudDefl = ((flight.ch4Pwm - 1500f) / 500f) * 1.4f
            drawPoly3D(
                listOf(
                    localToWorld(0f, 0.2f, -4.5f),
                    localToWorld(0f, 3.0f, -6.5f),
                    localToWorld(rudDefl, 2.8f, -7.8f),
                    localToWorld(rudDefl, 0.2f, -7.5f)
                ),
                Color(0xEEFFCA28),
                Color.White
            )
        }

        FrameType.VTAIL_PLANE -> {
            val ailDefl = ((flight.ch2Pwm - 1500f) / 500f) * 1.2f
            drawPoly3D(
                listOf(
                    localToWorld(-5.2f, 0.2f, -2.4f),
                    localToWorld(-8.3f, 0.3f, -3.0f),
                    localToWorld(-8.3f, 0.3f + ailDefl, -4.0f),
                    localToWorld(-5.2f, 0.2f + ailDefl, -3.4f)
                ),
                Color(0xEE4FC3F7),
                Color.White
            )
            drawPoly3D(
                listOf(
                    localToWorld(5.2f, 0.2f, -2.4f),
                    localToWorld(8.3f, 0.3f, -3.0f),
                    localToWorld(8.3f, 0.3f - ailDefl, -4.0f),
                    localToWorld(5.2f, 0.2f - ailDefl, -3.4f)
                ),
                Color(0xEE4FC3F7),
                Color.White
            )
            val lVDefl = ((flight.ch3Pwm - 1500f) / 500f) * 1.3f
            val rVDefl = ((flight.ch4Pwm - 1500f) / 500f) * 1.3f
            drawPoly3D(
                listOf(
                    localToWorld(-0.4f, 0.2f, -5.0f),
                    localToWorld(-3.4f, 2.9f, -6.2f),
                    localToWorld(-3.4f + lVDefl * 0.6f, 2.9f + lVDefl * 0.6f, -7.8f),
                    localToWorld(-0.4f + lVDefl * 0.6f, 0.2f + lVDefl * 0.6f, -7.0f)
                ),
                Color(0xEE66BB6A),
                Color.White
            )
            drawPoly3D(
                listOf(
                    localToWorld(0.4f, 0.2f, -5.0f),
                    localToWorld(3.4f, 2.9f, -6.2f),
                    localToWorld(3.4f - rVDefl * 0.6f, 2.9f + rVDefl * 0.6f, -7.8f),
                    localToWorld(0.4f - rVDefl * 0.6f, 0.2f + rVDefl * 0.6f, -7.0f)
                ),
                Color(0xEEFFB74D),
                Color.White
            )
        }

        FrameType.QUADROTOR -> Unit
    }
}

private fun sampleGridHeight(grid: TerrainGrid, x: Float, z: Float): Float {
    val fx = ((x - grid.minX) / (grid.maxX - grid.minX).coerceAtLeast(1f)).coerceIn(0f, 1f)
    val fz = ((z - grid.minZ) / (grid.maxZ - grid.minZ).coerceAtLeast(1f)).coerceIn(0f, 1f)
    val ix = (fx * (grid.size - 1)).roundToInt().coerceIn(0, grid.size - 1)
    val iz = (fz * (grid.size - 1)).roundToInt().coerceIn(0, grid.size - 1)
    return grid.heights[iz * grid.size + ix]
}

private fun wrapPi(angle: Float): Float {
    var a = angle
    while (a > PI.toFloat()) a -= (2.0 * PI).toFloat()
    while (a < -PI.toFloat()) a += (2.0 * PI).toFloat()
    return a
}
