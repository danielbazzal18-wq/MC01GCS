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
import androidx.compose.ui.graphics.Brush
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
import com.mc01.gcs.api.ComputerApiClient
import com.mc01.gcs.api.FlightWeather
import com.mc01.gcs.api.FrameType
import com.mc01.gcs.api.TelemetryPacket
import com.mc01.gcs.api.Waypoint
import com.mc01.gcs.api.WeatherAdjustmentPayload
import kotlinx.coroutines.delay
import java.io.File
import kotlin.math.*

private enum class SimCamMode(val label: String) {
    CHASE("Chase"),
    ORBIT("Orbit"),
    OVERVIEW("Top 3D")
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
    val ch2Pwm: Int = 1500,
    val ch3Pwm: Int = 1500,
    val ch4Pwm: Int = 1500,
    val ch5Pwm: Int = 1500,
    val trail: List<Vec3> = emptyList()
)

private data class ProjectedPoint(val x: Float, val y: Float, val depth: Float)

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
    onLoadDemoWaypoints: () -> Unit,
    onStatus: (String) -> Unit
) {
    var camMode by remember { mutableStateOf(SimCamMode.CHASE) }
    var isPlaying by remember { mutableStateOf(false) }
    var loopRoute by remember { mutableStateOf(true) }
    var airspeedMs by remember(frameType) { mutableFloatStateOf(frameType.baseCruiseMs.toFloat()) }
    var simSpeed by remember { mutableFloatStateOf(1f) }
    var invertPitch by remember { mutableStateOf(false) }
    var invertRoll by remember { mutableStateOf(false) }
    var rightPanelTab by remember { mutableIntStateOf(0) } // 0 = Weather & Adjust, 1 = Flight & Servos

    // Optional Wing Flaps
    var wingFlapsEnabled by remember { mutableStateOf(false) }
    var flapDeployPct by remember { mutableFloatStateOf(0f) }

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
        if (wps.isEmpty()) {
            flight = SimFlightState()
            return
        }
        val start = wps.first()
        val next = wps.getOrNull(1) ?: start
        val initTrack = atan2(next.pos.x - start.pos.x, next.pos.z - start.pos.z)
        val dist = hypot((next.pos.x - start.pos.x).toDouble(), (next.pos.z - start.pos.z).toDouble()).toFloat()
        val initAirspeed = if (weatherAutoAdjust) {
            (airspeedMs + weatherAdjustments.gust_margin_ms.toFloat()).coerceIn(10f, 32f)
        } else {
            airspeedMs
        }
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
            targetWpIdx = if (wps.size > 1) 1 else 0,
            distToTargetM = dist,
            stage2Active = false,
            ch2Pwm = 1500,
            ch3Pwm = 1500,
            ch4Pwm = 1500,
            ch5Pwm = 1500,
            trail = listOf(start.pos)
        )
    }

    LaunchedEffect(waypoints, offlineMapFile, offlineDemFile, mapRevision) {
        if (waypoints.isEmpty()) {
            simWaypoints = emptyList()
            terrainGrid = null
            satTextureBitmap?.recycle()
            satTextureBitmap = null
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
    val latestLoop by rememberUpdatedState(loopRoute)
    val latestAirspeed by rememberUpdatedState(airspeedMs)
    val latestSimSpeed by rememberUpdatedState(simSpeed)
    val latestInvertPitch by rememberUpdatedState(invertPitch)
    val latestInvertRoll by rememberUpdatedState(invertRoll)
    val latestFlapsEnabled by rememberUpdatedState(wingFlapsEnabled)
    val latestFlapPct by rememberUpdatedState(flapDeployPct)
    val latestWeather by rememberUpdatedState(weather)
    val latestWeatherAdj by rememberUpdatedState(weatherAdjustments)
    val latestAutoAdjust by rememberUpdatedState(weatherAutoAdjust)
    val latestLiveServo by rememberUpdatedState(liveServoEnabled && propRemovedConfirmed && !telemetry.fc.armed)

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
            val target = wps[targetIdx]

            val dx = target.pos.x - cur.pos.x
            val dz = target.pos.z - cur.pos.z
            val desiredTrackRad = atan2(dx, dz)
            val desiredTrackDeg = ((Math.toDegrees(desiredTrackRad.toDouble()) + 360.0) % 360.0)

            // Wind vector in world X (East) / Z (North): wind blows TOWARD (windFromDeg + 180)
            val wxState = latestWeather
            val windBlowToRad = Math.toRadians((wxState.windFromDeg + 180.0) % 360.0).toFloat()
            val windSpeedMs = (wxState.windSpeedKmh / 3.6).toFloat()
            val gustSpreadMs = ((wxState.windGustKmh - wxState.windSpeedKmh).coerceAtLeast(0.0) / 3.6).toFloat()
            val gustWave = (sin((simT * 1.7f).toDouble()) * 0.55 + sin((simT * 3.9f).toDouble()) * 0.45).toFloat()
            val instWindMs = (windSpeedMs + gustSpreadMs * 0.45f * gustWave).coerceAtLeast(0f)
            val windVx = sin(windBlowToRad) * instWindMs
            val windVz = cos(windBlowToRad) * instWindMs

            // Effective target airspeed (raises automatically by gust margin when Auto-Adjust is ON)
            val effAirspeed = if (latestAutoAdjust) {
                (latestAirspeed + latestWeatherAdj.gust_margin_ms.toFloat()).coerceIn(
                    if (latestFrame.isMultirotor) 6f else 12f,
                    if (latestFrame.isMultirotor) 22f else 32f
                )
            } else {
                latestAirspeed
            }

            val legWind = computeLegWindComponents(desiredTrackDeg, wxState, effAirspeed.toDouble())
            val appliedCrabRad = if (latestAutoAdjust) {
                Math.toRadians(legWind.crabAngleDeg).toFloat()
            } else {
                0f
            }
            val commandedHeading = wrapPi(desiredTrackRad + appliedCrabRad)
            val headingErr = wrapPi(commandedHeading - cur.headingRad)
            val altErr = target.pos.y - cur.pos.y

            // Turbulence buffeting (damped when Computer Auto-Adjust Dynamic High gain is active)
            val turbIntensity = when (wxState.turbulenceLevel) {
                "SEVERE" -> 1.0f
                "MODERATE" -> 0.60f
                "LIGHT" -> 0.28f
                else -> 0.06f
            }
            val dampingFactor = if (latestAutoAdjust) 0.42f else 1.0f
            val turbRoll = (sin((simT * 5.3f).toDouble()) * 0.6 + sin((simT * 9.1f).toDouble()) * 0.4).toFloat() * 0.14f * turbIntensity * dampingFactor
            val turbPitch = (sin((simT * 4.1f + 1.3f).toDouble()) * 0.65 + cos((simT * 7.7f).toDouble()) * 0.35).toFloat() * 0.08f * turbIntensity * dampingFactor

            val newRoll: Float
            val newPitch: Float
            val newHeading: Float
            val vx: Float
            val vy: Float
            val vz: Float

            if (latestFrame.isMultirotor) {
                val maxTilt = 0.38f
                val yawRate = (headingErr * 2.2f).coerceIn(-2.0f, 2.0f)
                newHeading = wrapPi(cur.headingRad + yawRate * dt)
                val horizDist = hypot(dx.toDouble(), dz.toDouble()).toFloat().coerceAtLeast(1f)
                val cruise = effAirspeed.coerceIn(5f, 22f) * min(1f, horizDist / 25f).coerceAtLeast(0.35f)
                val desiredPitch = (-0.22f * (cruise / 15f) + turbPitch).coerceIn(-maxTilt, maxTilt)
                val desiredRoll = (headingErr * 0.45f + turbRoll).coerceIn(-maxTilt, maxTilt)
                newPitch = cur.pitchRad + (desiredPitch - cur.pitchRad) * min(1f, dt * 5f)
                newRoll = cur.rollRad + (desiredRoll - cur.rollRad) * min(1f, dt * 5f)
                val driftFactor = if (latestAutoAdjust) 0.12f else 0.55f
                vx = (dx / horizDist) * cruise + windVx * driftFactor
                vz = (dz / horizDist) * cruise + windVz * driftFactor
                vy = (altErr * 0.6f).coerceIn(-5f, 5f)
            } else {
                val maxBank = 0.72f
                val rollGain = if (latestAutoAdjust) 1.55f else 1.25f
                val desiredRoll = (headingErr * rollGain + turbRoll).coerceIn(-maxBank, maxBank)
                newRoll = cur.rollRad + (desiredRoll - cur.rollRad) * min(1f, dt * 4.8f)
                val turnRate = ((9.81f * tan(newRoll)) / effAirspeed).coerceIn(-1.45f, 1.45f)
                newHeading = wrapPi(cur.headingRad + turnRate * dt)

                val maxPitch = 0.35f
                val desiredPitch = (altErr * 0.026f + turbPitch).coerceIn(-maxPitch, maxPitch)
                newPitch = cur.pitchRad + (desiredPitch - cur.pitchRad) * min(1f, dt * 4.2f)

                val airVx = effAirspeed * cos(newPitch) * sin(newHeading)
                val airVz = effAirspeed * cos(newPitch) * cos(newHeading)
                vx = airVx + windVx
                vz = airVz + windVz
                vy = effAirspeed * sin(newPitch)
            }

            val nextX = cur.pos.x + vx * dt
            val nextZ = cur.pos.z + vz * dt
            val nextY = (cur.pos.y + vy * dt).coerceAtLeast(5f)
            val nextPos = Vec3(nextX, nextY, nextZ)
            val actualTrackRad = atan2(vx, vz)
            val actualGroundSpeed = hypot(vx.toDouble(), vz.toDouble()).toFloat()

            var nextTargetIdx = targetIdx
            val newDist = hypot((target.pos.x - nextX).toDouble(), (target.pos.z - nextZ).toDouble()).toFloat()
            val captureRadius = if (latestFrame.isMultirotor) 14f else 24f
            if (newDist < captureRadius) {
                if (targetIdx + 1 < wps.size) {
                    nextTargetIdx = targetIdx + 1
                } else if (latestLoop) {
                    nextTargetIdx = 0
                } else {
                    isPlaying = false
                }
            }

            val s2Active = wps.any { wp ->
                wp.action == "STAGE2_HANDOFF" &&
                    hypot((wp.pos.x - nextX).toDouble(), (wp.pos.z - nextZ).toDouble()) <= 150.0
            }

            // Servo PWM mixing (includes real-time turbulence counter-deflections!)
            val pNorm = (newPitch / 0.35f).coerceIn(-1f, 1f) * if (latestInvertPitch) -1f else 1f
            val rNorm = (newRoll / 0.72f).coerceIn(-1f, 1f) * if (latestInvertRoll) -1f else 1f
            val yNorm = (headingErr / 1.2f).coerceIn(-1f, 1f)
            val flapDelta = if (latestFlapsEnabled) (latestFlapPct / 100f * 400f).roundToInt() else 0

            val ch2: Int
            val ch3: Int
            val ch4: Int
            val ch5: Int

            when (latestFrame) {
                FrameType.FLYING_WING -> {
                    ch2 = (1500f + pNorm * 320f + rNorm * 320f).roundToInt().coerceIn(1000, 2000)
                    ch3 = (1500f + pNorm * 320f - rNorm * 320f).roundToInt().coerceIn(1000, 2000)
                    ch4 = (1500 + flapDelta).coerceIn(1000, 2000)
                    ch5 = (1500 - flapDelta).coerceIn(1000, 2000)
                }

                FrameType.STANDARD_PLANE -> {
                    ch2 = (1500f + rNorm * 400f).roundToInt().coerceIn(1000, 2000)
                    ch3 = (1500f + pNorm * 400f).roundToInt().coerceIn(1000, 2000)
                    ch4 = (1500f + yNorm * 360f).roundToInt().coerceIn(1000, 2000)
                    ch5 = (1500 + flapDelta).coerceIn(1000, 2000)
                }

                FrameType.VTAIL_PLANE -> {
                    ch2 = (1500f + rNorm * 400f).roundToInt().coerceIn(1000, 2000)
                    ch3 = (1500f + pNorm * 300f + yNorm * 300f).roundToInt().coerceIn(1000, 2000)
                    ch4 = (1500f + pNorm * 300f - yNorm * 300f).roundToInt().coerceIn(1000, 2000)
                    ch5 = (1500 + flapDelta).coerceIn(1000, 2000)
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
                (cur.trail + nextPos).takeLast(85)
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
                rotorSpinRad = (cur.rotorSpinRad + dt * 22f) % (2f * PI.toFloat()),
                simTimeSec = simT,
                targetWpIdx = nextTargetIdx,
                distToTargetM = newDist,
                stage2Active = s2Active,
                ch2Pwm = ch2,
                ch3Pwm = ch3,
                ch4Pwm = ch4,
                ch5Pwm = ch5,
                trail = nextTrail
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
        // Left: Interactive 3D Viewport with Sky, Drifting Clouds, Wind Vectors & Draped Sat+DEM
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
                // Sky + drifting clouds layer behind the 3D scene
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
                            "Mark at least 2 waypoints on the Map tab to simulate flight & weather impact.",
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
                            weather = weather,
                            reliefScale = demReliefScale,
                            flight = flight,
                            showWingFlaps = wingFlapsEnabled,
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
                                FilterChip(
                                    selected = demReliefScale > 1.2f,
                                    enabled = terrainGrid?.hasRealDem == true,
                                    onClick = { demReliefScale = if (demReliefScale > 1.2f) 1.0f else 2.0f },
                                    label = { Text("DEM ${if (demReliefScale > 1.2f) "2x" else "1x"}", fontSize = 10.sp) },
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
                            }
                        }
                    }

                    // Bottom-Left Flight Track Weather & Crab Pill
                    val baseElev = terrainGrid?.baseElevationM ?: 0f
                    val targetWp = simWaypoints.getOrNull(flight.targetWpIdx)
                    val crabSign = if (flight.crabDeg >= 0f) "+" else ""
                    val windTypeLabel = if (flight.headwindKmh >= 0f) {
                        "Headwind ${flight.headwindKmh.roundToInt()} km/h"
                    } else {
                        "Tailwind ${abs(flight.headwindKmh).roundToInt()} km/h"
                    }
                    Surface(
                        color = Color(0xD40A1828),
                        shape = RoundedCornerShape(10.dp),
                        border = GlassCardBorder,
                        modifier = Modifier.align(Alignment.BottomStart).padding(6.dp)
                    ) {
                        Column(modifier = Modifier.padding(horizontal = 8.dp, vertical = 5.dp)) {
                            Text(
                                text = "FLIGHT TRACK WEATHER • ${if (weatherAutoAdjust) "Auto-Crab $crabSign${fmt(flight.crabDeg.toDouble(), 1)}°" else "Auto-Adjust OFF"}",
                                color = if (weatherAutoAdjust) Color(0xFF4FC3F7) else Color(0xFFFFAB40),
                                fontSize = 10.sp,
                                fontWeight = FontWeight.Bold
                            )
                            Text(
                                text = "Crosswind ${abs(flight.crosswindKmh).roundToInt()} km/h • $windTypeLabel • " +
                                    "ALT ${(flight.pos.y + baseElev).roundToInt()}m • WP${targetWp?.seq ?: 0} (${flight.distToTargetM.roundToInt()}m)",
                                color = Color(0xFFE0F2F1),
                                fontSize = 10.sp
                            )
                        }
                    }
                }
            }
        }

        // Right: Glass Control Panel with 2 Tabs (Weather & Auto-Adjust | Flight & Servos)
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
                    horizontalArrangement = Arrangement.spacedBy(4.dp)
                ) {
                    Button(
                        onClick = {
                            if (simWaypoints.size >= 2) {
                                isPlaying = !isPlaying
                                onStatus(if (isPlaying) "3D Simulation running (${frameType.displayName})" else "3D Simulation paused")
                            }
                        },
                        enabled = simWaypoints.size >= 2,
                        modifier = Modifier.height(32.dp),
                        contentPadding = PaddingValues(horizontal = 10.dp, vertical = 2.dp)
                    ) {
                        Icon(
                            if (isPlaying) Icons.Default.Pause else Icons.Default.PlayArrow,
                            contentDescription = null,
                            modifier = Modifier.size(16.dp)
                        )
                        Spacer(Modifier.width(3.dp))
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
                        contentPadding = PaddingValues(horizontal = 8.dp, vertical = 2.dp)
                    ) {
                        Icon(Icons.Default.Replay, contentDescription = "Reset", modifier = Modifier.size(15.dp))
                    }
                    Spacer(Modifier.weight(1f))
                    FilterChip(
                        selected = rightPanelTab == 0,
                        onClick = { rightPanelTab = 0 },
                        label = { Text("Weather", fontSize = 10.sp) },
                        modifier = Modifier.height(28.dp)
                    )
                    FilterChip(
                        selected = rightPanelTab == 1,
                        onClick = { rightPanelTab = 1 },
                        label = { Text("Servos", fontSize = 10.sp) },
                        modifier = Modifier.height(28.dp)
                    )
                }

                HorizontalDivider(color = Color(0x3381D4FA))

                if (rightPanelTab == 0) {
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

                        // Expected Weather at Track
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

                        // Computer Auto-Adjustments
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

                        // Action Buttons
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
                } else {
                    // Servos, Bench Output & Flight Tuning View
                    Column(
                        modifier = Modifier
                            .weight(1f)
                            .verticalScroll(rememberScrollState()),
                        verticalArrangement = Arrangement.spacedBy(5.dp)
                    ) {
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
                                        if (!enabled) flapDeployPct = 0f
                                    }
                                )
                            }

                            if (wingFlapsEnabled) {
                                Text("Flap Deflection: ${flapDeployPct.roundToInt()}%", style = MaterialTheme.typography.bodySmall)
                                Slider(
                                    value = flapDeployPct,
                                    onValueChange = { flapDeployPct = it },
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
                                value = airspeedMs,
                                onValueChange = { airspeedMs = it },
                                valueRange = if (frameType.isMultirotor) 5f..22f else 12f..28f,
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
                                selected = loopRoute,
                                onClick = { loopRoute = !loopRoute },
                                label = { Text("Loop", fontSize = 10.sp) },
                                modifier = Modifier.height(28.dp)
                            )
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
    weather: FlightWeather,
    reliefScale: Float,
    flight: SimFlightState,
    showWingFlaps: Boolean,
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
            val pos = planeVisPos - back * 64f + Vec3(0f, 24f, 0f)
            val tgt = planeVisPos + forwardPlane * 36f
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

    // 2. Draw 3D Animated Wind Streamline Arrows along the Flight Corridor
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
                drawLine(
                    color = windColor,
                    start = Offset(tailP.x, tailP.y),
                    end = Offset(tipP.x, tipP.y),
                    strokeWidth = 2.4f,
                    cap = StrokeCap.Round
                )
                // Arrowhead chevron in screen space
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

    // 3. Draw 3D Waypoint Pillars & Connected Flight Route
    for (i in wps.indices) {
        val wp = wps[i]
        val wpGroundY = scaledGroundY(wp.groundY)
        val wpAirPos = scaledAirPos(wp.pos, wp.groundY)
        val groundP = project(Vec3(wp.pos.x, wpGroundY, wp.pos.z))
        val airP = project(wpAirPos)
        val isS2 = wp.action == "STAGE2_HANDOFF"
        val isTarget = i == flight.targetWpIdx
        val pillarColor = when {
            isS2 -> Color(0xFFFF7043)
            isTarget -> Color(0xFFFFEE58)
            else -> Color(0xFF4DD0E1)
        }

        if (groundP != null && airP != null) {
            drawLine(
                color = pillarColor.copy(alpha = 0.7f),
                start = Offset(groundP.x, groundP.y),
                end = Offset(airP.x, airP.y),
                strokeWidth = 2.6f
            )
            drawCircle(pillarColor.copy(alpha = 0.55f), radius = 4.5f, center = Offset(groundP.x, groundP.y))
        }
        if (airP != null) {
            drawCircle(pillarColor, radius = if (isTarget) 8.5f else 6f, center = Offset(airP.x, airP.y))
        }

        if (i + 1 < wps.size) {
            val nextWp = wps[i + 1]
            val nextAirP = project(scaledAirPos(nextWp.pos, nextWp.groundY))
            if (airP != null && nextAirP != null) {
                drawLine(
                    color = Color(0xDD00E5FF),
                    start = Offset(airP.x, airP.y),
                    end = Offset(nextAirP.x, nextAirP.y),
                    strokeWidth = 3.2f,
                    cap = StrokeCap.Round
                )
            }
        }
    }

    // 4. Draw Aircraft Flight Trail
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
                drawLine(
                    color = Color(0xFFFFCA28).copy(alpha = alpha),
                    start = Offset(a.x, a.y),
                    end = Offset(b.x, b.y),
                    strokeWidth = 2.8f
                )
            }
        }
    }

    // 5. Draw Ground Shadow & Crab Heading Vector
    val shadowP = project(Vec3(flight.pos.x, scaledGroundY(planeGround), flight.pos.z))
    val planeCenterP = project(planeVisPos)
    if (shadowP != null && planeCenterP != null) {
        drawLine(
            color = Color(0x88FFFFFF),
            start = Offset(shadowP.x, shadowP.y),
            end = Offset(planeCenterP.x, planeCenterP.y),
            strokeWidth = 1.6f
        )
        drawCircle(Color(0xBB000000), radius = 7.5f, center = Offset(shadowP.x, shadowP.y))
    }

    // Show nose heading vector (amber) vs ground track vector (cyan) when crabbing into crosswind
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

    // 6. Draw Frame-Specific 3D Aircraft + Animated Control Surfaces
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

    fun drawPoly3D(pts: List<Vec3>, fill: Color, stroke: Color) {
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
        drawPath(path, color = stroke, style = Stroke(width = 2.2f))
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

    // Fixed-Wing Frames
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
    drawPoly3D(leftWing, Color(0xEE42A5F5), Color.White)
    drawPoly3D(rightWing, Color(0xEE42A5F5), Color.White)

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
