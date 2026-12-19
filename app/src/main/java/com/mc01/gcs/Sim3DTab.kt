@file:OptIn(ExperimentalMaterial3Api::class)

package com.mc01.gcs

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
import androidx.compose.ui.draw.clipToBounds
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.graphics.Brush
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.Path
import androidx.compose.ui.graphics.StrokeCap
import androidx.compose.ui.graphics.drawscope.DrawScope
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.mc01.gcs.api.PiApiClient
import com.mc01.gcs.api.TelemetryPacket
import com.mc01.gcs.api.Waypoint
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
    val hasRealDem: Boolean
)

private data class SimFlightState(
    val pos: Vec3 = Vec3(0f, 80f, 0f),
    val headingRad: Float = 0f,
    val pitchRad: Float = 0f,
    val rollRad: Float = 0f,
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

@Composable
internal fun Sim3DTab(
    apiClient: PiApiClient,
    mainHandler: Handler,
    telemetry: TelemetryPacket,
    waypoints: List<Waypoint>,
    offlineDemFile: File?,
    onLoadDemoWaypoints: () -> Unit,
    onStatus: (String) -> Unit
) {
    var camMode by remember { mutableStateOf(SimCamMode.CHASE) }
    var isPlaying by remember { mutableStateOf(false) }
    var loopRoute by remember { mutableStateOf(true) }
    var airspeedMs by remember { mutableFloatStateOf(18f) }
    var simSpeed by remember { mutableFloatStateOf(1f) }
    var elevonMix by remember { mutableStateOf(true) }
    var invertPitch by remember { mutableStateOf(false) }
    var invertRoll by remember { mutableStateOf(false) }

    // Live hardware bench servo mirroring
    var propRemovedConfirmed by remember { mutableStateOf(false) }
    var liveServoEnabled by remember { mutableStateOf(false) }
    var servoTxCount by remember { mutableIntStateOf(0) }
    var lastServoTxStatus by remember { mutableStateOf("Standby") }

    // Orbit camera controls (draggable on the 3D canvas)
    var orbitYawDeg by remember { mutableFloatStateOf(35f) }
    var orbitPitchDeg by remember { mutableFloatStateOf(28f) }
    var orbitDistScale by remember { mutableFloatStateOf(1f) }

    // Scene geometry built from marked waypoints + optional offline DEM
    var simWaypoints by remember { mutableStateOf<List<SimWaypoint3D>>(emptyList()) }
    var terrainGrid by remember { mutableStateOf<TerrainGrid?>(null) }
    var flight by remember { mutableStateOf(SimFlightState()) }

    // Auto-disable live servo stream if FC arms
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
        val initHeading = atan2(next.pos.x - start.pos.x, next.pos.z - start.pos.z)
        val dist = hypot((next.pos.x - start.pos.x).toDouble(), (next.pos.z - start.pos.z).toDouble()).toFloat()
        flight = SimFlightState(
            pos = start.pos,
            headingRad = initHeading,
            pitchRad = 0f,
            rollRad = 0f,
            targetWpIdx = if (wps.size > 1) 1 else 0,
            distToTargetM = dist,
            stage2Active = false,
            ch2Pwm = 1500,
            ch3Pwm = 1500,
            ch4Pwm = 1500,
            ch5Pwm = 1100,
            trail = listOf(start.pos)
        )
    }

    // Rebuild 3D route & sample DEM terrain whenever waypoints or DEM file changes
    LaunchedEffect(waypoints, offlineDemFile) {
        if (waypoints.isEmpty()) {
            simWaypoints = emptyList()
            terrainGrid = null
            isPlaying = false
            resetFlightToStart(emptyList())
            return@LaunchedEffect
        }

        val snapshotWps = waypoints.toList()
        val demRef = offlineDemFile
        Thread {
            val (builtWps, builtGrid) = buildSceneFromWaypoints(snapshotWps, demRef)
            mainHandler.post {
                simWaypoints = builtWps
                terrainGrid = builtGrid
                resetFlightToStart(builtWps)
            }
        }.start()
    }

    // Physics & guidance loop (~30 FPS)
    val latestWaypoints3D by rememberUpdatedState(simWaypoints)
    val latestLoop by rememberUpdatedState(loopRoute)
    val latestAirspeed by rememberUpdatedState(airspeedMs)
    val latestSimSpeed by rememberUpdatedState(simSpeed)
    val latestElevonMix by rememberUpdatedState(elevonMix)
    val latestInvertPitch by rememberUpdatedState(invertPitch)
    val latestInvertRoll by rememberUpdatedState(invertRoll)
    val latestLiveServo by rememberUpdatedState(liveServoEnabled && propRemovedConfirmed && !telemetry.fc.armed)

    LaunchedEffect(isPlaying) {
        if (!isPlaying) return@LaunchedEffect
        var lastSendMs = 0L
        var lastSentTuple = listOf(1500, 1500, 1500, 1500)
        var frameCounter = 0

        while (isPlaying) {
            val wps = latestWaypoints3D
            if (wps.size < 2) {
                isPlaying = false
                break
            }

            val dt = 0.033f * latestSimSpeed
            val cur = flight
            val targetIdx = cur.targetWpIdx.coerceIn(0, wps.lastIndex)
            val target = wps[targetIdx]

            val dx = target.pos.x - cur.pos.x
            val dz = target.pos.z - cur.pos.z
            val horizDist = hypot(dx.toDouble(), dz.toDouble()).toFloat()
            val desiredHeading = atan2(dx, dz)
            val headingErr = wrapPi(desiredHeading - cur.headingRad)

            // Coordinated bank turn controller
            val maxBank = 0.72f // ~41 deg
            val desiredRoll = (headingErr * 1.35f).coerceIn(-maxBank, maxBank)
            val newRoll = cur.rollRad + (desiredRoll - cur.rollRad) * min(1f, dt * 4.5f)

            val speed = latestAirspeed.coerceIn(10f, 35f)
            val turnRate = ((9.81f * tan(newRoll)) / speed).coerceIn(-1.4f, 1.4f)
            val newHeading = wrapPi(cur.headingRad + turnRate * dt)

            // Altitude hold controller
            val altErr = target.pos.y - cur.pos.y
            val maxPitch = 0.35f // ~20 deg
            val desiredPitch = (altErr * 0.025f).coerceIn(-maxPitch, maxPitch)
            val newPitch = cur.pitchRad + (desiredPitch - cur.pitchRad) * min(1f, dt * 4.0f)

            // Advance 3D aircraft position
            val nextX = cur.pos.x + speed * cos(newPitch) * sin(newHeading) * dt
            val nextZ = cur.pos.z + speed * cos(newPitch) * cos(newHeading) * dt
            val nextY = (cur.pos.y + speed * sin(newPitch) * dt).coerceAtLeast(5f)
            val nextPos = Vec3(nextX, nextY, nextZ)

            // Check waypoint capture
            var nextTargetIdx = targetIdx
            val newDist = hypot((target.pos.x - nextX).toDouble(), (target.pos.z - nextZ).toDouble()).toFloat()
            if (newDist < 22f) {
                if (targetIdx + 1 < wps.size) {
                    nextTargetIdx = targetIdx + 1
                } else if (latestLoop) {
                    nextTargetIdx = 0
                } else {
                    isPlaying = false
                }
            }

            // Stage 2 proximity check (within 150 m of a STAGE2_HANDOFF waypoint)
            val s2Active = wps.any { wp ->
                wp.action == "STAGE2_HANDOFF" &&
                    hypot((wp.pos.x - nextX).toDouble(), (wp.pos.z - nextZ).toDouble()) <= 150.0
            }

            // Compute real-time servo PWM outputs (CH2..CH5)
            val pCmd = (newPitch / maxPitch).coerceIn(-1f, 1f) * if (latestInvertPitch) -1f else 1f
            val rCmd = (newRoll / maxBank).coerceIn(-1f, 1f) * if (latestInvertRoll) -1f else 1f
            val yCmd = (headingErr / 1.2f).coerceIn(-1f, 1f)

            val ch2: Int
            val ch3: Int
            if (latestElevonMix) {
                // Taileron / Elevon mix: left & right combine pitch + roll
                ch2 = (1500f + pCmd * 320f + rCmd * 320f).roundToInt().coerceIn(1000, 2000)
                ch3 = (1500f + pCmd * 320f - rCmd * 320f).roundToInt().coerceIn(1000, 2000)
            } else {
                // Standard separate aileron (CH2) & elevator (CH3)
                ch2 = (1500f + rCmd * 400f).roundToInt().coerceIn(1000, 2000)
                ch3 = (1500f + pCmd * 400f).roundToInt().coerceIn(1000, 2000)
            }
            val ch4 = (1500f + yCmd * 350f).roundToInt().coerceIn(1000, 2000)
            val ch5 = if (s2Active) 1900 else 1100

            frameCounter += 1
            val nextTrail = if (frameCounter % 3 == 0) {
                (cur.trail + nextPos).takeLast(70)
            } else {
                cur.trail
            }

            flight = SimFlightState(
                pos = nextPos,
                headingRad = newHeading,
                pitchRad = newPitch,
                rollRad = newRoll,
                targetWpIdx = nextTargetIdx,
                distToTargetM = newDist,
                stage2Active = s2Active,
                ch2Pwm = ch2,
                ch3Pwm = ch3,
                ch4Pwm = ch4,
                ch5Pwm = ch5,
                trail = nextTrail
            )

            // Stream throttled servo commands (~6.5 Hz) to Orange Pi if live bench mirroring is enabled
            if (latestLiveServo) {
                val now = System.currentTimeMillis()
                val curTuple = listOf(ch2, ch3, ch4, ch5)
                val changedEnough = curTuple.indices.any { abs(curTuple[it] - lastSentTuple[it]) >= 8 }
                if (now - lastSendMs >= 150L && (changedEnough || now - lastSendMs >= 450L)) {
                    lastSendMs = now
                    lastSentTuple = curTuple
                    apiClient.sendSimServos(
                        channels = mapOf(2 to ch2, 3 to ch3, 4 to ch4, 5 to ch5),
                        durationMs = 450
                    ) { ok, body ->
                        mainHandler.post {
                            if (ok) {
                                servoTxCount += 1
                                lastServoTxStatus = "TX #$servoTxCount OK"
                            } else {
                                lastServoTxStatus = "TX Err: ${body.take(28)}"
                            }
                        }
                    }
                }
            }

            delay(33L)
        }
    }

    // Center physical servos automatically when pausing, disabling live output, or leaving tab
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
            if (liveServoEnabled && !telemetry.fc.armed) {
                apiClient.centerServos { _, _ -> }
            }
        }
    }

    Row(modifier = Modifier.fillMaxSize(), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        // Left: Interactive 3D Viewport
        Box(
            modifier = Modifier
                .weight(1.45f)
                .fillMaxHeight()
                .clipToBounds()
                .background(
                    Brush.verticalGradient(
                        listOf(Color(0xFF0A1424), Color(0xFF12233B), Color(0xFF0B111B))
                    )
                )
        ) {
            if (simWaypoints.size < 2) {
                Column(
                    modifier = Modifier.align(Alignment.Center).padding(16.dp),
                    horizontalAlignment = Alignment.CenterHorizontally,
                    verticalArrangement = Arrangement.spacedBy(8.dp)
                ) {
                    Icon(Icons.Default.Flight, contentDescription = null, tint = Color(0xFF64B5F6), modifier = Modifier.size(36.dp))
                    Text(
                        "Mark at least 2 waypoints on the Map tab to fly the 3D simulation.",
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
                        wps = simWaypoints,
                        grid = terrainGrid,
                        flight = flight,
                        camMode = camMode,
                        orbitYawDeg = orbitYawDeg,
                        orbitPitchDeg = orbitPitchDeg,
                        orbitDistScale = orbitDistScale
                    )
                }

                // Floating Top-Left Camera Mode Bar
                Surface(
                    color = Color(0xBF0D1117),
                    shape = RoundedCornerShape(10.dp),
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

                // Floating Bottom-Left Live Flight Attitude HUD Overlay
                val baseElev = terrainGrid?.baseElevationM ?: 0f
                val targetWp = simWaypoints.getOrNull(flight.targetWpIdx)
                Surface(
                    color = Color(0xBF0D1117),
                    shape = RoundedCornerShape(8.dp),
                    modifier = Modifier.align(Alignment.BottomStart).padding(6.dp)
                ) {
                    Column(modifier = Modifier.padding(horizontal = 8.dp, vertical = 5.dp)) {
                        Text(
                            text = "HDG ${((Math.toDegrees(flight.headingRad.toDouble()) + 360.0) % 360.0).roundToInt()}°  •  " +
                                "ROLL ${Math.toDegrees(flight.rollRad.toDouble()).roundToInt()}°  •  " +
                                "PITCH ${Math.toDegrees(flight.pitchRad.toDouble()).roundToInt()}°",
                            color = Color(0xFF80DEEA),
                            fontSize = 11.sp,
                            fontWeight = FontWeight.Bold
                        )
                        Text(
                            text = "ALT ${(flight.pos.y + baseElev).roundToInt()}m MSL  •  " +
                                "Next WP${targetWp?.seq ?: 0} (${flight.distToTargetM.roundToInt()}m)  •  " +
                                if (flight.stage2Active) "STAGE 2 ACTIVE" else if (terrainGrid?.hasRealDem == true) "DEM Terrain" else "Flat Terrain",
                            color = if (flight.stage2Active) Color(0xFFFFAB40) else Color(0xFFB0BEC5),
                            fontSize = 10.sp
                        )
                    }
                }
            }
        }

        // Right: Playback, Live Servo Commands & Mixing Controls
        Card(modifier = Modifier.weight(1f).fillMaxHeight()) {
            Column(
                modifier = Modifier
                    .fillMaxSize()
                    .verticalScroll(rememberScrollState())
                    .padding(10.dp),
                verticalArrangement = Arrangement.spacedBy(6.dp)
            ) {
                Row(
                    verticalAlignment = Alignment.CenterVertically,
                    horizontalArrangement = Arrangement.spacedBy(6.dp)
                ) {
                    Button(
                        onClick = {
                            if (simWaypoints.size >= 2) {
                                isPlaying = !isPlaying
                                onStatus(if (isPlaying) "3D Simulation running" else "3D Simulation paused")
                            }
                        },
                        enabled = simWaypoints.size >= 2,
                        modifier = Modifier.weight(1f).height(36.dp),
                        contentPadding = PaddingValues(horizontal = 10.dp, vertical = 2.dp)
                    ) {
                        Icon(
                            if (isPlaying) Icons.Default.Pause else Icons.Default.PlayArrow,
                            contentDescription = null,
                            modifier = Modifier.size(18.dp)
                        )
                        Spacer(Modifier.width(4.dp))
                        Text(if (isPlaying) "Pause" else "Fly Sim", fontSize = 12.sp)
                    }
                    OutlinedButton(
                        onClick = {
                            isPlaying = false
                            resetFlightToStart(simWaypoints)
                            onStatus("3D Simulation reset to WP0")
                        },
                        enabled = simWaypoints.isNotEmpty(),
                        modifier = Modifier.height(36.dp),
                        contentPadding = PaddingValues(horizontal = 10.dp, vertical = 2.dp)
                    ) {
                        Icon(Icons.Default.Replay, contentDescription = "Reset", modifier = Modifier.size(16.dp))
                    }
                }

                // Live Servo Gauges
                Text("Real-Time Servo Outputs", fontWeight = FontWeight.Bold, fontSize = 13.sp)
                ServoBarRow(if (elevonMix) "CH2 L-Taileron" else "CH2 Aileron", flight.ch2Pwm, Color(0xFF4FC3F7))
                ServoBarRow(if (elevonMix) "CH3 R-Taileron" else "CH3 Elevator", flight.ch3Pwm, Color(0xFF81C784))
                ServoBarRow("CH4 Yaw / Aux1", flight.ch4Pwm, Color(0xFFFFB74D))
                ServoBarRow("CH5 Stage2/Aux", flight.ch5Pwm, Color(0xFFBA68C8))

                HorizontalDivider()

                // Hardware-in-the-Loop Servo Streaming Toggle
                Text("Live Plane Servo Output (Bench)", fontWeight = FontWeight.Bold, fontSize = 13.sp)
                Row(verticalAlignment = Alignment.CenterVertically, modifier = Modifier.height(28.dp)) {
                    Checkbox(
                        checked = propRemovedConfirmed,
                        onCheckedChange = {
                            propRemovedConfirmed = it
                            if (!it) liveServoEnabled = false
                        },
                        enabled = !telemetry.fc.armed
                    )
                    Text(
                        "Propeller removed (bench test only)",
                        style = MaterialTheme.typography.bodySmall,
                        color = Color(0xFFFFB74D)
                    )
                }

                Row(verticalAlignment = Alignment.CenterVertically) {
                    Column(modifier = Modifier.weight(1f)) {
                        Text("Send live PWM to Orange Pi", fontSize = 12.sp, fontWeight = FontWeight.Medium)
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

                HorizontalDivider()

                // Flight & Mix Tuning
                Text("Airspeed: ${airspeedMs.roundToInt()} m/s  •  Speed: ${fmt(simSpeed.toDouble(), 1)}x", style = MaterialTheme.typography.bodySmall)
                Row(horizontalArrangement = Arrangement.spacedBy(6.dp), verticalAlignment = Alignment.CenterVertically) {
                    Slider(
                        value = airspeedMs,
                        onValueChange = { airspeedMs = it },
                        valueRange = 12f..30f,
                        modifier = Modifier.weight(1f).height(30.dp)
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
                        selected = elevonMix,
                        onClick = { elevonMix = !elevonMix },
                        label = { Text("Elevon Mix", fontSize = 10.sp) },
                        modifier = Modifier.height(28.dp)
                    )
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
                .height(8.dp)
                .background(Color(0xFF263238), RoundedCornerShape(4.dp))
        ) {
            // Center tick at 1500 us
            Box(
                modifier = Modifier
                    .align(Alignment.Center)
                    .width(2.dp)
                    .fillMaxHeight()
                    .background(Color(0x88FFFFFF))
            )
            // Deflection indicator relative to center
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
    demFile: File?
): Pair<List<SimWaypoint3D>, TerrainGrid> {
    val originLat = waypoints.map { it.lat }.average()
    val originLon = waypoints.map { it.lon }.average()
    val metersPerDegLat = 111320.0
    val metersPerDegLon = 111320.0 * cos(Math.toRadians(originLat)).coerceAtLeast(0.1)

    val rawCoords = waypoints.map { wp ->
        val x = ((wp.lon - originLon) * metersPerDegLon).toFloat()
        val z = ((wp.lat - originLat) * metersPerDegLat).toFloat()
        Triple(wp, x, z)
    }

    val minX = (rawCoords.minOf { it.second } - 120f)
    val maxX = (rawCoords.maxOf { it.second } + 120f)
    val minZ = (rawCoords.minOf { it.third } - 120f)
    val maxZ = (rawCoords.maxOf { it.third } + 120f)

    val gridSize = 15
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

    val grid = TerrainGrid(
        size = gridSize,
        minX = minX,
        maxX = maxX,
        minZ = minZ,
        maxZ = maxZ,
        heights = relHeights,
        baseElevationM = minElev,
        hasRealDem = hasDem
    )
    return Pair(wps3D, grid)
}

private fun DrawScope.drawSim3DScene(
    wps: List<SimWaypoint3D>,
    grid: TerrainGrid?,
    flight: SimFlightState,
    camMode: SimCamMode,
    orbitYawDeg: Float,
    orbitPitchDeg: Float,
    orbitDistScale: Float
) {
    val spanX = if (grid != null) (grid.maxX - grid.minX) else 300f
    val spanZ = if (grid != null) (grid.maxZ - grid.minZ) else 300f
    val routeSpan = max(spanX, spanZ).coerceAtLeast(200f)
    val routeCenter = if (grid != null) {
        Vec3((grid.minX + grid.maxX) * 0.5f, 35f, (grid.minZ + grid.maxZ) * 0.5f)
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
            val back = Vec3(sin(flight.headingRad), 0f, cos(flight.headingRad))
            val pos = flight.pos - back * 55f + Vec3(0f, 22f, 0f)
            val tgt = flight.pos + forwardPlane * 35f
            Pair(pos, tgt)
        }

        SimCamMode.ORBIT -> {
            val dist = routeSpan * 0.85f * orbitDistScale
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
            val pos = routeCenter + Vec3(0f, dist * 0.92f, -dist * 0.42f)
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

    // 1. Draw 3D Terrain Wireframe Grid
    if (grid != null) {
        val n = grid.size
        val maxH = grid.heights.maxOrNull()?.coerceAtLeast(1f) ?: 1f
        val projGrid = Array(n * n) { idx ->
            val iz = idx / n
            val ix = idx % n
            val x = grid.minX + (grid.maxX - grid.minX) * (ix.toFloat() / (n - 1))
            val z = grid.minZ + (grid.maxZ - grid.minZ) * (iz.toFloat() / (n - 1))
            val y = grid.heights[idx]
            project(Vec3(x, y, z))
        }

        for (iz in 0 until n) {
            for (ix in 0 until n) {
                val idx = iz * n + ix
                val p0 = projGrid[idx] ?: continue
                val hRatio = (grid.heights[idx] / maxH).coerceIn(0f, 1f)
                val gridColor = if (grid.hasRealDem) {
                    Color(
                        red = 0.14f + 0.35f * hRatio,
                        green = 0.48f + 0.25f * (1f - hRatio),
                        blue = 0.30f + 0.20f * (1f - hRatio),
                        alpha = 0.42f
                    )
                } else {
                    Color(0x552E7D6B)
                }

                if (ix + 1 < n) {
                    val pRight = projGrid[idx + 1]
                    if (pRight != null) {
                        drawLine(gridColor, Offset(p0.x, p0.y), Offset(pRight.x, pRight.y), strokeWidth = 1.4f)
                    }
                }
                if (iz + 1 < n) {
                    val pDown = projGrid[idx + n]
                    if (pDown != null) {
                        drawLine(gridColor, Offset(p0.x, p0.y), Offset(pDown.x, pDown.y), strokeWidth = 1.4f)
                    }
                }
            }
        }
    }

    // 2. Draw 3D Waypoint Pillars & Connected Flight Route
    for (i in wps.indices) {
        val wp = wps[i]
        val groundP = project(Vec3(wp.pos.x, wp.groundY, wp.pos.z))
        val airP = project(wp.pos)
        val isS2 = wp.action == "STAGE2_HANDOFF"
        val isTarget = i == flight.targetWpIdx
        val pillarColor = when {
            isS2 -> Color(0xFFFF7043)
            isTarget -> Color(0xFFFFEE58)
            else -> Color(0xFF4DD0E1)
        }

        if (groundP != null && airP != null) {
            drawLine(
                color = pillarColor.copy(alpha = 0.55f),
                start = Offset(groundP.x, groundP.y),
                end = Offset(airP.x, airP.y),
                strokeWidth = 2.5f
            )
            drawCircle(pillarColor.copy(alpha = 0.4f), radius = 4f, center = Offset(groundP.x, groundP.y))
        }
        if (airP != null) {
            drawCircle(pillarColor, radius = if (isTarget) 8f else 5.5f, center = Offset(airP.x, airP.y))
        }

        if (i + 1 < wps.size) {
            val nextAirP = project(wps[i + 1].pos)
            if (airP != null && nextAirP != null) {
                drawLine(
                    color = Color(0xCC00E5FF),
                    start = Offset(airP.x, airP.y),
                    end = Offset(nextAirP.x, nextAirP.y),
                    strokeWidth = 3.2f,
                    cap = StrokeCap.Round
                )
            }
        }
    }

    // 3. Draw Glowing Aircraft Flight Trail
    if (flight.trail.size >= 2) {
        for (i in 1 until flight.trail.size) {
            val a = project(flight.trail[i - 1])
            val b = project(flight.trail[i])
            if (a != null && b != null) {
                val alpha = (i.toFloat() / flight.trail.size) * 0.75f
                drawLine(
                    color = Color(0xFFFFCA28).copy(alpha = alpha),
                    start = Offset(a.x, a.y),
                    end = Offset(b.x, b.y),
                    strokeWidth = 2.6f
                )
            }
        }
    }

    // 4. Draw Ground Shadow Directly Underneath the Aircraft
    val shadowY = grid?.let { sampleGridHeight(it, flight.pos.x, flight.pos.z) } ?: 0f
    val shadowP = project(Vec3(flight.pos.x, shadowY, flight.pos.z))
    val planeCenterP = project(flight.pos)
    if (shadowP != null && planeCenterP != null) {
        drawLine(
            color = Color(0x66FFFFFF),
            start = Offset(shadowP.x, shadowP.y),
            end = Offset(planeCenterP.x, planeCenterP.y),
            strokeWidth = 1.5f
        )
        drawCircle(Color(0x99000000), radius = 7f, center = Offset(shadowP.x, shadowP.y))
    }

    // 5. Draw 3D MC-01P90 Fixed-Wing Aircraft + Animated Tailerons
    val planeScale = if (camMode == SimCamMode.CHASE) 1.0f else (routeSpan / 260f).coerceIn(1.0f, 3.2f)
    fun localToWorld(lx: Float, ly: Float, lz: Float): Vec3 {
        val sx = lx * planeScale
        val sy = ly * planeScale
        val sz = lz * planeScale

        // Roll around local Z (nose axis)
        val cr = cos(flight.rollRad)
        val sr = sin(flight.rollRad)
        val x1 = sx * cr + sy * sr
        val y1 = -sx * sr + sy * cr
        val z1 = sz

        // Pitch around local X (right wing axis): positive pitch lifts nose (+Z) toward +Y
        val cp = cos(flight.pitchRad)
        val sp = sin(flight.pitchRad)
        val x2 = x1
        val y2 = y1 * cp + z1 * sp
        val z2 = -y1 * sp + z1 * cp

        // Yaw around world Y (Up): 0 = +Z (North), +PI/2 = +X (East)
        val cyw = cos(flight.headingRad)
        val syw = sin(flight.headingRad)
        val wx = x2 * cyw + z2 * syw
        val wy = y2
        val wz = -x2 * syw + z2 * cyw

        return flight.pos + Vec3(wx, wy, wz)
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

    // Main Wings
    val leftWing = listOf(
        localToWorld(-0.9f, 0f, 2.2f),
        localToWorld(-8.5f, 0.3f, -1.2f),
        localToWorld(-8.5f, 0.3f, -3.2f),
        localToWorld(-0.9f, 0f, -2.0f)
    )
    val rightWing = listOf(
        localToWorld(0.9f, 0f, 2.2f),
        localToWorld(8.5f, 0.3f, -1.2f),
        localToWorld(8.5f, 0.3f, -3.2f),
        localToWorld(0.9f, 0f, -2.0f)
    )
    drawPoly3D(leftWing, Color(0xDD42A5F5), Color.White)
    drawPoly3D(rightWing, Color(0xDD42A5F5), Color.White)

    // Fuselage Spine & Nose Cone
    val fuselage = listOf(
        localToWorld(0f, 0.2f, 7.5f),
        localToWorld(1.1f, 0f, 2.5f),
        localToWorld(0.8f, 0f, -6.5f),
        localToWorld(-0.8f, 0f, -6.5f),
        localToWorld(-1.1f, 0f, 2.5f)
    )
    drawPoly3D(fuselage, Color(0xEEECEFF1), Color(0xFF263238))

    // Animated Left & Right Tailerons driven by live CH2 & CH3 PWM
    val leftDeflY = ((flight.ch2Pwm - 1500f) / 500f) * 1.4f
    val rightDeflY = ((flight.ch3Pwm - 1500f) / 500f) * 1.4f
    val leftTail = listOf(
        localToWorld(-0.8f, 0.1f, -5.0f),
        localToWorld(-4.2f, 0.6f, -6.0f),
        localToWorld(-4.2f, 0.6f + leftDeflY, -7.6f),
        localToWorld(-0.8f, 0.1f + leftDeflY, -7.0f)
    )
    val rightTail = listOf(
        localToWorld(0.8f, 0.1f, -5.0f),
        localToWorld(4.2f, 0.6f, -6.0f),
        localToWorld(4.2f, 0.6f + rightDeflY, -7.6f),
        localToWorld(0.8f, 0.1f + rightDeflY, -7.0f)
    )
    drawPoly3D(leftTail, Color(0xEEFF7043), Color.White)
    drawPoly3D(rightTail, Color(0xEE66BB6A), Color.White)

    // Vertical Fin
    val fin = listOf(
        localToWorld(0f, 0.2f, -4.0f),
        localToWorld(0f, 2.6f, -6.8f),
        localToWorld(0f, 0.2f, -7.0f)
    )
    drawPoly3D(fin, Color(0xDDFFCA28), Color.White)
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
