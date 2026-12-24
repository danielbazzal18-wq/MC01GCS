@file:OptIn(ExperimentalMaterial3Api::class)

package com.mc01.gcs

import android.content.Context
import android.graphics.Bitmap
import android.graphics.BitmapFactory
import android.graphics.Color as AndroidColor
import android.net.Uri
import android.os.Handler
import androidx.activity.compose.rememberLauncherForActivityResult
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.background
import androidx.compose.foundation.gestures.detectDragGestures
import androidx.compose.foundation.layout.*
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.text.KeyboardOptions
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
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.mc01.gcs.api.AirframeMaterial
import com.mc01.gcs.api.AirframeSpec
import com.mc01.gcs.api.ApproachConfig
import com.mc01.gcs.api.FlightWeather
import com.mc01.gcs.api.FrameType
import com.mc01.gcs.api.WingSparType
import kotlinx.coroutines.delay
import java.io.BufferedInputStream
import java.io.ByteArrayOutputStream
import java.nio.ByteBuffer
import java.nio.ByteOrder
import kotlin.math.*

private enum class LabViewMode(val label: String) {
    MODEL("3D CAD"),
    STRESS("Stress"),
    AERO("Aero")
}

private enum class StressLoadPreset(val label: String, val gLoad: Float, val isNetImpact: Boolean = false) {
    CRUISE("1G Cruise", 1.0f),
    TURN("3.5G Turn", 3.5f),
    PULLUP("5G Pull", 5.0f),
    NET_IMPACT("45° Net Hit", 6.0f, true)
}

private data class Vec3f(val x: Float, val y: Float, val z: Float) {
    operator fun plus(o: Vec3f) = Vec3f(x + o.x, y + o.y, z + o.z)
    operator fun minus(o: Vec3f) = Vec3f(x - o.x, y - o.y, z - o.z)
    operator fun times(s: Float) = Vec3f(x * s, y * s, z * s)
    fun length(): Float = sqrt(x * x + y * y + z * z)
    fun normalized(): Vec3f {
        val len = length()
        return if (len > 1e-5f) Vec3f(x / len, y / len, z / len) else Vec3f(0f, 1f, 0f)
    }
    fun dot(o: Vec3f): Float = x * o.x + y * o.y + z * o.z
    fun cross(o: Vec3f): Vec3f = Vec3f(
        y * o.z - z * o.y,
        z * o.x - x * o.z,
        x * o.y - y * o.x
    )
}

private data class MeshTri(
    val a: Vec3f,
    val b: Vec3f,
    val c: Vec3f,
    val partTag: Int = 0 // 0 = wing, 1 = fuselage, 2 = tail
)

private data class AirframeMesh3D(
    val tris: List<MeshTri>,
    val sourceLabel: String,
    val halfSpanM: Float,
    val halfLenM: Float,
    val extractedAreaM2: Double? = null,
    val extractedAspectRatio: Double? = null,
    val extractedSweepDeg: Double? = null,
    val extractedMeanChordMm: Int? = null
)

private data class AeroResult(
    val airDensityKgM3: Double,
    val wingAreaM2: Double,
    val aspectRatio: Double,
    val wingLoadingGDm2: Double,
    val cl: Double,
    val cd: Double,
    val ldRatio: Double,
    val liftN: Double,
    val weightN: Double,
    val dragN: Double,
    val stallSpeedMs: Double,
    val safeApproachMs: Double,
    val alphaStallDeg: Double,
    val isStalled: Boolean,
    val powerMechW: Double,
    val powerElecW: Double,
    val reynoldsNumber: Double
)

private data class StressResult(
    val rootMomentNm: Double,
    val skinStressMpa: Double,
    val skinYieldMpa: Double,
    val sparStressMpa: Double,
    val sparYieldMpa: Double,
    val safetyFactor: Double,
    val tipDeflectionMm: Double,
    val netImpactG: Double,
    val netImpactForceN: Double,
    val netNoseStressMpa: Double,
    val statusLabel: String
)

private data class TopSilhouette(
    val spanStations: Int,
    val zLeadNorm: FloatArray,  // -0.5..+0.5 (+Z nose)
    val zTrailNorm: FloatArray, // -0.5..+0.5
    val valid: BooleanArray,
    val areaFraction: Double,
    val estimatedSweepDeg: Double
)

private data class SideSilhouette(
    val lenStations: Int,
    val yTopNorm: FloatArray, // 0..1 normalized to length
    val yBotNorm: FloatArray,
    val valid: BooleanArray
)

@Composable
internal fun AirframeLabTab(
    mainHandler: Handler,
    frameType: FrameType,
    aircraftName: String,
    weather: FlightWeather,
    approachConfig: ApproachConfig,
    airframeSpec: AirframeSpec,
    onAirframeSpecChange: (AirframeSpec) -> Unit,
    onApplyApproachSpeed: (Double) -> Unit,
    onStatus: (String) -> Unit
) {
    val context = LocalContext.current

    var viewMode by remember { mutableStateOf(LabViewMode.MODEL) }
    var rightSubTab by remember { mutableIntStateOf(0) } // 0 = CAD/Params, 1 = Stress, 2 = Aero
    var showWireframe by remember { mutableStateOf(false) }

    // Orbit 3D camera
    var orbitYawDeg by remember { mutableFloatStateOf(38f) }
    var orbitPitchDeg by remember { mutableFloatStateOf(24f) }
    var zoomScale by remember { mutableFloatStateOf(1.0f) }

    // CAD upload states
    var topPicName by remember { mutableStateOf("None") }
    var sidePicName by remember { mutableStateOf("None") }
    var topSil by remember { mutableStateOf<TopSilhouette?>(null) }
    var sideSil by remember { mutableStateOf<SideSilhouette?>(null) }
    var importedRawMesh by remember { mutableStateOf<AirframeMesh3D?>(null) }
    var isProcessingCad by remember { mutableStateOf(false) }

    // Test inputs
    var testAirspeedMs by remember(approachConfig.approachSpeedMs) { mutableFloatStateOf(18f) }
    var testAoaDeg by remember { mutableFloatStateOf(4.0f) }
    var loadPreset by remember { mutableStateOf(StressLoadPreset.TURN) }
    var loadFactorG by remember { mutableFloatStateOf(3.5f) }
    var netStopDistM by remember { mutableFloatStateOf(1.8f) }

    // Flow animation phase when in Aero mode
    var animPhase by remember { mutableFloatStateOf(0f) }
    LaunchedEffect(viewMode) {
        if (viewMode != LabViewMode.AERO) return@LaunchedEffect
        while (viewMode == LabViewMode.AERO) {
            animPhase = (animPhase + 0.045f) % 1.0f
            delay(33L)
        }
    }

    // Active 3D mesh (rebuilds cleanly when CAD pics, STL/OBJ, frameType, or dimensions change)
    val activeMesh = remember(importedRawMesh, topSil, sideSil, frameType, airframeSpec.wingspanMm, airframeSpec.lengthMm, airframeSpec.meanChordMm, airframeSpec.thicknessPct, airframeSpec.sweepDeg) {
        when {
            importedRawMesh != null -> scaleImportedMesh(importedRawMesh!!, airframeSpec)
            topSil != null -> buildMeshFromCadSilhouettes(topSil!!, sideSil, airframeSpec)
            else -> buildParametricAirframeMesh(frameType, airframeSpec)
        }
    }

    // Live Aerodynamic & Structural Calculations
    val effectiveG = remember(loadPreset, loadFactorG, approachConfig.approachSpeedMs, netStopDistM) {
        if (loadPreset.isNetImpact) {
            val v = approachConfig.approachSpeedMs
            ((v * v) / (2.0 * 9.81 * netStopDistM.toDouble().coerceAtLeast(0.5))).toFloat().coerceIn(1.5f, 15f)
        } else {
            loadFactorG
        }
    }

    val aeroResult = remember(airframeSpec, activeMesh, frameType, weather, testAirspeedMs, testAoaDeg) {
        computeAirframeAero(
            spec = airframeSpec,
            mesh = activeMesh,
            frameType = frameType,
            weather = weather,
            airspeedMs = testAirspeedMs.toDouble(),
            aoaDeg = testAoaDeg.toDouble()
        )
    }

    val stressResult = remember(airframeSpec, effectiveG, loadPreset, approachConfig.approachSpeedMs, netStopDistM) {
        computeAirframeStress(
            spec = airframeSpec,
            loadG = effectiveG.toDouble(),
            isNetImpact = loadPreset.isNetImpact,
            approachSpeedMs = approachConfig.approachSpeedMs,
            netStopDistM = netStopDistM.toDouble()
        )
    }

    // Document pickers for Top CAD Pic, Side CAD Pic, and 3D .STL/.OBJ
    val topPicPicker = rememberLauncherForActivityResult(ActivityResultContracts.OpenDocument()) { uri ->
        if (uri != null) {
            isProcessingCad = true
            onStatus("Extracting 3D planform from Top CAD picture...")
            Thread {
                val parsed = runCatching { extractTopSilhouetteFromUri(context, uri) }.getOrNull()
                val displayName = resolveUriDisplayName(context, uri)
                mainHandler.post {
                    isProcessingCad = false
                    if (parsed != null) {
                        importedRawMesh = null
                        topSil = parsed
                        topPicName = displayName
                        val estChord = (airframeSpec.lengthMm * parsed.areaFraction).roundToInt().coerceIn(80, 600)
                        onAirframeSpecChange(
                            airframeSpec.copy(
                                meanChordMm = estChord,
                                sweepDeg = parsed.estimatedSweepDeg.coerceIn(0.0, 48.0)
                            )
                        )
                        onStatus("Reconstructed 3D model from Top CAD ($displayName)")
                    } else {
                        onStatus("Could not extract silhouette — try a cleaner top-view CAD image")
                    }
                }
            }.start()
        }
    }

    val sidePicPicker = rememberLauncherForActivityResult(ActivityResultContracts.OpenDocument()) { uri ->
        if (uri != null) {
            isProcessingCad = true
            onStatus("Extracting fuselage & tail profile from Side CAD picture...")
            Thread {
                val parsed = runCatching { extractSideSilhouetteFromUri(context, uri) }.getOrNull()
                val displayName = resolveUriDisplayName(context, uri)
                mainHandler.post {
                    isProcessingCad = false
                    if (parsed != null) {
                        importedRawMesh = null
                        sideSil = parsed
                        sidePicName = displayName
                        onStatus("Merged Side CAD profile ($displayName) into 3D model")
                    } else {
                        onStatus("Could not extract side profile — try a cleaner side-view CAD image")
                    }
                }
            }.start()
        }
    }

    val mesh3dPicker = rememberLauncherForActivityResult(ActivityResultContracts.OpenDocument()) { uri ->
        if (uri != null) {
            isProcessingCad = true
            onStatus("Importing 3D CAD mesh (.STL / .OBJ)...")
            Thread {
                val displayName = resolveUriDisplayName(context, uri)
                val parsed = runCatching { parseStlOrObjFromUri(context, uri, displayName) }.getOrNull()
                mainHandler.post {
                    isProcessingCad = false
                    if (parsed != null) {
                        importedRawMesh = parsed
                        topSil = null
                        sideSil = null
                        topPicName = displayName
                        sidePicName = "3D CAD Mesh"
                        onStatus("Loaded 3D CAD mesh: $displayName (${parsed.tris.size} tris)")
                    } else {
                        onStatus("Failed to parse file — supported formats: binary/ASCII .STL and .OBJ")
                    }
                }
            }.start()
        }
    }

    Row(modifier = Modifier.fillMaxSize(), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        // Left: Interactive 3D CAD / Stress / Aero Viewport
        Surface(
            color = Color(0xFF071320),
            shape = RoundedCornerShape(12.dp),
            border = GlassCardBorder,
            modifier = Modifier
                .weight(1.38f)
                .fillMaxHeight()
                .clip(RoundedCornerShape(12.dp))
                .clipToBounds()
        ) {
            Box(modifier = Modifier.fillMaxSize()) {
                Canvas(
                    modifier = Modifier
                        .fillMaxSize()
                        .pointerInput(Unit) {
                            detectDragGestures { change, dragAmount ->
                                change.consume()
                                orbitYawDeg = (orbitYawDeg + dragAmount.x * 0.45f) % 360f
                                orbitPitchDeg = (orbitPitchDeg + dragAmount.y * 0.35f).coerceIn(-75f, 85f)
                            }
                        }
                ) {
                    drawAirframeLab3D(
                        mesh = activeMesh,
                        spec = airframeSpec,
                        viewMode = viewMode,
                        showWireframe = showWireframe,
                        stress = stressResult,
                        aero = aeroResult,
                        isNetImpact = loadPreset.isNetImpact,
                        aoaDeg = testAoaDeg,
                        animPhase = animPhase,
                        orbitYawDeg = orbitYawDeg,
                        orbitPitchDeg = orbitPitchDeg,
                        zoomScale = zoomScale
                    )
                }

                // Top-Left View Mode Switcher (3D CAD | Stress | Aero)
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
                        LabViewMode.entries.forEach { m ->
                            FilterChip(
                                selected = viewMode == m,
                                onClick = {
                                    viewMode = m
                                    if (m == LabViewMode.STRESS) rightSubTab = 1
                                    if (m == LabViewMode.AERO) rightSubTab = 2
                                },
                                label = { Text(m.label, fontSize = 10.sp) },
                                modifier = Modifier.height(26.dp)
                            )
                        }
                        FilterChip(
                            selected = showWireframe,
                            onClick = { showWireframe = !showWireframe },
                            label = { Text("Wire", fontSize = 10.sp) },
                            modifier = Modifier.height(26.dp)
                        )
                    }
                }

                // Top-Right Zoom & Reset Orbit Controls
                Surface(
                    color = Color(0xCC0A1828),
                    shape = RoundedCornerShape(10.dp),
                    border = GlassCardBorder,
                    modifier = Modifier.align(Alignment.TopEnd).padding(6.dp)
                ) {
                    Row(
                        modifier = Modifier.padding(horizontal = 4.dp, vertical = 2.dp),
                        verticalAlignment = Alignment.CenterVertically
                    ) {
                        IconButton(
                            onClick = { zoomScale = (zoomScale * 1.18f).coerceIn(0.45f, 2.8f) },
                            modifier = Modifier.size(28.dp)
                        ) {
                            Icon(Icons.Default.ZoomIn, contentDescription = "Zoom in", modifier = Modifier.size(16.dp))
                        }
                        IconButton(
                            onClick = { zoomScale = (zoomScale * 0.85f).coerceIn(0.45f, 2.8f) },
                            modifier = Modifier.size(28.dp)
                        ) {
                            Icon(Icons.Default.ZoomOut, contentDescription = "Zoom out", modifier = Modifier.size(16.dp))
                        }
                        IconButton(
                            onClick = {
                                orbitYawDeg = 38f
                                orbitPitchDeg = 24f
                                zoomScale = 1.0f
                            },
                            modifier = Modifier.size(28.dp)
                        ) {
                            Icon(Icons.Default.Replay, contentDescription = "Reset view", modifier = Modifier.size(15.dp))
                        }
                    }
                }

                // Bottom-Left Model Source & Dimensions Pill
                Surface(
                    color = Color(0xD40A1828),
                    shape = RoundedCornerShape(10.dp),
                    border = GlassCardBorder,
                    modifier = Modifier.align(Alignment.BottomStart).padding(6.dp)
                ) {
                    Column(modifier = Modifier.padding(horizontal = 8.dp, vertical = 5.dp)) {
                        Text(
                            text = "${activeMesh.sourceLabel} • ${activeMesh.tris.size} tris",
                            color = Color(0xFF81D4FA),
                            fontSize = 10.sp,
                            fontWeight = FontWeight.Bold
                        )
                        Text(
                            text = "Span ${airframeSpec.wingspanMm}mm • ${airframeSpec.weightGrams}g • ${airframeSpec.material.label} + ${airframeSpec.spar.label}",
                            color = Color(0xFFE0F2F1),
                            fontSize = 10.sp
                        )
                    }
                }

                // Bottom-Right Live Stress / Aero Verdict Badge
                val verdictBg = when (viewMode) {
                    LabViewMode.STRESS -> when {
                        stressResult.safetyFactor >= 1.5 -> Color(0xE62E7D32)
                        stressResult.safetyFactor >= 1.0 -> Color(0xE6E65100)
                        else -> Color(0xE6C62828)
                    }
                    LabViewMode.AERO -> if (aeroResult.isStalled) Color(0xE6C62828) else Color(0xE600695C)
                    LabViewMode.MODEL -> Color(0xD40A1828)
                }
                Surface(
                    color = verdictBg,
                    shape = RoundedCornerShape(10.dp),
                    border = GlassCardBorder,
                    modifier = Modifier.align(Alignment.BottomEnd).padding(6.dp)
                ) {
                    Column(
                        modifier = Modifier.padding(horizontal = 8.dp, vertical = 5.dp),
                        horizontalAlignment = Alignment.End
                    ) {
                        when (viewMode) {
                            LabViewMode.STRESS -> {
                                Text(
                                    text = "${stressResult.statusLabel} • SF ${fmt(stressResult.safetyFactor, 2)} (${fmt(effectiveG.toDouble(), 1)}G)",
                                    color = Color.White,
                                    fontSize = 10.sp,
                                    fontWeight = FontWeight.Bold
                                )
                                Text(
                                    text = if (loadPreset.isNetImpact) {
                                        "Net Hit ${fmt(stressResult.netImpactForceN, 0)}N • Nose ${fmt(stressResult.netNoseStressMpa, 1)} MPa"
                                    } else {
                                        "Skin ${fmt(stressResult.skinStressMpa, 1)}/${fmt(stressResult.skinYieldMpa, 1)} MPa • Tip +${fmt(stressResult.tipDeflectionMm, 1)}mm"
                                    },
                                    color = Color(0xFFE1F5FE),
                                    fontSize = 9.sp
                                )
                            }
                            LabViewMode.AERO -> {
                                Text(
                                    text = if (aeroResult.isStalled) {
                                        "STALLED (α > ${fmt(aeroResult.alphaStallDeg, 1)}°)"
                                    } else {
                                        "L/D ${fmt(aeroResult.ldRatio, 1)} • Vstall ${fmt(aeroResult.stallSpeedMs, 1)} m/s"
                                    },
                                    color = Color.White,
                                    fontSize = 10.sp,
                                    fontWeight = FontWeight.Bold
                                )
                                Text(
                                    text = "Lift ${fmt(aeroResult.liftN, 1)}N / Wt ${fmt(aeroResult.weightN, 1)}N • ${fmt(aeroResult.powerElecW, 0)}W elec",
                                    color = Color(0xFFE1F5FE),
                                    fontSize = 9.sp
                                )
                            }
                            LabViewMode.MODEL -> {
                                Text(
                                    text = "CG ${airframeSpec.cgMacPct.roundToInt()}% MAC • WL ${fmt(aeroResult.wingLoadingGDm2, 1)} g/dm²",
                                    color = Color(0xFFFFEE58),
                                    fontSize = 10.sp,
                                    fontWeight = FontWeight.Bold
                                )
                                Text(
                                    text = "Drag to orbit 3D • First-order analytical estimate",
                                    color = Color(0xFFB0BEC5),
                                    fontSize = 9.sp
                                )
                            }
                        }
                    }
                }

                if (isProcessingCad) {
                    Surface(
                        color = Color(0xDD0A1828),
                        shape = RoundedCornerShape(10.dp),
                        modifier = Modifier.align(Alignment.Center)
                    ) {
                        Row(
                            modifier = Modifier.padding(14.dp),
                            verticalAlignment = Alignment.CenterVertically,
                            horizontalArrangement = Arrangement.spacedBy(10.dp)
                        ) {
                            CircularProgressIndicator(modifier = Modifier.size(20.dp), strokeWidth = 2.dp)
                            Text("Building 3D airframe mesh...", color = Color.White, fontSize = 12.sp)
                        }
                    }
                }
            }
        }

        // Right: Glass Control Panel (CAD & Weight | Stress Test | Aero Test)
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
                Row(
                    verticalAlignment = Alignment.CenterVertically,
                    horizontalArrangement = Arrangement.spacedBy(4.dp),
                    modifier = Modifier.fillMaxWidth()
                ) {
                    FilterChip(
                        selected = rightSubTab == 0,
                        onClick = { rightSubTab = 0 },
                        label = { Text("CAD & Wt", fontSize = 10.sp) },
                        modifier = Modifier.weight(1f).height(30.dp)
                    )
                    FilterChip(
                        selected = rightSubTab == 1,
                        onClick = {
                            rightSubTab = 1
                            viewMode = LabViewMode.STRESS
                        },
                        label = { Text("Stress", fontSize = 10.sp) },
                        modifier = Modifier.weight(1f).height(30.dp)
                    )
                    FilterChip(
                        selected = rightSubTab == 2,
                        onClick = {
                            rightSubTab = 2
                            viewMode = LabViewMode.AERO
                        },
                        label = { Text("Aero", fontSize = 10.sp) },
                        modifier = Modifier.weight(1f).height(30.dp)
                    )
                }

                HorizontalDivider(color = Color(0x3381D4FA))

                when (rightSubTab) {
                    0 -> {
                        // CAD Upload + Weight & Geometry Parameters
                        Column(
                            modifier = Modifier
                                .weight(1f)
                                .verticalScroll(rememberScrollState()),
                            verticalArrangement = Arrangement.spacedBy(6.dp)
                        ) {
                            Text("1. Upload CAD Pics → 3D Model", fontWeight = FontWeight.Bold, fontSize = 12.sp, color = Color(0xFF81D4FA))
                            Row(horizontalArrangement = Arrangement.spacedBy(4.dp), modifier = Modifier.fillMaxWidth()) {
                                Button(
                                    onClick = { topPicPicker.launch(arrayOf("image/*")) },
                                    modifier = Modifier.weight(1f).height(34.dp),
                                    contentPadding = PaddingValues(horizontal = 6.dp, vertical = 2.dp)
                                ) {
                                    Text("Top CAD Pic", fontSize = 10.sp, maxLines = 1)
                                }
                                Button(
                                    onClick = { sidePicPicker.launch(arrayOf("image/*")) },
                                    modifier = Modifier.weight(1f).height(34.dp),
                                    contentPadding = PaddingValues(horizontal = 6.dp, vertical = 2.dp)
                                ) {
                                    Text("Side CAD Pic", fontSize = 10.sp, maxLines = 1)
                                }
                            }
                            Row(horizontalArrangement = Arrangement.spacedBy(4.dp), modifier = Modifier.fillMaxWidth()) {
                                OutlinedButton(
                                    onClick = { mesh3dPicker.launch(arrayOf("*/*")) },
                                    modifier = Modifier.weight(1f).height(32.dp),
                                    contentPadding = PaddingValues(horizontal = 6.dp, vertical = 2.dp)
                                ) {
                                    Text("Import .STL / .OBJ", fontSize = 10.sp, maxLines = 1)
                                }
                                OutlinedButton(
                                    onClick = {
                                        topSil = null
                                        sideSil = null
                                        importedRawMesh = null
                                        topPicName = "None"
                                        sidePicName = "None"
                                        onStatus("Reset to parametric ${frameType.displayName} 3D model")
                                    },
                                    modifier = Modifier.height(32.dp),
                                    contentPadding = PaddingValues(horizontal = 8.dp, vertical = 2.dp)
                                ) {
                                    Text("Reset", fontSize = 10.sp)
                                }
                            }

                            Surface(
                                color = Color(0x55122942),
                                shape = RoundedCornerShape(8.dp),
                                modifier = Modifier.fillMaxWidth()
                            ) {
                                Column(modifier = Modifier.padding(7.dp), verticalArrangement = Arrangement.spacedBy(1.dp)) {
                                    Text("Top: $topPicName  •  Side: $sidePicName", fontSize = 10.sp, color = Color(0xFFE0F2F1), maxLines = 1)
                                    Text(
                                        "Area: ${fmt(aeroResult.wingAreaM2, 3)} m²  •  AR: ${fmt(aeroResult.aspectRatio, 2)}  •  Sweep: ${airframeSpec.sweepDeg.roundToInt()}°",
                                        fontSize = 10.sp,
                                        color = Color(0xFF80DEEA)
                                    )
                                }
                            }

                            HorizontalDivider(color = Color(0x3381D4FA))

                            Text("2. Weight & Frame Dimensions ($aircraftName)", fontWeight = FontWeight.Bold, fontSize = 12.sp, color = Color(0xFF81D4FA))
                            Row(horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                                OutlinedTextField(
                                    value = airframeSpec.weightGrams.toString(),
                                    onValueChange = { raw ->
                                        raw.filter(Char::isDigit).toIntOrNull()?.let { v ->
                                            onAirframeSpecChange(airframeSpec.copy(weightGrams = v.coerceIn(150, 15000)))
                                        }
                                    },
                                    label = { Text("Weight (g)", fontSize = 10.sp) },
                                    singleLine = true,
                                    keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Number),
                                    modifier = Modifier.weight(1f)
                                )
                                OutlinedTextField(
                                    value = airframeSpec.wingspanMm.toString(),
                                    onValueChange = { raw ->
                                        raw.filter(Char::isDigit).toIntOrNull()?.let { v ->
                                            onAirframeSpecChange(airframeSpec.copy(wingspanMm = v.coerceIn(300, 4000)))
                                        }
                                    },
                                    label = { Text("Span (mm)", fontSize = 10.sp) },
                                    singleLine = true,
                                    keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Number),
                                    modifier = Modifier.weight(1f)
                                )
                            }

                            Row(horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                                OutlinedTextField(
                                    value = airframeSpec.lengthMm.toString(),
                                    onValueChange = { raw ->
                                        raw.filter(Char::isDigit).toIntOrNull()?.let { v ->
                                            onAirframeSpecChange(airframeSpec.copy(lengthMm = v.coerceIn(250, 3000)))
                                        }
                                    },
                                    label = { Text("Length (mm)", fontSize = 10.sp) },
                                    singleLine = true,
                                    keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Number),
                                    modifier = Modifier.weight(1f)
                                )
                                OutlinedTextField(
                                    value = airframeSpec.meanChordMm.toString(),
                                    onValueChange = { raw ->
                                        raw.filter(Char::isDigit).toIntOrNull()?.let { v ->
                                            onAirframeSpecChange(airframeSpec.copy(meanChordMm = v.coerceIn(60, 700)))
                                        }
                                    },
                                    label = { Text("Chord (mm)", fontSize = 10.sp) },
                                    singleLine = true,
                                    keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Number),
                                    modifier = Modifier.weight(1f)
                                )
                            }

                            Text(
                                "Airfoil t/c: ${fmt(airframeSpec.thicknessPct, 0)}%  •  Sweep: ${fmt(airframeSpec.sweepDeg, 0)}°  •  CG: ${fmt(airframeSpec.cgMacPct, 0)}%",
                                style = MaterialTheme.typography.bodySmall
                            )
                            Row(horizontalArrangement = Arrangement.spacedBy(4.dp)) {
                                Slider(
                                    value = airframeSpec.thicknessPct.toFloat(),
                                    onValueChange = { onAirframeSpecChange(airframeSpec.copy(thicknessPct = it.roundToInt().toDouble())) },
                                    valueRange = 7f..18f,
                                    modifier = Modifier.weight(1f).height(26.dp)
                                )
                                Slider(
                                    value = airframeSpec.sweepDeg.toFloat(),
                                    onValueChange = { onAirframeSpecChange(airframeSpec.copy(sweepDeg = it.roundToInt().toDouble())) },
                                    valueRange = 0f..40f,
                                    modifier = Modifier.weight(1f).height(26.dp)
                                )
                                Slider(
                                    value = airframeSpec.cgMacPct.toFloat(),
                                    onValueChange = { onAirframeSpecChange(airframeSpec.copy(cgMacPct = it.roundToInt().toDouble())) },
                                    valueRange = 18f..38f,
                                    modifier = Modifier.weight(1f).height(26.dp)
                                )
                            }
                        }
                    }

                    1 -> {
                        // Structural Stress Test & Net Impact Analysis
                        Column(
                            modifier = Modifier
                                .weight(1f)
                                .verticalScroll(rememberScrollState()),
                            verticalArrangement = Arrangement.spacedBy(6.dp)
                        ) {
                            Text("Airframe Material", fontWeight = FontWeight.Bold, fontSize = 11.sp, color = Color(0xFF81D4FA))
                            Row(horizontalArrangement = Arrangement.spacedBy(4.dp)) {
                                listOf(AirframeMaterial.LW_PLA, AirframeMaterial.PLA_PLUS, AirframeMaterial.PETG).forEach { m ->
                                    FilterChip(
                                        selected = airframeSpec.material == m,
                                        onClick = { onAirframeSpecChange(airframeSpec.copy(material = m)) },
                                        label = { Text(m.label, fontSize = 10.sp) },
                                        modifier = Modifier.height(26.dp)
                                    )
                                }
                            }
                            Row(horizontalArrangement = Arrangement.spacedBy(4.dp)) {
                                listOf(AirframeMaterial.EPO_FOAM, AirframeMaterial.CARBON).forEach { m ->
                                    FilterChip(
                                        selected = airframeSpec.material == m,
                                        onClick = { onAirframeSpecChange(airframeSpec.copy(material = m)) },
                                        label = { Text(m.label, fontSize = 10.sp) },
                                        modifier = Modifier.height(26.dp)
                                    )
                                }
                            }

                            Text("Main Wing Spar Reinforcement", fontWeight = FontWeight.Bold, fontSize = 11.sp, color = Color(0xFF81D4FA))
                            Row(horizontalArrangement = Arrangement.spacedBy(4.dp)) {
                                listOf(WingSparType.NONE, WingSparType.CARBON_6MM, WingSparType.CARBON_8MM).forEach { s ->
                                    FilterChip(
                                        selected = airframeSpec.spar == s,
                                        onClick = { onAirframeSpecChange(airframeSpec.copy(spar = s)) },
                                        label = { Text(s.label, fontSize = 10.sp) },
                                        modifier = Modifier.height(26.dp)
                                    )
                                }
                            }
                            Row(horizontalArrangement = Arrangement.spacedBy(4.dp)) {
                                listOf(WingSparType.CARBON_10MM, WingSparType.DUAL_8MM).forEach { s ->
                                    FilterChip(
                                        selected = airframeSpec.spar == s,
                                        onClick = { onAirframeSpecChange(airframeSpec.copy(spar = s)) },
                                        label = { Text(s.label, fontSize = 10.sp) },
                                        modifier = Modifier.height(26.dp)
                                    )
                                }
                            }

                            Text("Load Case", fontWeight = FontWeight.Bold, fontSize = 11.sp, color = Color(0xFF81D4FA))
                            Row(horizontalArrangement = Arrangement.spacedBy(4.dp)) {
                                StressLoadPreset.entries.forEach { p ->
                                    FilterChip(
                                        selected = loadPreset == p,
                                        onClick = {
                                            loadPreset = p
                                            if (!p.isNetImpact) loadFactorG = p.gLoad
                                            viewMode = LabViewMode.STRESS
                                        },
                                        label = { Text(p.label, fontSize = 9.sp, maxLines = 1) },
                                        modifier = Modifier.height(26.dp)
                                    )
                                }
                            }

                            if (loadPreset.isNetImpact) {
                                Text(
                                    "Net Catch Stop Dist: ${fmt(netStopDistM.toDouble(), 1)} m @ ${fmt(approachConfig.approachSpeedMs, 0)} m/s → ${fmt(effectiveG.toDouble(), 1)} G",
                                    style = MaterialTheme.typography.bodySmall
                                )
                                Slider(
                                    value = netStopDistM,
                                    onValueChange = { netStopDistM = (it * 10f).roundToInt() / 10f },
                                    valueRange = 0.8f..3.2f,
                                    modifier = Modifier.height(26.dp)
                                )
                            } else {
                                Text("Maneuver Load Factor: ${fmt(loadFactorG.toDouble(), 1)} G", style = MaterialTheme.typography.bodySmall)
                                Slider(
                                    value = loadFactorG,
                                    onValueChange = { loadFactorG = (it * 2f).roundToInt() / 2f },
                                    valueRange = 1.0f..8.0f,
                                    modifier = Modifier.height(26.dp)
                                )
                            }

                            val sfColor = when {
                                stressResult.safetyFactor >= 1.5 -> Color(0xFF66BB6A)
                                stressResult.safetyFactor >= 1.0 -> Color(0xFFFFB74D)
                                else -> Color(0xFFEF5350)
                            }
                            Surface(
                                color = Color(0x66122942),
                                shape = RoundedCornerShape(8.dp),
                                border = GlassCardBorder,
                                modifier = Modifier.fillMaxWidth()
                            ) {
                                Column(modifier = Modifier.padding(8.dp), verticalArrangement = Arrangement.spacedBy(2.dp)) {
                                    Row(verticalAlignment = Alignment.CenterVertically) {
                                        Text("STRUCTURAL RESULT", fontWeight = FontWeight.Bold, fontSize = 11.sp, color = Color(0xFF81D4FA))
                                        Spacer(Modifier.weight(1f))
                                        Text(
                                            "${stressResult.statusLabel} (SF ${fmt(stressResult.safetyFactor, 2)})",
                                            fontWeight = FontWeight.Bold,
                                            fontSize = 11.sp,
                                            color = sfColor
                                        )
                                    }
                                    Text("• Root Bending Moment: ${fmt(stressResult.rootMomentNm, 2)} N·m", fontSize = 10.sp)
                                    Text("• Wing Skin Stress: ${fmt(stressResult.skinStressMpa, 1)} / ${fmt(stressResult.skinYieldMpa, 1)} MPa", fontSize = 10.sp)
                                    if (airframeSpec.spar != WingSparType.NONE) {
                                        Text("• Carbon Spar Stress: ${fmt(stressResult.sparStressMpa, 1)} / ${fmt(stressResult.sparYieldMpa, 0)} MPa", fontSize = 10.sp)
                                    }
                                    Text("• Wingtip Deflection: +${fmt(stressResult.tipDeflectionMm, 1)} mm", fontSize = 10.sp)
                                    Text(
                                        "• 45° Net Impact (${fmt(approachConfig.approachSpeedMs, 0)} m/s): ${fmt(stressResult.netImpactG, 1)} G (${fmt(stressResult.netImpactForceN, 0)} N)",
                                        fontSize = 10.sp,
                                        color = Color(0xFFFFD54F)
                                    )
                                }
                            }
                        }
                    }

                    else -> {
                        // Aerodynamic Tunnel Analysis
                        Column(
                            modifier = Modifier
                                .weight(1f)
                                .verticalScroll(rememberScrollState()),
                            verticalArrangement = Arrangement.spacedBy(6.dp)
                        ) {
                            Text("Aerodynamic Flow Test", fontWeight = FontWeight.Bold, fontSize = 12.sp, color = Color(0xFF81D4FA))
                            Text(
                                "Airspeed: ${fmt(testAirspeedMs.toDouble(), 1)} m/s (${fmt(testAirspeedMs * 3.6, 0)} km/h)",
                                style = MaterialTheme.typography.bodySmall
                            )
                            Slider(
                                value = testAirspeedMs,
                                onValueChange = { testAirspeedMs = (it * 2f).roundToInt() / 2f },
                                valueRange = 8f..35f,
                                modifier = Modifier.height(26.dp)
                            )

                            Text(
                                "Angle of Attack (α): ${fmt(testAoaDeg.toDouble(), 1)}°  (Stall ≈ ${fmt(aeroResult.alphaStallDeg, 1)}°)",
                                style = MaterialTheme.typography.bodySmall,
                                color = if (aeroResult.isStalled) Color(0xFFEF5350) else MaterialTheme.colorScheme.onSurface
                            )
                            Slider(
                                value = testAoaDeg,
                                onValueChange = { testAoaDeg = (it * 2f).roundToInt() / 2f },
                                valueRange = -4f..18f,
                                modifier = Modifier.height(26.dp)
                            )

                            Surface(
                                color = Color(0x66122942),
                                shape = RoundedCornerShape(8.dp),
                                border = GlassCardBorder,
                                modifier = Modifier.fillMaxWidth()
                            ) {
                                Column(modifier = Modifier.padding(8.dp), verticalArrangement = Arrangement.spacedBy(2.dp)) {
                                    Text(
                                        "AERO OUTPUT (ρ = ${fmt(aeroResult.airDensityKgM3, 3)} kg/m³ @ ${fmt(weather.tempC, 0)}°C)",
                                        fontWeight = FontWeight.Bold,
                                        fontSize = 10.sp,
                                        color = Color(0xFF81D4FA)
                                    )
                                    Text("• Lift: ${fmt(aeroResult.liftN, 2)} N  vs  Weight: ${fmt(aeroResult.weightN, 2)} N", fontSize = 10.sp)
                                    Text("• Drag: ${fmt(aeroResult.dragN, 2)} N  •  CL ${fmt(aeroResult.cl, 2)}  •  CD ${fmt(aeroResult.cd, 3)}", fontSize = 10.sp)
                                    Text("• Glide Ratio (L/D): ${fmt(aeroResult.ldRatio, 1)} : 1", fontSize = 10.sp, fontWeight = FontWeight.SemiBold, color = Color(0xFF80DEEA))
                                    Text(
                                        "• Stall Speed: ${fmt(aeroResult.stallSpeedMs, 1)} m/s  •  Safe Net Appr: ${fmt(aeroResult.safeApproachMs, 1)} m/s",
                                        fontSize = 10.sp,
                                        color = Color(0xFFFFD54F)
                                    )
                                    Text(
                                        "• Wing Loading: ${fmt(aeroResult.wingLoadingGDm2, 1)} g/dm²  •  Re: ${(aeroResult.reynoldsNumber / 1000.0).roundToInt()}k",
                                        fontSize = 10.sp
                                    )
                                    Text(
                                        "• Cruise Power: ${fmt(aeroResult.powerMechW, 0)}W mech  (~${fmt(aeroResult.powerElecW, 0)}W battery)",
                                        fontSize = 10.sp
                                    )
                                }
                            }

                            Button(
                                onClick = {
                                    val recSpd = aeroResult.safeApproachMs.coerceIn(10.0, 24.0)
                                    onApplyApproachSpeed(recSpd)
                                    onStatus("Set Net Approach Speed to ${fmt(recSpd, 1)} m/s (1.35x stall)")
                                },
                                modifier = Modifier.fillMaxWidth().height(34.dp),
                                contentPadding = PaddingValues(horizontal = 8.dp, vertical = 2.dp)
                            ) {
                                Text("Apply Safe Approach (${fmt(aeroResult.safeApproachMs, 1)} m/s) → Net", fontSize = 10.sp, maxLines = 1)
                            }
                        }
                    }
                }
            }
        }
    }
}

// ======================= PHYSICS & ANALYTICAL SOLVERS =======================

private fun computeAirframeAero(
    spec: AirframeSpec,
    mesh: AirframeMesh3D,
    frameType: FrameType,
    weather: FlightWeather,
    airspeedMs: Double,
    aoaDeg: Double
): AeroResult {
    val b = (spec.wingspanMm / 1000.0).coerceAtLeast(0.25)
    val c = (spec.meanChordMm / 1000.0).coerceAtLeast(0.05)
    val sArea = mesh.extractedAreaM2 ?: (b * c)
    val ar = (b * b) / sArea.coerceAtLeast(0.01)
    val weightKg = spec.weightGrams / 1000.0
    val weightN = weightKg * 9.81
    val rho = ((weather.pressureHpa * 100.0) / (287.05 * (weather.tempC + 273.15))).coerceIn(0.85, 1.45)

    val isWing = frameType == FrameType.FLYING_WING
    val eOswald = if (isWing) 0.78 else 0.83
    val sweepRad = Math.toRadians(spec.sweepDeg)
    val aSlope = (2.0 * PI * ar) / (2.0 + sqrt(4.0 + ar * ar * (1.0 + tan(sweepRad) * tan(sweepRad))))
    val cl0 = if (isWing) 0.14 else 0.22
    val clMax = if (isWing) 1.15 else 1.38
    val alphaStallDeg = Math.toDegrees((clMax - cl0) / aSlope.coerceAtLeast(1.0))

    val isStalled = aoaDeg > alphaStallDeg
    val cl: Double
    val stallDragAdd: Double
    if (!isStalled) {
        cl = (cl0 + aSlope * Math.toRadians(aoaDeg)).coerceIn(-0.6, clMax)
        stallDragAdd = 0.0
    } else {
        val over = aoaDeg - alphaStallDeg
        cl = (clMax - 0.075 * over).coerceAtLeast(0.35)
        stallDragAdd = 0.038 * over
    }

    val cd0 = if (isWing) 0.028 else 0.039
    val cdi = (cl * cl) / (PI * eOswald * ar.coerceAtLeast(1.0))
    val cd = cd0 + cdi + stallDragAdd
    val ld = cl / cd.coerceAtLeast(0.005)

    val q = 0.5 * rho * airspeedMs * airspeedMs
    val liftN = q * sArea * cl
    val dragN = q * sArea * cd
    val powerMechW = dragN * airspeedMs
    val powerElecW = powerMechW / 0.62

    val vStall = sqrt((2.0 * weightN) / (rho * sArea * clMax).coerceAtLeast(0.01))
    val safeAppr = (vStall * 1.35).coerceIn(10.0, 24.0)
    val wingLoadingGDm2 = spec.weightGrams.toDouble() / (sArea * 100.0).coerceAtLeast(0.5)
    val reynolds = (rho * airspeedMs * c) / 1.81e-5

    return AeroResult(
        airDensityKgM3 = rho,
        wingAreaM2 = sArea,
        aspectRatio = ar,
        wingLoadingGDm2 = wingLoadingGDm2,
        cl = cl,
        cd = cd,
        ldRatio = ld,
        liftN = liftN,
        weightN = weightN,
        dragN = dragN,
        stallSpeedMs = vStall,
        safeApproachMs = safeAppr,
        alphaStallDeg = alphaStallDeg,
        isStalled = isStalled,
        powerMechW = powerMechW,
        powerElecW = powerElecW,
        reynoldsNumber = reynolds
    )
}

private fun computeAirframeStress(
    spec: AirframeSpec,
    loadG: Double,
    isNetImpact: Boolean,
    approachSpeedMs: Double,
    netStopDistM: Double
): StressResult {
    val b = (spec.wingspanMm / 1000.0).coerceAtLeast(0.25)
    val c = (spec.meanChordMm / 1000.0).coerceAtLeast(0.05)
    val weightKg = spec.weightGrams / 1000.0
    val weightN = weightKg * 9.81

    val halfSpan = b * 0.5
    val fHalfN = 0.5 * loadG * weightN
    val yCp = (4.0 / (3.0 * PI)) * halfSpan
    val mRootNm = fHalfN * yCp

    val hRoot = (c * (spec.thicknessPct / 100.0)).coerceAtLeast(0.010)
    val wallM = spec.material.wallMm / 1000.0
    val hInner = (hRoot - 2.0 * wallM).coerceAtLeast(0.001)
    val bEff = c * 0.45
    val iSkin = (bEff * (hRoot.pow(3) - hInner.pow(3))) / 12.0

    val eSkinPa = spec.material.modulusGpa * 1e9
    val eiSkin = eSkinPa * iSkin

    val spar = spec.spar
    val doM = spar.outerDiaMm / 1000.0
    val diM = spar.innerDiaMm / 1000.0
    val iSpar = if (spar.count > 0) spar.count * (PI / 64.0) * (doM.pow(4) - diM.pow(4)) else 0.0
    val eSparPa = spar.modulusGpa * 1e9
    val eiSpar = eSparPa * iSpar
    val eiTotal = (eiSkin + eiSpar).coerceAtLeast(1e-5)

    // Root joint stress concentration factor k=2.2 for thin-wall printed/molded wing root
    val skinStressMpa = ((2.2 * mRootNm * (hRoot * 0.5) * eSkinPa) / eiTotal) / 1e6
    val sparStressMpa = if (eiSpar > 0.0) {
        ((1.3 * mRootNm * (doM * 0.5) * eSparPa) / eiTotal) / 1e6
    } else {
        0.0
    }

    val tipDeflMm = ((fHalfN * halfSpan.pow(3)) / (8.0 * eiTotal)) * 1000.0

    // Net impact check: nose + leading-edge deceleration distributed across front bulkhead shell
    val netG = (approachSpeedMs * approachSpeedMs) / (2.0 * 9.81 * netStopDistM.coerceAtLeast(0.5))
    val netForceN = weightKg * netG * 9.81
    val noseContactAreaM2 = (0.045 * wallM * 4.0).coerceAtLeast(1e-5)
    val netNoseStressMpa = (netForceN / noseContactAreaM2) / 1e6 * 0.35 // mesh distributes impact across leading edge + nose

    val sfSkin = spec.material.yieldMpa / skinStressMpa.coerceAtLeast(1e-4)
    val sfSpar = if (sparStressMpa > 1e-4) spar.yieldMpa / sparStressMpa else 99.0
    val sfNet = spec.material.yieldMpa / netNoseStressMpa.coerceAtLeast(1e-4)
    val sf = if (isNetImpact) min(sfNet, min(sfSkin, sfSpar)) else min(sfSkin, sfSpar)

    val status = when {
        sf >= 1.5 -> "PASS"
        sf >= 1.0 -> "MARGINAL"
        else -> "FAIL"
    }

    return StressResult(
        rootMomentNm = mRootNm,
        skinStressMpa = skinStressMpa,
        skinYieldMpa = spec.material.yieldMpa,
        sparStressMpa = sparStressMpa,
        sparYieldMpa = spar.yieldMpa,
        safetyFactor = sf,
        tipDeflectionMm = tipDeflMm,
        netImpactG = netG,
        netImpactForceN = netForceN,
        netNoseStressMpa = netNoseStressMpa,
        statusLabel = status
    )
}

// ======================= CAD IMAGE SILHOUETTE -> 3D MESH =======================

private fun buildForegroundMask(bmp: Bitmap): BooleanArray {
    val w = bmp.width
    val h = bmp.height
    val pixels = IntArray(w * h)
    bmp.getPixels(pixels, 0, w, 0, 0, w, h)

    // Sample corners to auto-detect background color (works for white CAD sheets OR dark CAD viewports!)
    val corners = listOf(
        pixels[0], pixels[w - 1], pixels[(h - 1) * w], pixels[h * w - 1],
        pixels[w / 2], pixels[(h - 1) * w + w / 2]
    )
    var bgR = 0; var bgG = 0; var bgB = 0
    for (c in corners) {
        bgR += AndroidColor.red(c)
        bgG += AndroidColor.green(c)
        bgB += AndroidColor.blue(c)
    }
    bgR /= corners.size
    bgG /= corners.size
    bgB /= corners.size

    val mask = BooleanArray(w * h)
    val threshold = 34
    for (i in pixels.indices) {
        val c = pixels[i]
        val alpha = AndroidColor.alpha(c)
        if (alpha < 40) {
            mask[i] = false
            continue
        }
        val dr = abs(AndroidColor.red(c) - bgR)
        val dg = abs(AndroidColor.green(c) - bgG)
        val db = abs(AndroidColor.blue(c) - bgB)
        mask[i] = (dr + dg + db) > threshold * 2
    }
    return mask
}

private fun decodeScaledBitmap(context: Context, uri: Uri, maxDim: Int = 220): Bitmap? {
    val opts = BitmapFactory.Options().apply { inJustDecodeBounds = true }
    context.contentResolver.openInputStream(uri)?.use { BitmapFactory.decodeStream(it, null, opts) }
    if (opts.outWidth <= 0 || opts.outHeight <= 0) return null
    var sample = 1
    while (opts.outWidth / sample > maxDim * 2 || opts.outHeight / sample > maxDim * 2) {
        sample *= 2
    }
    val decodeOpts = BitmapFactory.Options().apply { inSampleSize = sample }
    val raw = context.contentResolver.openInputStream(uri)?.use { BitmapFactory.decodeStream(it, null, decodeOpts) } ?: return null
    val scale = min(maxDim.toFloat() / raw.width, maxDim.toFloat() / raw.height).coerceAtMost(1f)
    if (scale >= 0.99f) return raw
    val scaled = Bitmap.createScaledBitmap(raw, (raw.width * scale).roundToInt().coerceAtLeast(16), (raw.height * scale).roundToInt().coerceAtLeast(16), true)
    raw.recycle()
    return scaled
}

private fun extractTopSilhouetteFromUri(context: Context, uri: Uri): TopSilhouette? {
    val bmp = decodeScaledBitmap(context, uri, 200) ?: return null
    try {
        val w = bmp.width
        val h = bmp.height
        val mask = buildForegroundMask(bmp)

        var minX = w; var maxX = -1; var minY = h; var maxY = -1
        var fgCount = 0
        for (y in 0 until h) {
            for (x in 0 until w) {
                if (mask[y * w + x]) {
                    fgCount += 1
                    if (x < minX) minX = x
                    if (x > maxX) maxX = x
                    if (y < minY) minY = y
                    if (y > maxY) maxY = y
                }
            }
        }
        val boxW = maxX - minX + 1
        val boxH = maxY - minY + 1
        if (fgCount < 40 || boxW < 12 || boxH < 12) return null

        // Determine orientation: assume wider axis is wingspan (rotate sampling if plane points left-right)
        val spanAlongX = boxW >= boxH
        val stations = 36
        val zLead = FloatArray(stations)
        val zTrail = FloatArray(stations)
        val valid = BooleanArray(stations)

        var chordSum = 0.0
        var validCount = 0

        for (i in 0 until stations) {
            val u = i.toFloat() / (stations - 1)
            var first = -1
            var last = -1
            if (spanAlongX) {
                val px = (minX + u * (boxW - 1)).roundToInt().coerceIn(0, w - 1)
                for (py in minY..maxY) {
                    if (mask[py * w + px]) {
                        if (first < 0) first = py
                        last = py
                    }
                }
                if (first >= 0 && last > first) {
                    // Top of image (minY) = nose (+0.5), bottom (maxY) = tail (-0.5)
                    zLead[i] = 0.5f - (first - minY).toFloat() / boxH.toFloat()
                    zTrail[i] = 0.5f - (last - minY).toFloat() / boxH.toFloat()
                    valid[i] = true
                    chordSum += (zLead[i] - zTrail[i]).toDouble()
                    validCount += 1
                }
            } else {
                val py = (minY + u * (boxH - 1)).roundToInt().coerceIn(0, h - 1)
                for (px in minX..maxX) {
                    if (mask[py * w + px]) {
                        if (first < 0) first = px
                        last = px
                    }
                }
                if (first >= 0 && last > first) {
                    zLead[i] = 0.5f - (first - minX).toFloat() / boxW.toFloat()
                    zTrail[i] = 0.5f - (last - minX).toFloat() / boxW.toFloat()
                    valid[i] = true
                    chordSum += (zLead[i] - zTrail[i]).toDouble()
                    validCount += 1
                }
            }
        }
        if (validCount < 6) return null

        // Enforce left-right symmetry for clean aircraft mesh
        for (i in 0 until stations / 2) {
            val j = stations - 1 - i
            if (valid[i] && valid[j]) {
                val avgL = (zLead[i] + zLead[j]) * 0.5f
                val avgT = (zTrail[i] + zTrail[j]) * 0.5f
                zLead[i] = avgL; zLead[j] = avgL
                zTrail[i] = avgT; zTrail[j] = avgT
            } else if (valid[i] && !valid[j]) {
                zLead[j] = zLead[i]; zTrail[j] = zTrail[i]; valid[j] = true
            } else if (valid[j] && !valid[i]) {
                zLead[i] = zLead[j]; zTrail[i] = zTrail[j]; valid[i] = true
            }
        }

        // Estimate leading-edge sweep angle between root (mid) and 80% semispan
        val midIdx = stations / 2
        val tipIdx = (stations * 0.88f).roundToInt().coerceIn(midIdx + 1, stations - 1)
        val dzSweep = (zLead[midIdx] - zLead[tipIdx]).coerceAtLeast(0f)
        val dxSweep = (tipIdx - midIdx).toFloat() / (stations - 1).toFloat()
        val estSweep = Math.toDegrees(atan2(dzSweep.toDouble(), dxSweep.toDouble().coerceAtLeast(0.05)))

        val areaFrac = (chordSum / stations.toDouble()).coerceIn(0.10, 0.75)
        return TopSilhouette(
            spanStations = stations,
            zLeadNorm = zLead,
            zTrailNorm = zTrail,
            valid = valid,
            areaFraction = areaFrac,
            estimatedSweepDeg = estSweep
        )
    } finally {
        bmp.recycle()
    }
}

private fun extractSideSilhouetteFromUri(context: Context, uri: Uri): SideSilhouette? {
    val bmp = decodeScaledBitmap(context, uri, 200) ?: return null
    try {
        val w = bmp.width
        val h = bmp.height
        val mask = buildForegroundMask(bmp)

        var minX = w; var maxX = -1; var minY = h; var maxY = -1
        var fgCount = 0
        for (y in 0 until h) {
            for (x in 0 until w) {
                if (mask[y * w + x]) {
                    fgCount += 1
                    if (x < minX) minX = x
                    if (x > maxX) maxX = x
                    if (y < minY) minY = y
                    if (y > maxY) maxY = y
                }
            }
        }
        val boxW = maxX - minX + 1
        val boxH = maxY - minY + 1
        if (fgCount < 35 || boxW < 12 || boxH < 8) return null

        val stations = 28
        val yTop = FloatArray(stations)
        val yBot = FloatArray(stations)
        val valid = BooleanArray(stations)
        val aspect = (boxH.toFloat() / boxW.toFloat()).coerceIn(0.08f, 0.45f)

        for (i in 0 until stations) {
            val u = i.toFloat() / (stations - 1) // 0 = nose (left), 1 = tail (right)
            val px = (minX + u * (boxW - 1)).roundToInt().coerceIn(0, w - 1)
            var first = -1
            var last = -1
            for (py in minY..maxY) {
                if (mask[py * w + px]) {
                    if (first < 0) first = py
                    last = py
                }
            }
            if (first >= 0 && last >= first) {
                val center = (minY + maxY) * 0.5f
                yTop[i] = ((center - first) / boxH.toFloat()) * aspect
                yBot[i] = ((center - last) / boxH.toFloat()) * aspect
                valid[i] = true
            }
        }
        return SideSilhouette(stations, yTop, yBot, valid)
    } finally {
        bmp.recycle()
    }
}

private fun buildMeshFromCadSilhouettes(
    top: TopSilhouette,
    side: SideSilhouette?,
    spec: AirframeSpec
): AirframeMesh3D {
    val tris = ArrayList<MeshTri>(700)
    val spanM = spec.wingspanMm / 1000f
    val lenM = spec.lengthMm / 1000f
    val halfSpan = spanM * 0.5f
    val halfLen = lenM * 0.5f
    val tc = (spec.thicknessPct / 100.0).toFloat().coerceIn(0.06f, 0.20f)

    // 1. Loft 3D NACA airfoil wing cross-sections across all valid span stations from Top CAD Pic
    val chordSamples = 7
    val nacaX = floatArrayOf(0.0f, 0.08f, 0.22f, 0.40f, 0.62f, 0.82f, 1.0f)
    val nacaT = floatArrayOf(0.0f, 0.42f, 0.50f, 0.46f, 0.34f, 0.18f, 0.02f)

    fun stationRing(idx: Int): Pair<List<Vec3f>, List<Vec3f>> {
        val u = idx.toFloat() / (top.spanStations - 1)
        val x = (u - 0.5f) * spanM
        val zL = top.zLeadNorm[idx] * lenM
        val zT = top.zTrailNorm[idx] * lenM
        val chord = (zL - zT).coerceAtLeast(0.015f)
        val thick = chord * tc
        val upper = ArrayList<Vec3f>(chordSamples)
        val lower = ArrayList<Vec3f>(chordSamples)
        for (k in 0 until chordSamples) {
            val z = zL - nacaX[k] * chord
            val camber = sin(nacaX[k] * PI.toFloat()) * chord * 0.022f
            val dy = nacaT[k] * thick
            upper.add(Vec3f(x, camber + dy, z))
            lower.add(Vec3f(x, camber - dy * 0.65f, z))
        }
        return Pair(upper, lower)
    }

    var areaAcc = 0.0
    for (i in 0 until top.spanStations - 1) {
        if (!top.valid[i] || !top.valid[i + 1]) continue
        val (u0, l0) = stationRing(i)
        val (u1, l1) = stationRing(i + 1)
        val dx = spanM / (top.spanStations - 1)
        val cAvg = (((top.zLeadNorm[i] - top.zTrailNorm[i]) + (top.zLeadNorm[i + 1] - top.zTrailNorm[i + 1])) * 0.5f * lenM).coerceAtLeast(0f)
        areaAcc += (dx * cAvg).toDouble()

        val tag = if (abs((i + 0.5f) / (top.spanStations - 1) - 0.5f) < 0.09f) 1 else 0
        for (k in 0 until chordSamples - 1) {
            // Upper wing skin
            tris.add(MeshTri(u0[k], u1[k], u1[k + 1], tag))
            tris.add(MeshTri(u0[k], u1[k + 1], u0[k + 1], tag))
            // Lower wing skin
            tris.add(MeshTri(l0[k], l1[k + 1], l1[k], tag))
            tris.add(MeshTri(l0[k], l0[k + 1], l1[k + 1], tag))
        }
    }

    // 2. If Side CAD pic was uploaded, loft true fuselage & vertical tail silhouette along centerline!
    if (side != null) {
        val fuseHalfW = (spanM * 0.055f).coerceIn(0.03f, 0.11f)
        for (i in 0 until side.lenStations - 1) {
            if (!side.valid[i] || !side.valid[i + 1]) continue
            val u0 = i.toFloat() / (side.lenStations - 1)
            val u1 = (i + 1).toFloat() / (side.lenStations - 1)
            val z0 = (0.5f - u0) * lenM
            val z1 = (0.5f - u1) * lenM
            val w0 = fuseHalfW * sin(u0 * PI.toFloat()).coerceAtLeast(0.18f)
            val w1 = fuseHalfW * sin(u1 * PI.toFloat()).coerceAtLeast(0.18f)
            val yt0 = side.yTopNorm[i] * lenM
            val yb0 = side.yBotNorm[i] * lenM
            val yt1 = side.yTopNorm[i + 1] * lenM
            val yb1 = side.yBotNorm[i + 1] * lenM

            val tL0 = Vec3f(-w0, yt0, z0); val tR0 = Vec3f(w0, yt0, z0)
            val bL0 = Vec3f(-w0, yb0, z0); val bR0 = Vec3f(w0, yb0, z0)
            val tL1 = Vec3f(-w1, yt1, z1); val tR1 = Vec3f(w1, yt1, z1)
            val bL1 = Vec3f(-w1, yb1, z1); val bR1 = Vec3f(w1, yb1, z1)

            val pTag = if (u0 > 0.72f && yt0 > fuseHalfW * 1.1f) 2 else 1
            // Left, Right, Top, Bottom walls
            tris.add(MeshTri(tL0, tL1, bL1, pTag)); tris.add(MeshTri(tL0, bL1, bL0, pTag))
            tris.add(MeshTri(tR0, bR1, tR1, pTag)); tris.add(MeshTri(tR0, bR0, bR1, pTag))
            tris.add(MeshTri(tL0, tR0, tR1, pTag)); tris.add(MeshTri(tL0, tR1, tL1, pTag))
            tris.add(MeshTri(bL0, bR1, bR0, pTag)); tris.add(MeshTri(bL0, bL1, bR1, pTag))
        }
    }

    val ar = (spanM * spanM) / areaAcc.coerceAtLeast(0.01)
    val label = if (side != null) "CAD Reconstructed (Top + Side)" else "CAD Reconstructed (Top View)"
    return AirframeMesh3D(
        tris = tris,
        sourceLabel = label,
        halfSpanM = halfSpan,
        halfLenM = halfLen,
        extractedAreaM2 = areaAcc.coerceAtLeast(0.02),
        extractedAspectRatio = ar,
        extractedSweepDeg = top.estimatedSweepDeg,
        extractedMeanChordMm = ((areaAcc / spanM) * 1000.0).roundToInt()
    )
}

// ======================= DIRECT .STL / .OBJ CAD PARSER =======================

private fun parseStlOrObjFromUri(context: Context, uri: Uri, displayName: String): AirframeMesh3D? {
    val bytes = context.contentResolver.openInputStream(uri)?.use { input ->
        val bis = BufferedInputStream(input)
        val out = ByteArrayOutputStream()
        val buf = ByteArray(16384)
        var total = 0
        while (true) {
            val n = bis.read(buf)
            if (n <= 0) break
            total += n
            if (total > 24 * 1024 * 1024) break // Cap at 24MB for mobile RAM safety
            out.write(buf, 0, n)
        }
        out.toByteArray()
    } ?: return null

    val lower = displayName.lowercase()
    val rawTris = when {
        lower.endsWith(".obj") -> parseObjBytes(bytes)
        else -> parseStlBytes(bytes)
    }
    if (rawTris.isEmpty()) return null

    // Normalize bounding box so largest horizontal axis = X (wingspan), second = Z (length), vertical = Y
    var minX = Float.MAX_VALUE; var maxX = -Float.MAX_VALUE
    var minY = Float.MAX_VALUE; var maxY = -Float.MAX_VALUE
    var minZ = Float.MAX_VALUE; var maxZ = -Float.MAX_VALUE
    for (t in rawTris) {
        for (v in listOf(t.a, t.b, t.c)) {
            if (v.x < minX) minX = v.x; if (v.x > maxX) maxX = v.x
            if (v.y < minY) minY = v.y; if (v.y > maxY) maxY = v.y
            if (v.z < minZ) minZ = v.z; if (v.z > maxZ) maxZ = v.z
        }
    }
    val cx = (minX + maxX) * 0.5f
    val cy = (minY + maxY) * 0.5f
    val cz = (minZ + maxZ) * 0.5f
    val sx = (maxX - minX).coerceAtLeast(1e-4f)
    val sy = (maxY - minY).coerceAtLeast(1e-4f)
    val sz = (maxZ - minZ).coerceAtLeast(1e-4f)
    val maxSpanRaw = max(sx, max(sy, sz))

    // Remap axes so largest extent is X (wingspan), smallest is Y (thickness/height)
    val remap: (Vec3f) -> Vec3f = { v ->
        val dx = (v.x - cx) / maxSpanRaw
        val dy = (v.y - cy) / maxSpanRaw
        val dz = (v.z - cz) / maxSpanRaw
        if (sz < sy && sz < sx) {
            // CAD Z-up convention (SolidWorks/Fusion/Blender STL) -> convert Z-up to Y-up
            if (sx >= sy) Vec3f(dx, dz, dy) else Vec3f(dy, dz, dx)
        } else {
            if (sx >= sz) Vec3f(dx, dy, dz) else Vec3f(dz, dy, dx)
        }
    }

    val normTris = rawTris.map { t ->
        val a = remap(t.a); val b = remap(t.b); val c = remap(t.c)
        val avgAbsX = (abs(a.x) + abs(b.x) + abs(c.x)) / 3f
        MeshTri(a, b, c, if (avgAbsX < 0.08f) 1 else 0)
    }

    return AirframeMesh3D(
        tris = normTris,
        sourceLabel = "3D CAD: $displayName",
        halfSpanM = 0.5f,
        halfLenM = 0.35f
    )
}

private fun scaleImportedMesh(raw: AirframeMesh3D, spec: AirframeSpec): AirframeMesh3D {
    val spanM = spec.wingspanMm / 1000f
    val scaled = raw.tris.map { t -> MeshTri(t.a * spanM, t.b * spanM, t.c * spanM, t.partTag) }
    return raw.copy(
        tris = scaled,
        halfSpanM = spanM * 0.5f,
        halfLenM = (spec.lengthMm / 1000f) * 0.5f
    )
}

private fun parseStlBytes(bytes: ByteArray): List<MeshTri> {
    if (bytes.size < 84) return emptyList()
    val bb = ByteBuffer.wrap(bytes).order(ByteOrder.LITTLE_ENDIAN)
    val triCount = bb.getInt(80)
    val expectedBinarySize = 84L + triCount.toLong() * 50L
    val isBinary = triCount > 0 && abs(bytes.size.toLong() - expectedBinarySize) <= 64L

    val maxTris = 1600
    if (isBinary) {
        val stride = max(1, triCount / maxTris)
        val result = ArrayList<MeshTri>(min(triCount, maxTris + 16))
        var i = 0
        while (i < triCount) {
            val base = 84 + i * 50
            if (base + 48 > bytes.size) break
            val ax = bb.getFloat(base + 12); val ay = bb.getFloat(base + 16); val az = bb.getFloat(base + 20)
            val bx = bb.getFloat(base + 24); val by = bb.getFloat(base + 28); val bz = bb.getFloat(base + 32)
            val cx = bb.getFloat(base + 36); val cy = bb.getFloat(base + 40); val cz = bb.getFloat(base + 44)
            result.add(MeshTri(Vec3f(ax, ay, az), Vec3f(bx, by, bz), Vec3f(cx, cy, cz)))
            i += stride
        }
        return result
    }

    // ASCII STL fallback
    val text = bytes.toString(Charsets.UTF_8)
    val verts = ArrayList<Vec3f>(3000)
    for (line in text.lineSequence()) {
        val t = line.trim()
        if (t.startsWith("vertex ")) {
            val parts = t.split(Regex("\\s+"))
            if (parts.size >= 4) {
                val x = parts[1].toFloatOrNull() ?: continue
                val y = parts[2].toFloatOrNull() ?: continue
                val z = parts[3].toFloatOrNull() ?: continue
                verts.add(Vec3f(x, y, z))
            }
        }
    }
    val totalTris = verts.size / 3
    if (totalTris == 0) return emptyList()
    val stride = max(1, totalTris / maxTris)
    val result = ArrayList<MeshTri>(min(totalTris, maxTris + 16))
    var i = 0
    while (i < totalTris) {
        result.add(MeshTri(verts[i * 3], verts[i * 3 + 1], verts[i * 3 + 2]))
        i += stride
    }
    return result
}

private fun parseObjBytes(bytes: ByteArray): List<MeshTri> {
    val text = bytes.toString(Charsets.UTF_8)
    val verts = ArrayList<Vec3f>(2000)
    val allTris = ArrayList<MeshTri>(2000)
    for (line in text.lineSequence()) {
        val t = line.trim()
        if (t.startsWith("v ")) {
            val p = t.split(Regex("\\s+"))
            if (p.size >= 4) {
                val x = p[1].toFloatOrNull() ?: continue
                val y = p[2].toFloatOrNull() ?: continue
                val z = p[3].toFloatOrNull() ?: continue
                verts.add(Vec3f(x, y, z))
            }
        } else if (t.startsWith("f ")) {
            val p = t.split(Regex("\\s+")).drop(1)
            val idxs = p.mapNotNull { tok ->
                val rawIdx = tok.substringBefore("/").toIntOrNull() ?: return@mapNotNull null
                val resolved = if (rawIdx < 0) verts.size + rawIdx else rawIdx - 1
                resolved.takeIf { it in verts.indices }
            }
            for (k in 1 until idxs.size - 1) {
                allTris.add(MeshTri(verts[idxs[0]], verts[idxs[k]], verts[idxs[k + 1]]))
            }
        }
    }
    val maxTris = 1600
    if (allTris.size <= maxTris) return allTris
    val stride = max(1, allTris.size / maxTris)
    return allTris.filterIndexed { idx, _ -> idx % stride == 0 }
}

// ======================= PARAMETRIC 3D AIRFRAME GENERATOR =======================

private fun buildParametricAirframeMesh(frameType: FrameType, spec: AirframeSpec): AirframeMesh3D {
    val tris = ArrayList<MeshTri>(320)
    val spanM = spec.wingspanMm / 1000f
    val halfSpan = spanM * 0.5f
    val lenM = spec.lengthMm / 1000f
    val halfLen = lenM * 0.5f
    val chordM = spec.meanChordMm / 1000f
    val tc = (spec.thicknessPct / 100.0).toFloat().coerceIn(0.06f, 0.20f)
    val sweepTan = tan(Math.toRadians(spec.sweepDeg)).toFloat()

    // 1. Wing loft (left & right halves, 10 stations each for smooth bending deflection!)
    val stations = 10
    val nacaX = floatArrayOf(0.0f, 0.14f, 0.35f, 0.65f, 1.0f)
    val nacaT = floatArrayOf(0.0f, 0.48f, 0.46f, 0.28f, 0.02f)

    fun wingSection(sideSign: Float, frac: Float): Pair<List<Vec3f>, List<Vec3f>> {
        val x = sideSign * frac * halfSpan
        val taper = 1.18f - 0.36f * frac
        val c = chordM * taper
        val zLead = (if (frameType == FrameType.FLYING_WING) halfLen * 0.48f else halfLen * 0.22f) - frac * halfSpan * sweepTan
        val thick = c * tc
        val dihedralY = frac * halfSpan * 0.04f
        val up = ArrayList<Vec3f>(nacaX.size)
        val lo = ArrayList<Vec3f>(nacaX.size)
        for (k in nacaX.indices) {
            val z = zLead - nacaX[k] * c
            val dy = nacaT[k] * thick
            up.add(Vec3f(x, dihedralY + dy, z))
            lo.add(Vec3f(x, dihedralY - dy * 0.6f, z))
        }
        return Pair(up, lo)
    }

    for (side in listOf(-1f, 1f)) {
        for (i in 0 until stations) {
            val (u0, l0) = wingSection(side, i.toFloat() / stations)
            val (u1, l1) = wingSection(side, (i + 1).toFloat() / stations)
            for (k in 0 until nacaX.size - 1) {
                if (side > 0f) {
                    tris.add(MeshTri(u0[k], u1[k], u1[k + 1], 0))
                    tris.add(MeshTri(u0[k], u1[k + 1], u0[k + 1], 0))
                    tris.add(MeshTri(l0[k], l1[k + 1], l1[k], 0))
                    tris.add(MeshTri(l0[k], l0[k + 1], l1[k + 1], 0))
                } else {
                    tris.add(MeshTri(u0[k], u1[k + 1], u1[k], 0))
                    tris.add(MeshTri(u0[k], u0[k + 1], u1[k + 1], 0))
                    tris.add(MeshTri(l0[k], l1[k], l1[k + 1], 0))
                    tris.add(MeshTri(l0[k], l1[k + 1], l0[k + 1], 0))
                }
            }
        }
    }

    // 2. Fuselage pod (octagonal loft from nose +halfLen to tail -halfLen)
    val fZ = floatArrayOf(halfLen, halfLen * 0.65f, halfLen * 0.15f, -halfLen * 0.45f, -halfLen)
    val fW = floatArrayOf(0.012f, 0.055f, 0.062f, 0.044f, 0.018f).map { it * (spanM / 1.2f) }
    val fH = floatArrayOf(0.012f, 0.048f, 0.056f, 0.040f, 0.018f).map { it * (spanM / 1.2f) }
    for (i in 0 until fZ.size - 1) {
        val r0 = listOf(
            Vec3f(0f, fH[i], fZ[i]), Vec3f(fW[i], 0f, fZ[i]),
            Vec3f(0f, -fH[i] * 0.8f, fZ[i]), Vec3f(-fW[i], 0f, fZ[i])
        )
        val r1 = listOf(
            Vec3f(0f, fH[i + 1], fZ[i + 1]), Vec3f(fW[i + 1], 0f, fZ[i + 1]),
            Vec3f(0f, -fH[i + 1] * 0.8f, fZ[i + 1]), Vec3f(-fW[i + 1], 0f, fZ[i + 1])
        )
        for (k in 0..3) {
            val kn = (k + 1) % 4
            tris.add(MeshTri(r0[k], r0[kn], r1[kn], 1))
            tris.add(MeshTri(r0[k], r1[kn], r1[k], 1))
        }
    }

    // 3. Tail / Winglets per FrameType
    when (frameType) {
        FrameType.FLYING_WING -> {
            // Vertical tip winglets
            val tipZ = halfLen * 0.48f - halfSpan * sweepTan
            val tipC = chordM * 0.82f
            val tipY = halfSpan * 0.04f
            for (side in listOf(-1f, 1f)) {
                val x = side * halfSpan
                val a = Vec3f(x, tipY, tipZ)
                val b = Vec3f(x, tipY, tipZ - tipC)
                val c = Vec3f(x, tipY + tipC * 0.72f, tipZ - tipC * 1.15f)
                val d = Vec3f(x, tipY + tipC * 0.55f, tipZ - tipC * 0.45f)
                tris.add(MeshTri(a, b, c, 2)); tris.add(MeshTri(a, c, d, 2))
            }
        }
        FrameType.VTAIL_PLANE -> {
            val tailW = halfSpan * 0.34f
            val tailH = tailW * 0.85f
            val z0 = -halfLen * 0.72f
            val z1 = -halfLen
            for (side in listOf(-1f, 1f)) {
                val r0 = Vec3f(0f, 0.01f, z0); val r1 = Vec3f(0f, 0.01f, z1)
                val t0 = Vec3f(side * tailW, tailH, z0 - 0.04f); val t1 = Vec3f(side * tailW, tailH, z1 - 0.03f)
                tris.add(MeshTri(r0, t0, t1, 2)); tris.add(MeshTri(r0, t1, r1, 2))
            }
        }
        else -> {
            // Standard horizontal stabilizer + vertical fin
            val hSpan = halfSpan * 0.38f
            val z0 = -halfLen * 0.74f
            val z1 = -halfLen
            val hl = Vec3f(-hSpan, 0.01f, z0); val hr = Vec3f(hSpan, 0.01f, z0)
            val hrb = Vec3f(hSpan, 0.01f, z1); val hlb = Vec3f(-hSpan, 0.01f, z1)
            tris.add(MeshTri(hl, hr, hrb, 2)); tris.add(MeshTri(hl, hrb, hlb, 2))
            val vTop = Vec3f(0f, halfSpan * 0.24f, z1 - 0.03f)
            val vLead = Vec3f(0f, 0.01f, z0)
            val vTrail = Vec3f(0f, 0.01f, z1)
            tris.add(MeshTri(vLead, vTop, vTrail, 2))
        }
    }

    return AirframeMesh3D(
        tris = tris,
        sourceLabel = "Parametric ${frameType.displayName}",
        halfSpanM = halfSpan,
        halfLenM = halfLen
    )
}

// ======================= 3D RENDERER (CAD / STRESS / AERO) =======================

private fun heatColor(ratio: Float): Color {
    val t = ratio.coerceIn(0f, 1.35f) / 1.35f
    return when {
        t < 0.25f -> lerpColor(Color(0xFF1565C0), Color(0xFF00BCD4), t / 0.25f)
        t < 0.50f -> lerpColor(Color(0xFF00BCD4), Color(0xFF66BB6A), (t - 0.25f) / 0.25f)
        t < 0.75f -> lerpColor(Color(0xFF66BB6A), Color(0xFFFFEE58), (t - 0.50f) / 0.25f)
        else -> lerpColor(Color(0xFFFFEE58), Color(0xFFE53935), (t - 0.75f) / 0.25f)
    }
}

private fun lerpColor(a: Color, b: Color, t: Float): Color {
    val f = t.coerceIn(0f, 1f)
    return Color(
        red = a.red + (b.red - a.red) * f,
        green = a.green + (b.green - a.green) * f,
        blue = a.blue + (b.blue - a.blue) * f,
        alpha = a.alpha + (b.alpha - a.alpha) * f
    )
}

private data class ProjectedTri(
    val p0: Offset,
    val p1: Offset,
    val p2: Offset,
    val depth: Float,
    val fill: Color,
    val stroke: Color
)

private fun DrawScope.drawAirframeLab3D(
    mesh: AirframeMesh3D,
    spec: AirframeSpec,
    viewMode: LabViewMode,
    showWireframe: Boolean,
    stress: StressResult,
    aero: AeroResult,
    isNetImpact: Boolean,
    aoaDeg: Float,
    animPhase: Float,
    orbitYawDeg: Float,
    orbitPitchDeg: Float,
    zoomScale: Float
) {
    val refScale = max(mesh.halfSpanM, mesh.halfLenM).coerceAtLeast(0.25f)
    val camDist = (refScale * 3.1f) / zoomScale.coerceIn(0.4f, 3.0f)
    val yawR = Math.toRadians(orbitYawDeg.toDouble()).toFloat()
    val pitchR = Math.toRadians(orbitPitchDeg.toDouble()).toFloat()

    val camPos = Vec3f(
        camDist * cos(pitchR) * sin(yawR),
        camDist * sin(pitchR),
        camDist * cos(pitchR) * cos(yawR)
    )
    val camFwd = (Vec3f(0f, 0f, 0f) - camPos).normalized()
    val worldUp = Vec3f(0f, 1f, 0f)
    val camRight = worldUp.cross(camFwd).normalized()
    val camUp = camFwd.cross(camRight).normalized()

    val focal = min(size.width, size.height) * 1.15f
    val cx = size.width * 0.5f
    val cy = size.height * 0.52f

    fun project(p: Vec3f): Pair<Offset, Float>? {
        val rel = p - camPos
        val zCam = rel.dot(camFwd)
        if (zCam <= 0.05f) return null
        val xCam = rel.dot(camRight)
        val yCam = rel.dot(camUp)
        return Pair(Offset(cx + (xCam / zCam) * focal, cy - (yCam / zCam) * focal), zCam)
    }

    // 1. Draw subtle reference CAD floor grid below aircraft
    val gridY = -refScale * 0.42f
    val gridExtent = refScale * 1.35f
    val gridSteps = 6
    val gridColor = Color(0x284FC3F7)
    for (i in -gridSteps..gridSteps) {
        val v = (i.toFloat() / gridSteps) * gridExtent
        val a1 = project(Vec3f(-gridExtent, gridY, v))
        val b1 = project(Vec3f(gridExtent, gridY, v))
        if (a1 != null && b1 != null) drawLine(gridColor, a1.first, b1.first, strokeWidth = 1f)
        val a2 = project(Vec3f(v, gridY, -gridExtent))
        val b2 = project(Vec3f(v, gridY, gridExtent))
        if (a2 != null && b2 != null) drawLine(gridColor, a2.first, b2.first, strokeWidth = 1f)
    }

    // Exaggerate wing bending slightly so user sees structural flex clearly during Stress Test
    val visualDeflM = if (viewMode == LabViewMode.STRESS && !isNetImpact) {
        ((stress.tipDeflectionMm / 1000.0).toFloat() * 1.8f).coerceIn(0f, mesh.halfSpanM * 0.35f)
    } else {
        0f
    }

    fun deformVertex(v: Vec3f): Vec3f {
        if (visualDeflM <= 0.0005f) return v
        val spanFrac = (abs(v.x) / mesh.halfSpanM.coerceAtLeast(0.1f)).coerceIn(0f, 1.2f)
        return Vec3f(v.x, v.y + visualDeflM * spanFrac * spanFrac, v.z)
    }

    val lightDir = Vec3f(0.45f, 0.82f, 0.36f).normalized()
    val stressRatioRoot = (1.0 / stress.safetyFactor.coerceAtLeast(0.15)).toFloat()
    val projectedTris = ArrayList<ProjectedTri>(mesh.tris.size)

    for (t in mesh.tris) {
        val va = deformVertex(t.a)
        val vb = deformVertex(t.b)
        val vc = deformVertex(t.c)
        val pa = project(va) ?: continue
        val pb = project(vb) ?: continue
        val pc = project(vc) ?: continue

        val n = (vb - va).cross(vc - va).normalized()
        val shade = (0.42f + 0.58f * abs(n.dot(lightDir))).coerceIn(0.30f, 1.0f)
        val avgX = (va.x + vb.x + vc.x) / 3f
        val avgY = (va.y + vb.y + vc.y) / 3f
        val avgZ = (va.z + vb.z + vc.z) / 3f
        val spanFrac = (abs(avgX) / mesh.halfSpanM.coerceAtLeast(0.1f)).coerceIn(0f, 1f)

        val baseColor = when (viewMode) {
            LabViewMode.MODEL -> when (t.partTag) {
                1 -> Color(0xFFE0E8F0)
                2 -> Color(0xFFFFB74D)
                else -> Color(0xFF42A5F5)
            }

            LabViewMode.STRESS -> {
                if (isNetImpact) {
                    // Highlight nose & leading-edge deceleration impact zone!
                    val noseProx = ((avgZ / mesh.halfLenM.coerceAtLeast(0.1f)) * 0.5f + 0.5f).coerceIn(0f, 1f)
                    val localStress = (stressRatioRoot * noseProx * noseProx * 1.25f)
                    heatColor(localStress)
                } else {
                    // Cantilever root bending distribution M(s) ~ (1 - s)^2.15
                    val momentFactor = (1f - spanFrac).pow(2.15f)
                    val localStress = stressRatioRoot * (0.15f + 0.95f * momentFactor)
                    heatColor(localStress)
                }
            }

            LabViewMode.AERO -> {
                val liftNorm = (aero.cl / 1.25).toFloat().coerceIn(0f, 1.2f)
                val elliptic = sqrt((1f - spanFrac * spanFrac).coerceAtLeast(0f))
                if (aero.isStalled) {
                    lerpColor(Color(0xFFFFA726), Color(0xFFE53935), elliptic)
                } else if (avgY >= 0f) {
                    // Upper wing low-pressure suction zone (cool cyan-blue)
                    lerpColor(Color(0xFF4FC3F7), Color(0xFF00E5FF), (liftNorm * elliptic).coerceIn(0f, 1f))
                } else {
                    // Lower wing high-pressure zone (warm amber)
                    lerpColor(Color(0xFF81C784), Color(0xFFFFB74D), (liftNorm * elliptic).coerceIn(0f, 1f))
                }
            }
        }

        val shaded = Color(
            red = (baseColor.red * shade).coerceIn(0f, 1f),
            green = (baseColor.green * shade).coerceIn(0f, 1f),
            blue = (baseColor.blue * shade).coerceIn(0f, 1f),
            alpha = 0.94f
        )
        val wireCol = if (showWireframe) Color(0xAAFFFFFF) else shaded.copy(alpha = 0.45f)
        val depth = (pa.second + pb.second + pc.second) / 3f
        projectedTris.add(ProjectedTri(pa.first, pb.first, pc.first, depth, shaded, wireCol))
    }

    projectedTris.sortByDescending { it.depth }
    for (pt in projectedTris) {
        val path = Path().apply {
            moveTo(pt.p0.x, pt.p0.y)
            lineTo(pt.p1.x, pt.p1.y)
            lineTo(pt.p2.x, pt.p2.y)
            close()
        }
        drawPath(path, color = pt.fill)
        drawPath(path, color = pt.stroke, style = Stroke(width = if (showWireframe) 1.1f else 0.5f))
    }

    // 2. Draw CG Marker (Yellow) & Aerodynamic Center (Cyan) in MODEL mode
    if (viewMode == LabViewMode.MODEL) {
        val cgShift = ((0.25 - spec.cgMacPct / 100.0) * (spec.meanChordMm / 1000.0)).toFloat()
        val cgP = project(Vec3f(0f, 0.04f, cgShift))
        if (cgP != null) {
            drawCircle(Color(0xFFFFEA00), radius = 6.5f, center = cgP.first)
            drawCircle(Color.Black, radius = 6.5f, center = cgP.first, style = Stroke(width = 1.6f))
        }
    }

    // 3. Draw Animated 3D Airflow Streamlines & Wingtip Vortices in AERO mode
    if (viewMode == LabViewMode.AERO) {
        val aoaRad = Math.toRadians(aoaDeg.toDouble()).toFloat()
        val downwash = (aero.cl * 0.14).toFloat().coerceIn(0f, 0.35f)
        val streamLanes = listOf(-0.85f, -0.52f, -0.22f, 0.0f, 0.22f, 0.52f, 0.85f)
        val streamColor = if (aero.isStalled) Color(0xCCFF7043) else Color(0xCC4FC3F7)

        for (lane in streamLanes) {
            val x = lane * mesh.halfSpanM
            val pts = ArrayList<Offset>(14)
            for (k in 0..13) {
                val u = (k.toFloat() / 13f)
                val z = mesh.halfLenM * 1.45f - u * (mesh.halfLenM * 3.1f)
                val overWing = exp(-((z / (mesh.halfLenM * 0.55f)).pow(2)))
                val stallWave = if (aero.isStalled && z < 0f) sin((u * 18f - animPhase * 2f * PI.toFloat()).toDouble()).toFloat() * 0.06f * refScale else 0f
                val y = (z * sin(aoaRad) * 0.35f) + overWing * (0.10f * refScale) - (if (z < 0f) abs(z) * downwash * 0.55f else 0f) + stallWave
                project(Vec3f(x, y, z))?.let { pts.add(it.first) }
            }
            for (k in 0 until pts.size - 1) {
                val pulse = 0.35f + 0.65f * ((sin(((k.toFloat() / pts.size - animPhase) * 2f * PI.toFloat()).toDouble()) + 1.0) * 0.5).toFloat()
                drawLine(streamColor.copy(alpha = pulse), pts[k], pts[k + 1], strokeWidth = 2.0f, cap = StrokeCap.Round)
            }
        }

        // Trailing Wingtip Vortices (spiral intensity proportional to CL)
        val vortexRad = (0.04f + 0.055f * aero.cl.toFloat().coerceIn(0f, 1.4f)) * refScale
        for (side in listOf(-1f, 1f)) {
            val vPts = ArrayList<Offset>(18)
            for (k in 0..17) {
                val u = k.toFloat() / 17f
                val z = -mesh.halfLenM * 0.15f - u * mesh.halfLenM * 1.75f
                val ang = side * (u * 14f - animPhase * 2f * PI.toFloat())
                val r = vortexRad * (0.4f + u * 0.9f)
                val vx = side * mesh.halfSpanM + cos(ang) * r
                val vy = sin(ang) * r - u * downwash * 0.35f * refScale
                project(Vec3f(vx, vy, z))?.let { vPts.add(it.first) }
            }
            for (k in 0 until vPts.size - 1) {
                drawLine(Color(0xAA00E5FF), vPts[k], vPts[k + 1], strokeWidth = 2.2f, cap = StrokeCap.Round)
            }
        }
    }
}

private fun resolveUriDisplayName(context: Context, uri: Uri): String {
    return runCatching {
        context.contentResolver.query(uri, null, null, null, null)?.use { c ->
            val idx = c.getColumnIndex(android.provider.OpenableColumns.DISPLAY_NAME)
            if (idx >= 0 && c.moveToFirst()) c.getString(idx) else null
        }
    }.getOrNull() ?: uri.lastPathSegment?.substringAfterLast("/") ?: "cad_file"
}
