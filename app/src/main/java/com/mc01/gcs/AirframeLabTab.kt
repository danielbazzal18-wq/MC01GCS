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
import com.mc01.gcs.v61.BatteryProfile
import com.mc01.gcs.v61.FlightTimeEstimator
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

internal data class Vec3f(val x: Float, val y: Float, val z: Float) {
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

internal data class MeshTri(
    val a: Vec3f,
    val b: Vec3f,
    val c: Vec3f,
    val partTag: Int = 0 // 0 = wing, 1 = fuselage, 2 = tail
)

internal data class ImportedCadMetrics(
    val wingspanMm: Int,
    val lengthMm: Int,
    val heightMm: Int,
    val meanChordMm: Int,
    val thicknessPct: Double,
    val sweepDeg: Double,
    val planformFillRatio: Double // area / (span * length)
)

internal data class AirframeMesh3D(
    val tris: List<MeshTri>,
    val sourceLabel: String,
    val halfSpanM: Float,
    val halfLenM: Float,
    val baseSpanMm: Float = 1200f,
    val baseLenMm: Float = 780f,
    val baseHeightMm: Float = 180f,
    val planformFillRatio: Double? = null,
    val extractedAreaM2: Double? = null,
    val extractedAspectRatio: Double? = null,
    val extractedSweepDeg: Double? = null,
    val extractedMeanChordMm: Int? = null,
    val importedMetrics: ImportedCadMetrics? = null
)

internal data class AeroResult(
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
    val reynoldsNumber: Double,
    val thrustToWeight: Double,
    val staticThrustN: Double,
    val dynamicThrustN: Double,
    val propPitchSpeedMs: Double,
    val maxLevelSpeedMs: Double,
    val topThrustLimitedSpeedMs: Double,
    val recommendedCruiseMs: Double,
    val maxClimbRateMs: Double,
    val throttleRequiredPct: Double,
    val canSustainLevelFlight: Boolean,
    val peakMotorElecW: Double
)

internal data class StressResult(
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

internal data class TopSilhouette(
    val spanStations: Int,
    val zLeadNorm: FloatArray,
    val zTrailNorm: FloatArray,
    val valid: BooleanArray,
    val areaFraction: Double,
    val estimatedSweepDeg: Double
)

internal data class SideSilhouette(
    val lenStations: Int,
    val yTopNorm: FloatArray,
    val yBotNorm: FloatArray,
    val valid: BooleanArray
)

internal data class CadLabState(
    val topPicName: String = "None",
    val sidePicName: String = "None",
    val topSil: TopSilhouette? = null,
    val sideSil: SideSilhouette? = null,
    val importedRawMesh: AirframeMesh3D? = null,
    val assemblyParts: List<AssemblyPart> = emptyList(),
    val selectedPartId: String? = null,
    val assemblyAlignment: AssemblyAlignment? = null,
    val tailMechConfig: TailMechanismConfig = TailMechanismConfig()
)

internal data class TestedAirframeProfile(
    val sourceLabel: String,
    val simTris: List<MeshTri>,
    val halfSpanM: Float,
    val halfLenM: Float,
    val spec: AirframeSpec,
    val wingAreaM2: Double,
    val aspectRatio: Double,
    val wingLoadingGDm2: Double,
    val stallSpeedMs: Double,
    val recommendedCruiseMs: Double,
    val safeApproachMs: Double,
    val ldRatio: Double,
    val maxSafeG: Double,
    val netStopDistM: Double,
    val motorThrustGrams: Int = 1150,
    val thrustToWeight: Double = 0.85,
    val staticThrustN: Double = 11.28,
    val propPitchSpeedMs: Double = 37.3,
    val maxLevelSpeedMs: Double = 26.0,
    val topThrustLimitedSpeedMs: Double = 26.0,
    val maxClimbRateMs: Double = 7.0,
    val canSustainLevelFlight: Boolean = true,
    val movingSurfaces: List<SimMovingSurface> = emptyList(),
    val flapAreaM2: Double = 0.0,
    val flapClBoostMax: Double = 0.0,
    val tailMechanismRig: SimTailMechanismRig? = null
)

internal fun recomputeTestedProfilePropulsion(
    profile: TestedAirframeProfile,
    newThrustGrams: Int,
    frameType: FrameType,
    weather: FlightWeather
): TestedAirframeProfile {
    val updatedSpec = profile.spec.copy(motorThrustGrams = newThrustGrams.coerceIn(100, 40000))
    val dummyMesh = AirframeMesh3D(
        tris = emptyList(),
        sourceLabel = profile.sourceLabel,
        halfSpanM = profile.halfSpanM,
        halfLenM = profile.halfLenM,
        extractedAreaM2 = profile.wingAreaM2
    )
    val aero = computeAirframeAero(
        spec = updatedSpec,
        mesh = dummyMesh,
        frameType = frameType,
        weather = weather,
        airspeedMs = profile.recommendedCruiseMs,
        aoaDeg = 4.0
    )
    return profile.copy(
        spec = updatedSpec,
        stallSpeedMs = aero.stallSpeedMs,
        recommendedCruiseMs = aero.recommendedCruiseMs,
        safeApproachMs = aero.safeApproachMs,
        ldRatio = aero.ldRatio,
        motorThrustGrams = updatedSpec.motorThrustGrams,
        thrustToWeight = aero.thrustToWeight,
        staticThrustN = aero.staticThrustN,
        propPitchSpeedMs = aero.propPitchSpeedMs,
        maxLevelSpeedMs = aero.maxLevelSpeedMs,
        topThrustLimitedSpeedMs = aero.topThrustLimitedSpeedMs,
        maxClimbRateMs = aero.maxClimbRateMs,
        canSustainLevelFlight = aero.canSustainLevelFlight
    )
}

internal fun buildSimLightweightTris(mesh: AirframeMesh3D, maxSimTris: Int = 1150): List<MeshTri> {
    if (mesh.tris.size <= maxSimTris) return mesh.tris
    // Watertight re-clustering down to ~1,000 tris for buttery 30 FPS terrain+aircraft rendering in 3D Sim
    var minX = Float.MAX_VALUE; var maxX = -Float.MAX_VALUE
    var minY = Float.MAX_VALUE; var maxY = -Float.MAX_VALUE
    var minZ = Float.MAX_VALUE; var maxZ = -Float.MAX_VALUE
    val raw = FloatArray(mesh.tris.size * 9)
    var idx = 0
    for (t in mesh.tris) {
        for (v in listOf(t.a, t.b, t.c)) {
            raw[idx++] = v.x; raw[idx++] = v.y; raw[idx++] = v.z
            if (v.x < minX) minX = v.x; if (v.x > maxX) maxX = v.x
            if (v.y < minY) minY = v.y; if (v.y > maxY) maxY = v.y
            if (v.z < minZ) minZ = v.z; if (v.z > maxZ) maxZ = v.z
        }
    }
    val maxExt = max(maxX - minX, max(maxY - minY, maxZ - minZ)).coerceAtLeast(1e-4f)
    val clustered = decimateWatertightVertexCluster(raw, minX, minY, minZ, maxExt, targetMaxTris = maxSimTris)
    if (clustered.isEmpty()) return mesh.tris.take(maxSimTris)
    val halfSpan = mesh.halfSpanM.coerceAtLeast(0.05f)
    val halfLen = mesh.halfLenM.coerceAtLeast(0.05f)
    return clustered.map { t ->
        val avgAbsX = (abs(t.a.x) + abs(t.b.x) + abs(t.c.x)) / 3f
        val avgZ = (t.a.z + t.b.z + t.c.z) / 3f
        val tag = when {
            avgZ < -halfLen * 0.60f -> 2
            avgAbsX < halfSpan * 0.20f -> 1
            else -> 0
        }
        MeshTri(t.a, t.b, t.c, tag)
    }
}

@Composable
internal fun AirframeLabTab(
    mainHandler: Handler,
    frameType: FrameType,
    aircraftName: String,
    weather: FlightWeather,
    approachConfig: ApproachConfig,
    batteryProfile: BatteryProfile,
    onOpenBatteryConfig: () -> Unit,
    airframeSpec: AirframeSpec,
    onAirframeSpecChange: (AirframeSpec) -> Unit,
    cadLabState: CadLabState,
    onCadLabStateChange: (CadLabState) -> Unit,
    deployedAirframe: TestedAirframeProfile?,
    onDeployToSim3D: (TestedAirframeProfile) -> Unit,
    onApplyApproachSpeed: (Double) -> Unit,
    onStatus: (String) -> Unit
) {
    val context = LocalContext.current

    var viewMode by remember { mutableStateOf(LabViewMode.MODEL) }
    var rightSubTab by remember { mutableIntStateOf(0) } // 0 = CAD, 1 = Parts, 2 = Stress, 3 = Aero
    var showWireframe by remember { mutableStateOf(false) }
    var showXRayShell by remember { mutableStateOf(false) }
    var tailPitchCmd by remember { mutableFloatStateOf(0f) } // -1..+1
    var tailRollCmd by remember { mutableFloatStateOf(0f) }  // -1..+1
    var tailAutoSweep by remember { mutableStateOf(false) }

    // Orbit 3D camera
    var orbitYawDeg by remember { mutableFloatStateOf(38f) }
    var orbitPitchDeg by remember { mutableFloatStateOf(24f) }
    var zoomScale by remember { mutableFloatStateOf(1.0f) }

    // Hoisted CAD upload & Multi-Part Assembly states (persist cleanly across tab switches!)
    val topPicName = cadLabState.topPicName
    val sidePicName = cadLabState.sidePicName
    val topSil = cadLabState.topSil
    val sideSil = cadLabState.sideSil
    val importedRawMesh = cadLabState.importedRawMesh
    val assemblyParts = cadLabState.assemblyParts
    val tailMechCfg = cadLabState.tailMechConfig
    val selectedPartId = cadLabState.selectedPartId ?: assemblyParts.firstOrNull()?.id
    val selectedPart = assemblyParts.firstOrNull { it.id == selectedPartId }
    var isProcessingCad by remember { mutableStateOf(false) }
    var processingLabel by remember { mutableStateOf("Building watertight 3D airframe...") }
    var testDeflectDeg by remember { mutableFloatStateOf(0f) }
    var aeroFlapDeployPct by remember { mutableFloatStateOf(0f) }
    var pendingExportSelectedOnly by remember { mutableStateOf(true) }

    // Local editable String states so user can freely backspace, clear, and type numbers without cursor fighting!
    var weightText by remember { mutableStateOf(airframeSpec.weightGrams.toString()) }
    var thrustText by remember { mutableStateOf(airframeSpec.motorThrustGrams.toString()) }
    var spanText by remember { mutableStateOf(airframeSpec.wingspanMm.toString()) }
    var lenText by remember { mutableStateOf(airframeSpec.lengthMm.toString()) }
    var chordText by remember { mutableStateOf(airframeSpec.meanChordMm.toString()) }

    LaunchedEffect(airframeSpec.motorThrustGrams) {
        if (thrustText.toIntOrNull() != airframeSpec.motorThrustGrams) {
            thrustText = airframeSpec.motorThrustGrams.toString()
        }
    }

    fun syncTextFieldsFromSpec(s: AirframeSpec) {
        weightText = s.weightGrams.toString()
        thrustText = s.motorThrustGrams.toString()
        spanText = s.wingspanMm.toString()
        lenText = s.lengthMm.toString()
        chordText = s.meanChordMm.toString()
    }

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

    // Live MC-01P90 Elevon Bench Sweep (alternates Pitch & Roll cycles when Auto Sweep is toggled on)
    LaunchedEffect(tailAutoSweep, tailMechCfg.enabled) {
        if (!tailAutoSweep || !tailMechCfg.enabled) return@LaunchedEffect
        var t = 0f
        while (tailAutoSweep && tailMechCfg.enabled) {
            t += 0.055f
            val cycle = (t % (4f * PI.toFloat()))
            if (cycle < 2f * PI.toFloat()) {
                tailPitchCmd = sin(cycle)
                tailRollCmd = 0f
            } else {
                tailPitchCmd = 0f
                tailRollCmd = sin(cycle)
            }
            delay(33L)
        }
    }

    fun syncSpecFromAssemblyParts(parts: List<AssemblyPart>, msgPrefix: String? = null) {
        val m = extractAssemblyMetricsFromParts(parts) ?: return
        val updated = airframeSpec.copy(
            wingspanMm = m.wingspanMm.coerceIn(150, 5000),
            lengthMm = m.lengthMm.coerceIn(150, 4000),
            meanChordMm = m.meanChordMm.coerceIn(30, 800),
            thicknessPct = m.thicknessPct.coerceIn(6.0, 22.0),
            sweepDeg = m.sweepDeg.coerceIn(0.0, 45.0)
        )
        onAirframeSpecChange(updated)
        syncTextFieldsFromSpec(updated)
        if (msgPrefix != null) {
            onStatus("$msgPrefix — Span ${m.wingspanMm}mm × Len ${m.lengthMm}mm (Chord ~${m.meanChordMm}mm)")
        }
    }

    fun updateAssemblyPart(partId: String, updater: (AssemblyPart) -> AssemblyPart) {
        val nextList = assemblyParts.map { if (it.id == partId) updater(it) else it }
        onCadLabStateChange(cadLabState.copy(assemblyParts = nextList))
    }

    // Apply orientation rotation to whole assembly (or single imported mesh) and re-extract aero metrics!
    fun transformImportedMesh(opLabel: String, rotateFn: (Vec3f) -> Vec3f) {
        if (assemblyParts.isNotEmpty()) {
            val rotatedParts = assemblyParts.map { p ->
                val arr = p.rawMmFloats
                val newArr = FloatArray(arr.size)
                var i = 0
                while (i + 2 < arr.size) {
                    val rv = rotateFn(Vec3f(arr[i], arr[i + 1], arr[i + 2]))
                    newArr[i] = rv.x; newArr[i + 1] = rv.y; newArr[i + 2] = rv.z
                    i += 3
                }
                val newDisp = p.displayTris.map { t -> MeshTri(rotateFn(t.a), rotateFn(t.b), rotateFn(t.c), t.partTag) }
                val newPos = rotateFn(Vec3f(p.posXmm, p.posYmm, p.posZmm))
                val newBase = rotateFn(p.basePosMm)
                p.copy(
                    rawMmFloats = newArr,
                    displayTris = newDisp,
                    basePosMm = newBase,
                    posXmm = newPos.x,
                    posYmm = newPos.y,
                    posZmm = newPos.z,
                    revision = p.revision + 1
                )
            }
            onCadLabStateChange(cadLabState.copy(assemblyParts = rotatedParts))
            syncSpecFromAssemblyParts(rotatedParts, opLabel)
            return
        }
        val cur = importedRawMesh ?: return
        val rotatedTris = cur.tris.map { t -> MeshTri(rotateFn(t.a), rotateFn(t.b), rotateFn(t.c), t.partTag) }
        val rebuilt = finalizeAlignedMeshFromMillimeterTris(rotatedTris, cur.sourceLabel)
        onCadLabStateChange(cadLabState.copy(importedRawMesh = rebuilt))
        rebuilt.importedMetrics?.let { m ->
            val updated = airframeSpec.copy(
                wingspanMm = m.wingspanMm.coerceIn(150, 5000),
                lengthMm = m.lengthMm.coerceIn(150, 4000),
                meanChordMm = m.meanChordMm.coerceIn(30, 800),
                thicknessPct = m.thicknessPct.coerceIn(6.0, 22.0),
                sweepDeg = m.sweepDeg.coerceIn(0.0, 45.0)
            )
            onAirframeSpecChange(updated)
            syncTextFieldsFromSpec(updated)
            onStatus("$opLabel -> Span ${m.wingspanMm}mm x Len ${m.lengthMm}mm (Chord ~${m.meanChordMm}mm)")
        }
    }

    val tailLeftNorm = (tailPitchCmd + tailRollCmd).coerceIn(-1f, 1f)
    val tailRightNorm = (tailPitchCmd - tailRollCmd).coerceIn(-1f, 1f)
    val useTailMix = tailMechCfg.enabled && (abs(tailPitchCmd) > 0.01f || abs(tailRollCmd) > 0.01f || tailAutoSweep)
    val elevonLeftTestDeg = if (useTailMix) tailLeftNorm * tailMechCfg.maxThrowDeg else null
    val elevonRightTestDeg = if (useTailMix) tailRightNorm * tailMechCfg.maxThrowDeg else null

    // Active 3D mesh + selected hinge line + flap area (supports Multi-Part Assembly, CAD Pics, or Parametric!)
    val assemblyPreview = remember(assemblyParts, selectedPartId, testDeflectDeg, elevonLeftTestDeg, elevonRightTestDeg, airframeSpec) {
        if (assemblyParts.isNotEmpty()) {
            buildAssembledPreview(
                parts = assemblyParts,
                selectedPartId = selectedPartId,
                testDeflectDeg = testDeflectDeg,
                spec = airframeSpec,
                elevonLeftDeg = elevonLeftTestDeg,
                elevonRightDeg = elevonRightTestDeg
            )
        } else {
            null
        }
    }

    val activeMesh = remember(
        assemblyPreview, importedRawMesh, topSil, sideSil, frameType,
        airframeSpec.wingspanMm, airframeSpec.lengthMm, airframeSpec.meanChordMm,
        airframeSpec.thicknessPct, airframeSpec.sweepDeg
    ) {
        when {
            assemblyPreview != null -> assemblyPreview.mesh
            importedRawMesh != null -> scaleImportedMesh(importedRawMesh, airframeSpec)
            topSil != null -> buildMeshFromCadSilhouettes(topSil, sideSil, airframeSpec)
            else -> buildParametricAirframeMesh(frameType, airframeSpec)
        }
    }

    val activeFlapAreaM2 = assemblyPreview?.flapAreaM2 ?: 0.0
    val activeFlapClBoostMax = remember(activeFlapAreaM2, activeMesh.extractedAreaM2, airframeSpec.wingspanMm, airframeSpec.meanChordMm) {
        if (activeFlapAreaM2 <= 1e-5) {
            0.0
        } else {
            val baseArea = activeMesh.extractedAreaM2 ?: ((airframeSpec.wingspanMm / 1000.0) * (airframeSpec.meanChordMm / 1000.0)).coerceAtLeast(0.01)
            val flapRatio = (activeFlapAreaM2 / baseArea).coerceIn(0.0, 0.45)
            // Realistic plain/slotted flap CLmax lift gain proportional to flap area ratio (up to +0.42 CLmax)
            (flapRatio * 1.15).coerceIn(0.08, 0.42)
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

    val aeroResult = remember(airframeSpec, activeMesh, frameType, weather, testAirspeedMs, testAoaDeg, activeFlapClBoostMax, aeroFlapDeployPct) {
        computeAirframeAero(
            spec = airframeSpec,
            mesh = activeMesh,
            frameType = frameType,
            weather = weather,
            airspeedMs = testAirspeedMs.toDouble(),
            aoaDeg = testAoaDeg.toDouble(),
            flapClBoost = activeFlapClBoostMax * (aeroFlapDeployPct / 100.0)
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

    val tailFitAnalysis = remember(tailMechCfg, airframeSpec, aeroResult.recommendedCruiseMs) {
        computeTailFitAnalysis(tailMechCfg, airframeSpec, aeroResult.recommendedCruiseMs)
    }

    val tailMechanismFrame = remember(tailMechCfg, assemblyPreview, assemblyParts, tailLeftNorm, tailRightNorm, testDeflectDeg, tailFitAnalysis.fitsInBay) {
        if (!tailMechCfg.enabled) {
            null
        } else {
            val sledPart = assemblyParts.firstOrNull { it.name == MC01_SLED_NAME }
            val sledPos = sledPart?.let { Vec3f(it.posXmm, it.posYmm, it.posZmm) }
            val centerMm = assemblyPreview?.centerMm ?: Vec3f(0f, 0f, 0f)
            val lNorm = if (useTailMix) tailLeftNorm else (testDeflectDeg / tailMechCfg.maxThrowDeg.coerceAtLeast(5f)).coerceIn(-1f, 1f)
            val rNorm = if (useTailMix) tailRightNorm else (testDeflectDeg / tailMechCfg.maxThrowDeg.coerceAtLeast(5f)).coerceIn(-1f, 1f)
            buildTailMechanismFrame(
                cfg = tailMechCfg,
                centerOffsetMm = centerMm,
                leftCmdNorm = lNorm,
                rightCmdNorm = rNorm,
                fitsInBay = tailFitAnalysis.fitsInBay,
                sledOverridePosMm = sledPos
            )
        }
    }

    fun applyTailMechanismConfig(nextCfg: TailMechanismConfig) {
        if (nextCfg.enabled) {
            val (updatedParts, sledId) = installOrUpdateMc01P90Kit(assemblyParts, nextCfg)
            val keepSel = selectedPartId?.takeIf { id -> updatedParts.any { it.id == id } } ?: sledId
            onCadLabStateChange(
                cadLabState.copy(
                    assemblyParts = updatedParts,
                    selectedPartId = keepSel,
                    tailMechConfig = nextCfg
                )
            )
        } else {
            val cleaned = removeMc01P90Kit(assemblyParts)
            onCadLabStateChange(
                cadLabState.copy(
                    assemblyParts = cleaned,
                    selectedPartId = cleaned.firstOrNull()?.id,
                    tailMechConfig = nextCfg
                )
            )
        }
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
                        onCadLabStateChange(
                            cadLabState.copy(
                                importedRawMesh = null,
                                topSil = parsed,
                                topPicName = displayName
                            )
                        )
                        val estChord = (airframeSpec.lengthMm * parsed.areaFraction).roundToInt().coerceIn(40, 650)
                        val nextSpec = airframeSpec.copy(
                            meanChordMm = estChord,
                            sweepDeg = parsed.estimatedSweepDeg.coerceIn(0.0, 48.0)
                        )
                        onAirframeSpecChange(nextSpec)
                        syncTextFieldsFromSpec(nextSpec)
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
                        onCadLabStateChange(
                            cadLabState.copy(
                                importedRawMesh = null,
                                sideSil = parsed,
                                sidePicName = displayName
                            )
                        )
                        onStatus("Merged Side CAD profile ($displayName) into 3D model")
                    } else {
                        onStatus("Could not extract side profile — try a cleaner side-view CAD image")
                    }
                }
            }.start()
        }
    }

    var appendPartsOnPick by remember { mutableStateOf(false) }

    val multiStlPicker = rememberLauncherForActivityResult(ActivityResultContracts.OpenMultipleDocuments()) { uris ->
        if (uris.isNotEmpty()) {
            val isAppend = appendPartsOnPick && assemblyParts.isNotEmpty()
            val reuseAlign = if (isAppend) cadLabState.assemblyAlignment else null
            isProcessingCad = true
            processingLabel = "Assembling ${uris.size} STL/OBJ part(s)..."
            onStatus("Importing & assembling ${uris.size} 3D CAD part(s)...")
            Thread {
                val outcome = try {
                    importAssemblyPartsFromUris(context, uris, reuseAlign)
                } catch (t: Throwable) {
                    ImportAssemblyOutcome(emptyList(), reuseAlign, t.message ?: t.javaClass.simpleName)
                }
                mainHandler.post {
                    isProcessingCad = false
                    if (outcome.parts.isNotEmpty()) {
                        val newParts = outcome.parts
                        val align = outcome.alignment
                        val combined = if (isAppend) assemblyParts + newParts else newParts
                        val selId = newParts.firstOrNull()?.id ?: combined.firstOrNull()?.id
                        val labelTxt = if (combined.size == 1) combined.first().name else "${combined.size} CAD parts assembled"
                        onCadLabStateChange(
                            cadLabState.copy(
                                topPicName = labelTxt,
                                sidePicName = "3D Assembly",
                                topSil = null,
                                sideSil = null,
                                importedRawMesh = null,
                                assemblyParts = combined,
                                selectedPartId = selId,
                                assemblyAlignment = align
                            )
                        )
                        val totTris = combined.sumOf { it.rawTriCount }; syncSpecFromAssemblyParts(combined, "Loaded ${combined.size} part(s) (${totTris} tris)")
                        if (combined.size > 1) {
                            rightSubTab = 1 // Jump straight to Parts workshop so user can inspect & bind moving parts!
                        }
                    } else {
                        onStatus("Import failed: ${outcome.errorReason ?: "invalid STL/OBJ file"}")
                    }
                }
            }.start()
        }
    }

    val stlExportLauncher = rememberLauncherForActivityResult(ActivityResultContracts.CreateDocument("model/stl")) { uri ->
        if (uri != null) {
            val partsToSave = if (pendingExportSelectedOnly) {
                listOfNotNull(selectedPart)
            } else {
                assemblyParts.filter { it.visible }
            }
            if (partsToSave.isEmpty()) {
                onStatus("No visible STL part to export")
            } else {
                isProcessingCad = true
                processingLabel = "Exporting full-res Binary .STL..."
                Thread {
                    val triCount = runCatching {
                        exportPartsToBinaryStlUri(
                            context = context,
                            uri = uri,
                            parts = partsToSave,
                            centerOnOrigin = pendingExportSelectedOnly
                        )
                    }.getOrDefault(0)
                    mainHandler.post {
                        isProcessingCad = false
                        if (triCount > 0) {
                            val scope = if (pendingExportSelectedOnly) partsToSave.first().name else "Full Frame (${partsToSave.size} parts)"
                            onStatus("Exported $scope to Binary STL ($triCount tris, mm) — ready to slice & 3D print!")
                        } else {
                            onStatus("STL export failed — check storage destination")
                        }
                    }
                }.start()
            }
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
                        zoomScale = zoomScale,
                        selectedHingeM = assemblyPreview?.selectedHingeM,
                        showXRayShell = showXRayShell,
                        tailMechFrame = tailMechanismFrame
                    )
                }

                // Top-Left View Mode Switcher (3D CAD | Stress | Aero | Wire)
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
                                    if (m == LabViewMode.STRESS) rightSubTab = 2
                                    if (m == LabViewMode.AERO) rightSubTab = 3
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
                        FilterChip(
                            selected = showXRayShell,
                            onClick = { showXRayShell = !showXRayShell },
                            label = { Text("X-Ray", fontSize = 10.sp) },
                            modifier = Modifier.height(26.dp)
                        )
                    }
                }

                // Top-Right Zoom & Reset Orbit Controls (+ Quick 90° Yaw when STL/OBJ is loaded)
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
                        if (importedRawMesh != null || assemblyParts.isNotEmpty()) {
                            TextButton(
                                onClick = { transformImportedMesh("Rotated 90°") { v -> Vec3f(v.z, v.y, -v.x) } },
                                contentPadding = PaddingValues(horizontal = 6.dp, vertical = 0.dp),
                                modifier = Modifier.height(26.dp)
                            ) {
                                Text("90°", fontSize = 10.sp, color = Color(0xFF81D4FA))
                            }
                            TextButton(
                                onClick = { transformImportedMesh("Flipped Nose") { v -> Vec3f(-v.x, v.y, -v.z) } },
                                contentPadding = PaddingValues(horizontal = 6.dp, vertical = 0.dp),
                                modifier = Modifier.height(26.dp)
                            ) {
                                Text("180°", fontSize = 10.sp, color = Color(0xFF81D4FA))
                            }
                            TextButton(
                                onClick = { transformImportedMesh("Flipped Upright") { v -> Vec3f(-v.x, -v.y, v.z) } },
                                contentPadding = PaddingValues(horizontal = 6.dp, vertical = 0.dp),
                                modifier = Modifier.height(26.dp)
                            ) {
                                Text("Flip", fontSize = 10.sp, color = Color(0xFFFFD54F))
                            }
                        }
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
                            text = "Span ${airframeSpec.wingspanMm}mm • ${airframeSpec.weightGrams}g • Thrust ${airframeSpec.motorThrustGrams}g (T/W ${fmt(airframeSpec.thrustToWeightRatio, 2)})",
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
                    LabViewMode.AERO -> when {
                        aeroResult.isStalled || !aeroResult.canSustainLevelFlight -> Color(0xE6C62828)
                        aeroResult.throttleRequiredPct > 95.0 -> Color(0xE6E65100)
                        else -> Color(0xE600695C)
                    }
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
                                    text = when {
                                        aeroResult.isStalled -> "STALLED (α > ${fmt(aeroResult.alphaStallDeg, 1)}°)"
                                        !aeroResult.canSustainLevelFlight -> "UNDERPOWERED • Vmax ${fmt(aeroResult.topThrustLimitedSpeedMs, 1)} < Vstall ${fmt(aeroResult.stallSpeedMs, 1)}"
                                        else -> "Vmax ${fmt(aeroResult.maxLevelSpeedMs, 1)} m/s • Vstall ${fmt(aeroResult.stallSpeedMs, 1)} • T/W ${fmt(aeroResult.thrustToWeight, 2)}"
                                    },
                                    color = Color.White,
                                    fontSize = 10.sp,
                                    fontWeight = FontWeight.Bold
                                )
                                Text(
                                    text = "L/D ${fmt(aeroResult.ldRatio, 1)} • THR ${fmt(aeroResult.throttleRequiredPct, 0)}% • ROC +${fmt(aeroResult.maxClimbRateMs.coerceAtLeast(0.0), 1)} m/s",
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
                                    text = "Cyan arrow = Nose (+Z) • Drag to orbit 3D",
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
                            Text(processingLabel, color = Color.White, fontSize = 12.sp)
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
                    horizontalArrangement = Arrangement.spacedBy(3.dp),
                    modifier = Modifier.fillMaxWidth()
                ) {
                    FilterChip(
                        selected = rightSubTab == 0,
                        onClick = { rightSubTab = 0; viewMode = LabViewMode.MODEL },
                        label = { Text("CAD", fontSize = 9.sp, maxLines = 1) },
                        modifier = Modifier.weight(1f).height(28.dp)
                    )
                    FilterChip(
                        selected = rightSubTab == 1,
                        onClick = { rightSubTab = 1; viewMode = LabViewMode.MODEL },
                        label = {
                            val badge = if (assemblyParts.isNotEmpty()) " (${assemblyParts.size})" else ""
                            Text("Parts$badge", fontSize = 9.sp, maxLines = 1)
                        },
                        modifier = Modifier.weight(1.15f).height(28.dp)
                    )
                    FilterChip(
                        selected = rightSubTab == 2,
                        onClick = { rightSubTab = 2; viewMode = LabViewMode.STRESS },
                        label = { Text("Stress", fontSize = 9.sp, maxLines = 1) },
                        modifier = Modifier.weight(1f).height(28.dp)
                    )
                    FilterChip(
                        selected = rightSubTab == 3,
                        onClick = { rightSubTab = 3; viewMode = LabViewMode.AERO },
                        label = { Text("Aero", fontSize = 9.sp, maxLines = 1) },
                        modifier = Modifier.weight(1f).height(28.dp)
                    )
                }

                HorizontalDivider(color = Color(0x3381D4FA))

                when (rightSubTab) {
                    0 -> {
                        // CAD Upload + Orientation Alignment + Weight & Geometry Parameters
                        Column(
                            modifier = Modifier
                                .weight(1f)
                                .verticalScroll(rememberScrollState()),
                            verticalArrangement = Arrangement.spacedBy(6.dp)
                        ) {
                            Text("1. Upload Multi-Part .STL Assembly or CAD Pics", fontWeight = FontWeight.Bold, fontSize = 12.sp, color = Color(0xFF81D4FA))
                            Row(horizontalArrangement = Arrangement.spacedBy(4.dp), modifier = Modifier.fillMaxWidth()) {
                                Button(
                                    onClick = {
                                        appendPartsOnPick = false
                                        multiStlPicker.launch(arrayOf("*/*"))
                                    },
                                    modifier = Modifier.weight(1.25f).height(34.dp),
                                    contentPadding = PaddingValues(horizontal = 6.dp, vertical = 2.dp)
                                ) {
                                    Text("Upload STL / OBJ", fontSize = 10.sp, maxLines = 1)
                                }
                                FilledTonalButton(
                                    onClick = {
                                        appendPartsOnPick = true
                                        multiStlPicker.launch(arrayOf("*/*"))
                                    },
                                    modifier = Modifier.weight(0.95f).height(34.dp),
                                    contentPadding = PaddingValues(horizontal = 6.dp, vertical = 2.dp)
                                ) {
                                    Text("+ Add Part(s)", fontSize = 10.sp, maxLines = 1)
                                }
                            }
                            Row(horizontalArrangement = Arrangement.spacedBy(4.dp), modifier = Modifier.fillMaxWidth()) {
                                OutlinedButton(
                                    onClick = { topPicPicker.launch(arrayOf("image/*")) },
                                    modifier = Modifier.weight(1f).height(30.dp),
                                    contentPadding = PaddingValues(horizontal = 4.dp, vertical = 0.dp)
                                ) {
                                    Text("Top Pic", fontSize = 10.sp, maxLines = 1)
                                }
                                OutlinedButton(
                                    onClick = { sidePicPicker.launch(arrayOf("image/*")) },
                                    modifier = Modifier.weight(1f).height(30.dp),
                                    contentPadding = PaddingValues(horizontal = 4.dp, vertical = 0.dp)
                                ) {
                                    Text("Side Pic", fontSize = 10.sp, maxLines = 1)
                                }
                                OutlinedButton(
                                    onClick = {
                                        onCadLabStateChange(CadLabState())
                                        onStatus("Reset to parametric ${frameType.displayName} 3D model")
                                    },
                                    modifier = Modifier.height(30.dp),
                                    contentPadding = PaddingValues(horizontal = 8.dp, vertical = 0.dp)
                                ) {
                                    Text("Reset", fontSize = 10.sp)
                                }
                            }

                            if (importedRawMesh != null || assemblyParts.isNotEmpty()) {
                                Row(horizontalArrangement = Arrangement.spacedBy(4.dp), modifier = Modifier.fillMaxWidth()) {
                                    FilledTonalButton(
                                        onClick = { transformImportedMesh("Yaw 90°") { v -> Vec3f(v.z, v.y, -v.x) } },
                                        modifier = Modifier.weight(1f).height(30.dp),
                                        contentPadding = PaddingValues(horizontal = 4.dp, vertical = 0.dp)
                                    ) {
                                        Text("Yaw 90°", fontSize = 10.sp, maxLines = 1)
                                    }
                                    FilledTonalButton(
                                        onClick = { transformImportedMesh("Flip Nose") { v -> Vec3f(-v.x, v.y, -v.z) } },
                                        modifier = Modifier.weight(1f).height(30.dp),
                                        contentPadding = PaddingValues(horizontal = 4.dp, vertical = 0.dp)
                                    ) {
                                        Text("Flip Nose", fontSize = 10.sp, maxLines = 1)
                                    }
                                    FilledTonalButton(
                                        onClick = { transformImportedMesh("Flip Up") { v -> Vec3f(-v.x, -v.y, v.z) } },
                                        modifier = Modifier.weight(1f).height(30.dp),
                                        contentPadding = PaddingValues(horizontal = 4.dp, vertical = 0.dp)
                                    ) {
                                        Text("Flip Up", fontSize = 10.sp, maxLines = 1)
                                    }
                                }
                            }

                            Surface(
                                color = Color(0x55122942),
                                shape = RoundedCornerShape(8.dp),
                                modifier = Modifier.fillMaxWidth()
                            ) {
                                Column(modifier = Modifier.padding(7.dp), verticalArrangement = Arrangement.spacedBy(1.dp)) {
                                    Text("Source: $topPicName", fontSize = 10.sp, color = Color(0xFFE0F2F1), maxLines = 1)
                                    Text(
                                        "Wing Area: ${fmt(aeroResult.wingAreaM2, 3)} m²  •  AR: ${fmt(aeroResult.aspectRatio, 2)}  •  Sweep: ${airframeSpec.sweepDeg.roundToInt()}°",
                                        fontSize = 10.sp,
                                        color = Color(0xFF80DEEA)
                                    )
                                }
                            }

                            HorizontalDivider(color = Color(0x3381D4FA))

                            Text("2. Weight, Motor Thrust & Dimensions ($aircraftName)", fontWeight = FontWeight.Bold, fontSize = 12.sp, color = Color(0xFF81D4FA))
                            Row(horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                                OutlinedTextField(
                                    value = weightText,
                                    onValueChange = { raw ->
                                        val digits = raw.filter(Char::isDigit).take(5)
                                        weightText = digits
                                        digits.toIntOrNull()?.let { v ->
                                            if (v in 50..25000) {
                                                onAirframeSpecChange(airframeSpec.copy(weightGrams = v))
                                            }
                                        }
                                    },
                                    label = { Text("Weight (g)", fontSize = 10.sp) },
                                    singleLine = true,
                                    keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Number),
                                    modifier = Modifier.weight(1f)
                                )
                                OutlinedTextField(
                                    value = thrustText,
                                    onValueChange = { raw ->
                                        val digits = raw.filter(Char::isDigit).take(5)
                                        thrustText = digits
                                        digits.toIntOrNull()?.let { v ->
                                            if (v in 100..40000) {
                                                onAirframeSpecChange(airframeSpec.copy(motorThrustGrams = v))
                                            }
                                        }
                                    },
                                    label = { Text("Motor Thrust (g)", fontSize = 10.sp) },
                                    singleLine = true,
                                    keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Number),
                                    modifier = Modifier.weight(1f)
                                )
                            }

                            val curTw = airframeSpec.thrustToWeightRatio.toFloat().coerceIn(0.25f, 2.50f)
                            val twColor = when {
                                !aeroResult.canSustainLevelFlight -> Color(0xFFFF5252)
                                airframeSpec.thrustToWeightRatio >= 1.2 -> Color(0xFFFFD54F)
                                else -> Color(0xFF69F0AE)
                            }
                            Row(verticalAlignment = Alignment.CenterVertically, horizontalArrangement = Arrangement.spacedBy(4.dp)) {
                                Text(
                                    text = "T/W Ratio: ${fmt(airframeSpec.thrustToWeightRatio, 2)}:1",
                                    fontSize = 11.sp,
                                    fontWeight = FontWeight.Bold,
                                    color = twColor
                                )
                                Spacer(Modifier.weight(1f))
                                listOf(0.8, 1.2, 1.6, 2.0).forEach { presetTw ->
                                    FilterChip(
                                        selected = abs(airframeSpec.thrustToWeightRatio - presetTw) < 0.06,
                                        onClick = {
                                            val nextThrust = (airframeSpec.weightGrams * presetTw).roundToInt().coerceIn(100, 40000)
                                            thrustText = nextThrust.toString()
                                            onAirframeSpecChange(airframeSpec.copy(motorThrustGrams = nextThrust))
                                        },
                                        label = { Text("${fmt(presetTw, 1)}x", fontSize = 9.sp) },
                                        modifier = Modifier.height(24.dp)
                                    )
                                }
                            }
                            Slider(
                                value = curTw,
                                onValueChange = { sliderTw ->
                                    val snappedTw = (sliderTw * 20f).roundToInt() / 20.0
                                    val nextThrust = (airframeSpec.weightGrams * snappedTw).roundToInt().coerceIn(100, 40000)
                                    thrustText = nextThrust.toString()
                                    onAirframeSpecChange(airframeSpec.copy(motorThrustGrams = nextThrust))
                                },
                                valueRange = 0.25f..2.50f,
                                modifier = Modifier.height(26.dp)
                            )

                            Row(horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                                OutlinedTextField(
                                    value = spanText,
                                    onValueChange = { raw ->
                                        val digits = raw.filter(Char::isDigit).take(4)
                                        spanText = digits
                                        digits.toIntOrNull()?.let { v ->
                                            if (v in 150..5000) {
                                                onAirframeSpecChange(airframeSpec.copy(wingspanMm = v))
                                            }
                                        }
                                    },
                                    label = { Text("Span (mm)", fontSize = 10.sp) },
                                    singleLine = true,
                                    keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Number),
                                    modifier = Modifier.weight(1f)
                                )
                                OutlinedTextField(
                                    value = lenText,
                                    onValueChange = { raw ->
                                        val digits = raw.filter(Char::isDigit).take(4)
                                        lenText = digits
                                        digits.toIntOrNull()?.let { v ->
                                            if (v in 150..4000) {
                                                onAirframeSpecChange(airframeSpec.copy(lengthMm = v))
                                            }
                                        }
                                    },
                                    label = { Text("Length (mm)", fontSize = 10.sp) },
                                    singleLine = true,
                                    keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Number),
                                    modifier = Modifier.weight(1f)
                                )
                                OutlinedTextField(
                                    value = chordText,
                                    onValueChange = { raw ->
                                        val digits = raw.filter(Char::isDigit).take(4)
                                        chordText = digits
                                        digits.toIntOrNull()?.let { v ->
                                            if (v in 30..800) {
                                                onAirframeSpecChange(airframeSpec.copy(meanChordMm = v))
                                            }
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
                                    value = airframeSpec.thicknessPct.toFloat().coerceIn(6f, 22f),
                                    onValueChange = { onAirframeSpecChange(airframeSpec.copy(thicknessPct = it.roundToInt().toDouble())) },
                                    valueRange = 6f..22f,
                                    modifier = Modifier.weight(1f).height(26.dp)
                                )
                                Slider(
                                    value = airframeSpec.sweepDeg.toFloat().coerceIn(0f, 45f),
                                    onValueChange = { onAirframeSpecChange(airframeSpec.copy(sweepDeg = it.roundToInt().toDouble())) },
                                    valueRange = 0f..45f,
                                    modifier = Modifier.weight(1f).height(26.dp)
                                )
                                Slider(
                                    value = airframeSpec.cgMacPct.toFloat().coerceIn(18f, 38f),
                                    onValueChange = { onAirframeSpecChange(airframeSpec.copy(cgMacPct = it.roundToInt().toDouble())) },
                                    valueRange = 18f..38f,
                                    modifier = Modifier.weight(1f).height(26.dp)
                                )
                            }
                        }
                    }

                    1 -> {
                        // Multi-Part Assembly Editor, Flaps/Control Surface Builder, Moving Surface Binding & Binary STL Export!
                        Column(
                            modifier = Modifier
                                .weight(1f)
                                .verticalScroll(rememberScrollState()),
                            verticalArrangement = Arrangement.spacedBy(6.dp)
                        ) {
                            Row(horizontalArrangement = Arrangement.spacedBy(4.dp), modifier = Modifier.fillMaxWidth()) {
                                Button(
                                    onClick = {
                                        appendPartsOnPick = assemblyParts.isNotEmpty()
                                        multiStlPicker.launch(arrayOf("*/*"))
                                    },
                                    modifier = Modifier.weight(1f).height(32.dp),
                                    contentPadding = PaddingValues(horizontal = 6.dp, vertical = 2.dp)
                                ) {
                                    Text(if (assemblyParts.isEmpty()) "Upload STL / OBJ" else "+ Add STL / OBJ", fontSize = 10.sp, maxLines = 1)
                                }
                                OutlinedButton(
                                    onClick = {
                                        if (assemblyParts.isNotEmpty()) {
                                            syncSpecFromAssemblyParts(assemblyParts, "Synced frame dimensions")
                                        }
                                    },
                                    enabled = assemblyParts.isNotEmpty(),
                                    modifier = Modifier.height(32.dp),
                                    contentPadding = PaddingValues(horizontal = 8.dp, vertical = 2.dp)
                                ) {
                                    Text("Sync Size", fontSize = 10.sp)
                                }
                            }

                            // ===== MC-01P90 DUAL-SERVO ELEVON RETROFIT (LIVE FITTING VIEWER) =====
                            Surface(
                                color = if (tailMechCfg.enabled) Color(0x660B2F3A) else Color(0x44122942),
                                shape = RoundedCornerShape(9.dp),
                                border = GlassCardBorder,
                                modifier = Modifier.fillMaxWidth()
                            ) {
                                Column(modifier = Modifier.padding(7.dp), verticalArrangement = Arrangement.spacedBy(5.dp)) {
                                    Row(verticalAlignment = Alignment.CenterVertically, horizontalArrangement = Arrangement.spacedBy(4.dp)) {
                                        Column(modifier = Modifier.weight(1f)) {
                                            Text(
                                                "MC-01P90 Dual-Servo Taileron",
                                                fontWeight = FontWeight.Bold,
                                                fontSize = 11.sp,
                                                color = Color(0xFFFFD54F)
                                            )
                                            Text(
                                                "2× SDS2101 • ${tailMechCfg.bayDiameterMm.roundToInt()}mm Bay • Live Fitting Viewer",
                                                fontSize = 9.sp,
                                                color = Color(0xFFB0BEC5)
                                            )
                                        }
                                        Button(
                                            onClick = {
                                                if (!tailMechCfg.enabled) {
                                                    val autoZ = -(airframeSpec.lengthMm * 0.31f).coerceIn(90f, 900f)
                                                    val autoSpan = (airframeSpec.wingspanMm * 0.19f).coerceIn(55f, 240f)
                                                    val autoChord = (airframeSpec.meanChordMm * 0.55f).coerceIn(32f, 110f)
                                                    val newCfg = tailMechCfg.copy(
                                                        enabled = true,
                                                        tailPosZmm = autoZ,
                                                        elevonSpanMm = autoSpan.roundToInt().toFloat(),
                                                        elevonChordMm = autoChord.roundToInt().toFloat()
                                                    )
                                                    applyTailMechanismConfig(newCfg)
                                                    showXRayShell = true
                                                    onStatus("Installed MC-01P90 Dual-Servo Taileron Kit (X-Ray ON for live bay fitting)")
                                                } else {
                                                    tailAutoSweep = false
                                                    tailPitchCmd = 0f
                                                    tailRollCmd = 0f
                                                    applyTailMechanismConfig(tailMechCfg.copy(enabled = false))
                                                    onStatus("Removed MC-01P90 Taileron Kit")
                                                }
                                            },
                                            colors = ButtonDefaults.buttonColors(
                                                containerColor = if (tailMechCfg.enabled) Color(0xFFC62828) else Color(0xFF00838F),
                                                contentColor = Color.White
                                            ),
                                            modifier = Modifier.height(28.dp),
                                            contentPadding = PaddingValues(horizontal = 8.dp, vertical = 0.dp)
                                        ) {
                                            Text(if (tailMechCfg.enabled) "Remove" else "+ Install Kit", fontSize = 10.sp)
                                        }
                                    }

                                    if (tailMechCfg.enabled) {
                                        // Live Bay Clearance, SDS2101 Torque & CG Shift Verdict
                                        val fitCol = if (tailFitAnalysis.fitsInBay) Color(0xFF69F0AE) else Color(0xFFFF5252)
                                        val trqCol = if (tailFitAnalysis.torqueOk) Color(0xFF69F0AE) else Color(0xFFFFAB40)
                                        Surface(
                                            color = Color(0x77071522),
                                            shape = RoundedCornerShape(6.dp),
                                            modifier = Modifier.fillMaxWidth()
                                        ) {
                                            Column(modifier = Modifier.padding(6.dp), verticalArrangement = Arrangement.spacedBy(1.dp)) {
                                                Row(verticalAlignment = Alignment.CenterVertically) {
                                                    Text(
                                                        text = if (tailFitAnalysis.fitsInBay) {
                                                            "BAY FIT: OK (+${fmt(tailFitAnalysis.bayClearanceMm, 1)}mm)"
                                                        } else {
                                                            "BAY CLASH (${fmt(tailFitAnalysis.bayClearanceMm, 1)}mm) — Use Staggered!"
                                                        },
                                                        fontSize = 9.sp,
                                                        fontWeight = FontWeight.Bold,
                                                        color = fitCol,
                                                        modifier = Modifier.weight(1f)
                                                    )
                                                    Text(
                                                        text = "SDS2101: ${fmt(tailFitAnalysis.requiredTorqueKgCm, 2)}/${fmt(tailFitAnalysis.ratedTorqueKgCm, 1)} kg·cm",
                                                        fontSize = 9.sp,
                                                        fontWeight = FontWeight.Bold,
                                                        color = trqCol
                                                    )
                                                }
                                                Text(
                                                    text = "Ratio ${fmt(tailFitAnalysis.mechRatio, 2)} (Throw ±${fmt(tailFitAnalysis.maxSurfaceThrowDeg, 0)}°) • Kit ${tailFitAnalysis.kitWeightGrams}g → CG +${fmt(tailFitAnalysis.cgShiftAftMm, 1)}mm aft (slide 300g batt +${fmt(tailFitAnalysis.batteryMoveFwdMm, 0)}mm fwd)",
                                                    fontSize = 9.sp,
                                                    color = Color(0xFFE0F2F1)
                                                )
                                            }
                                        }

                                        // Layout (Staggered vs Parallel) & BEC Rail Voltage (5V / 6V / 7.2V)
                                        Row(horizontalArrangement = Arrangement.spacedBy(3.dp), modifier = Modifier.fillMaxWidth()) {
                                            ServoBayLayout.entries.forEach { lay ->
                                                FilterChip(
                                                    selected = tailMechCfg.layout == lay,
                                                    onClick = { applyTailMechanismConfig(tailMechCfg.copy(layout = lay)) },
                                                    label = { Text(lay.shortLabel, fontSize = 9.sp, maxLines = 1) },
                                                    modifier = Modifier.weight(1f).height(24.dp)
                                                )
                                            }
                                            listOf(6.0f to "6V BEC", 7.2f to "7.2V").forEach { (v, lbl) ->
                                                FilterChip(
                                                    selected = abs(tailMechCfg.becVoltage - v) < 0.2f,
                                                    onClick = { applyTailMechanismConfig(tailMechCfg.copy(becVoltage = v)) },
                                                    label = { Text(lbl, fontSize = 9.sp, maxLines = 1) },
                                                    modifier = Modifier.weight(0.75f).height(24.dp)
                                                )
                                            }
                                        }

                                        // Live Elevon Mixer Bench Test (Pitch + Roll + Auto Sweep)
                                        Row(verticalAlignment = Alignment.CenterVertically, horizontalArrangement = Arrangement.spacedBy(4.dp)) {
                                            Text(
                                                "Live Elevon Mix: P ${(tailPitchCmd * 100f).roundToInt()}% • R ${(tailRollCmd * 100f).roundToInt()}%",
                                                fontSize = 9.sp,
                                                fontWeight = FontWeight.Bold,
                                                color = Color(0xFFFF80AB),
                                                modifier = Modifier.weight(1f)
                                            )
                                            FilterChip(
                                                selected = tailAutoSweep,
                                                onClick = { tailAutoSweep = !tailAutoSweep },
                                                label = { Text("Sweep", fontSize = 9.sp) },
                                                modifier = Modifier.height(22.dp)
                                            )
                                            TextButton(
                                                onClick = {
                                                    tailAutoSweep = false
                                                    tailPitchCmd = 0f
                                                    tailRollCmd = 0f
                                                },
                                                contentPadding = PaddingValues(horizontal = 4.dp, vertical = 0.dp),
                                                modifier = Modifier.height(22.dp)
                                            ) { Text("Center", fontSize = 9.sp) }
                                        }
                                        Row(horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                                            Column(modifier = Modifier.weight(1f)) {
                                                Text("Pitch (Both)", fontSize = 8.sp, color = Color(0xFFB0BEC5))
                                                Slider(
                                                    value = tailPitchCmd,
                                                    onValueChange = { tailAutoSweep = false; tailPitchCmd = it },
                                                    valueRange = -1f..1f,
                                                    modifier = Modifier.height(22.dp)
                                                )
                                            }
                                            Column(modifier = Modifier.weight(1f)) {
                                                Text("Roll (Diff)", fontSize = 8.sp, color = Color(0xFFB0BEC5))
                                                Slider(
                                                    value = tailRollCmd,
                                                    onValueChange = { tailAutoSweep = false; tailRollCmd = it },
                                                    valueRange = -1f..1f,
                                                    modifier = Modifier.height(22.dp)
                                                )
                                            }
                                        }

                                        // Bay Fitting Sliders: Bay Dia (mm) & Fore-Aft Z Position (mm)
                                        val maxTailZ = max(320f, airframeSpec.lengthMm * 0.65f)
                                        Text(
                                            "Bay Dia: ${tailMechCfg.bayDiameterMm.roundToInt()}mm • Tail Z: ${tailMechCfg.tailPosZmm.roundToInt()}mm • Y: ${tailMechCfg.tailPosYmm.roundToInt()}mm",
                                            fontSize = 9.sp
                                        )
                                        Row(horizontalArrangement = Arrangement.spacedBy(4.dp)) {
                                            Slider(
                                                value = tailMechCfg.bayDiameterMm.coerceIn(24f, 60f),
                                                onValueChange = { v -> applyTailMechanismConfig(tailMechCfg.copy(bayDiameterMm = v.roundToInt().toFloat())) },
                                                valueRange = 24f..60f,
                                                modifier = Modifier.weight(1f).height(22.dp)
                                            )
                                            Slider(
                                                value = tailMechCfg.tailPosZmm.coerceIn(-maxTailZ, 40f),
                                                onValueChange = { v -> applyTailMechanismConfig(tailMechCfg.copy(tailPosZmm = v.roundToInt().toFloat())) },
                                                valueRange = -maxTailZ..40f,
                                                modifier = Modifier.weight(1f).height(22.dp)
                                            )
                                            Slider(
                                                value = tailMechCfg.tailPosYmm.coerceIn(-40f, 40f),
                                                onValueChange = { v -> applyTailMechanismConfig(tailMechCfg.copy(tailPosYmm = v.roundToInt().toFloat())) },
                                                valueRange = -40f..40f,
                                                modifier = Modifier.weight(0.75f).height(22.dp)
                                            )
                                        }

                                        // Elevon Sizing & Linkage Arm Sliders
                                        Text(
                                            "Elevon: ${tailMechCfg.elevonSpanMm.roundToInt()}×${tailMechCfg.elevonChordMm.roundToInt()}mm • Arm ${tailMechCfg.servoArmMm.roundToInt()}mm / Horn ${tailMechCfg.controlHornMm.roundToInt()}mm",
                                            fontSize = 9.sp
                                        )
                                        Row(horizontalArrangement = Arrangement.spacedBy(4.dp)) {
                                            Slider(
                                                value = tailMechCfg.elevonSpanMm.coerceIn(40f, 280f),
                                                onValueChange = { v -> applyTailMechanismConfig(tailMechCfg.copy(elevonSpanMm = v.roundToInt().toFloat())) },
                                                valueRange = 40f..280f,
                                                modifier = Modifier.weight(1f).height(22.dp)
                                            )
                                            Slider(
                                                value = tailMechCfg.elevonChordMm.coerceIn(24f, 130f),
                                                onValueChange = { v -> applyTailMechanismConfig(tailMechCfg.copy(elevonChordMm = v.roundToInt().toFloat())) },
                                                valueRange = 24f..130f,
                                                modifier = Modifier.weight(1f).height(22.dp)
                                            )
                                            Slider(
                                                value = tailMechCfg.servoArmMm.coerceIn(6f, 18f),
                                                onValueChange = { v -> applyTailMechanismConfig(tailMechCfg.copy(servoArmMm = v.roundToInt().toFloat())) },
                                                valueRange = 6f..18f,
                                                modifier = Modifier.weight(0.75f).height(22.dp)
                                            )
                                            Slider(
                                                value = tailMechCfg.controlHornMm.coerceIn(6f, 24f),
                                                onValueChange = { v -> applyTailMechanismConfig(tailMechCfg.copy(controlHornMm = v.roundToInt().toFloat())) },
                                                valueRange = 6f..24f,
                                                modifier = Modifier.weight(0.75f).height(22.dp)
                                            )
                                        }
                                    }
                                }
                            }

                            // Quick Add Printable Flaps & Control Surfaces onto the wings/tail!
                            Text("Add Control Surfaces / Flaps (Watertight STL)", fontWeight = FontWeight.Bold, fontSize = 11.sp, color = Color(0xFF81D4FA))
                            val refSpan = airframeSpec.wingspanMm.toFloat().coerceIn(250f, 3500f)
                            val refLen = airframeSpec.lengthMm.toFloat().coerceIn(250f, 3000f)
                            val refChord = airframeSpec.meanChordMm.toFloat().coerceIn(45f, 500f)
                            val refThick = (refChord * (airframeSpec.thicknessPct / 100.0)).toFloat().coerceIn(5f, 32f)

                            fun addSurfacePair(
                                baseName: String,
                                leftRole: ControlSurfaceRole,
                                rightRole: ControlSurfaceRole,
                                spanFrac: Float,
                                xOffsetFrac: Float,
                                chordFrac: Float,
                                zPosMm: Float
                            ) {
                                val sMm = (refSpan * spanFrac).coerceIn(45f, 650f)
                                val cMm = (refChord * chordFrac).coerceIn(18f, 140f)
                                val xMm = (refSpan * xOffsetFrac)
                                val sweep = airframeSpec.sweepDeg.toFloat().coerceIn(0f, 35f)
                                val leftPart = createProceduralControlPart(
                                    name = "${baseName}_L",
                                    role = leftRole,
                                    procSpec = ProceduralControlSpec(sMm, cMm, refThick * 0.72f, sweep, sideSign = -1),
                                    posMm = Vec3f(-xMm, 0f, zPosMm)
                                )
                                val rightPart = createProceduralControlPart(
                                    name = "${baseName}_R",
                                    role = rightRole,
                                    procSpec = ProceduralControlSpec(sMm, cMm, refThick * 0.72f, sweep, sideSign = 1),
                                    posMm = Vec3f(xMm, 0f, zPosMm)
                                )
                                val nextList = assemblyParts + listOf(leftPart, rightPart)
                                onCadLabStateChange(
                                    cadLabState.copy(
                                        topPicName = "${nextList.size} parts (${baseName}s added)",
                                        assemblyParts = nextList,
                                        selectedPartId = leftPart.id
                                    )
                                )
                                onStatus("Added $baseName pair (L+R) — adjust Pos/Span/Chord or test deflection")
                            }

                            Row(horizontalArrangement = Arrangement.spacedBy(4.dp), modifier = Modifier.fillMaxWidth()) {
                                FilledTonalButton(
                                    onClick = {
                                        addSurfacePair(
                                            baseName = "Flap",
                                            leftRole = ControlSurfaceRole.LEFT_FLAP,
                                            rightRole = ControlSurfaceRole.RIGHT_FLAP,
                                            spanFrac = 0.24f,
                                            xOffsetFrac = 0.20f,
                                            chordFrac = 0.28f,
                                            zPosMm = -refChord * 0.42f
                                        )
                                    },
                                    modifier = Modifier.weight(1f).height(28.dp),
                                    contentPadding = PaddingValues(horizontal = 4.dp, vertical = 0.dp)
                                ) { Text("+ Flaps L+R", fontSize = 9.sp, maxLines = 1) }

                                FilledTonalButton(
                                    onClick = {
                                        addSurfacePair(
                                            baseName = "Elevon",
                                            leftRole = ControlSurfaceRole.LEFT_ELEVON,
                                            rightRole = ControlSurfaceRole.RIGHT_ELEVON,
                                            spanFrac = 0.30f,
                                            xOffsetFrac = 0.32f,
                                            chordFrac = 0.26f,
                                            zPosMm = -refChord * 0.46f
                                        )
                                    },
                                    modifier = Modifier.weight(1f).height(28.dp),
                                    contentPadding = PaddingValues(horizontal = 4.dp, vertical = 0.dp)
                                ) { Text("+ Elevons", fontSize = 9.sp, maxLines = 1) }

                                FilledTonalButton(
                                    onClick = {
                                        addSurfacePair(
                                            baseName = "Aileron",
                                            leftRole = ControlSurfaceRole.LEFT_AILERON,
                                            rightRole = ControlSurfaceRole.RIGHT_AILERON,
                                            spanFrac = 0.22f,
                                            xOffsetFrac = 0.36f,
                                            chordFrac = 0.24f,
                                            zPosMm = -refChord * 0.44f
                                        )
                                    },
                                    modifier = Modifier.weight(1f).height(28.dp),
                                    contentPadding = PaddingValues(horizontal = 4.dp, vertical = 0.dp)
                                ) { Text("+ Ailerons", fontSize = 9.sp, maxLines = 1) }

                                FilledTonalButton(
                                    onClick = {
                                        val rud = createProceduralControlPart(
                                            name = "Rudder",
                                            role = ControlSurfaceRole.RUDDER,
                                            procSpec = ProceduralControlSpec(
                                                spanMm = (refLen * 0.18f).coerceIn(45f, 220f),
                                                chordMm = (refLen * 0.08f).coerceIn(20f, 95f),
                                                thicknessMm = 6f,
                                                sweepDeg = 12f,
                                                sideSign = 0,
                                                isVertical = true
                                            ),
                                            posMm = Vec3f(0f, refLen * 0.09f, -refLen * 0.46f)
                                        )
                                        val nextList = assemblyParts + rud
                                        onCadLabStateChange(cadLabState.copy(assemblyParts = nextList, selectedPartId = rud.id))
                                        onStatus("Added Vertical Rudder (CH4) at tail")
                                    },
                                    modifier = Modifier.weight(0.85f).height(28.dp),
                                    contentPadding = PaddingValues(horizontal = 4.dp, vertical = 0.dp)
                                ) { Text("+ Rudder", fontSize = 9.sp, maxLines = 1) }
                            }

                            if (assemblyParts.isEmpty()) {
                                Surface(
                                    color = Color(0x55122942),
                                    shape = RoundedCornerShape(8.dp),
                                    modifier = Modifier.fillMaxWidth()
                                ) {
                                    Text(
                                        text = "Upload multiple .STL parts (wings, fuselage, elevons, tail) to assemble them into one frame, move/scale each part, assign moving control surfaces for 3D Sim, or add printable wing flaps above.",
                                        fontSize = 10.sp,
                                        color = Color(0xFFB0BEC5),
                                        modifier = Modifier.padding(8.dp)
                                    )
                                }
                            } else {
                                // Assembled Parts List Selector
                                Text("Assembled Parts (Tap to Edit)", fontWeight = FontWeight.Bold, fontSize = 11.sp, color = Color(0xFF81D4FA))
                                Column(verticalArrangement = Arrangement.spacedBy(3.dp)) {
                                    assemblyParts.forEach { part ->
                                        val isSel = part.id == selectedPart?.id
                                        Surface(
                                            color = if (isSel) Color(0x99006064) else Color(0x44122942),
                                            shape = RoundedCornerShape(7.dp),
                                            border = if (isSel) GlassCardBorder else null,
                                            onClick = {
                                                onCadLabStateChange(cadLabState.copy(selectedPartId = part.id))
                                            },
                                            modifier = Modifier.fillMaxWidth()
                                        ) {
                                            Row(
                                                modifier = Modifier.padding(horizontal = 7.dp, vertical = 4.dp),
                                                verticalAlignment = Alignment.CenterVertically,
                                                horizontalArrangement = Arrangement.spacedBy(4.dp)
                                            ) {
                                                Text(
                                                    text = part.name,
                                                    fontSize = 10.sp,
                                                    fontWeight = if (isSel) FontWeight.Bold else FontWeight.Normal,
                                                    color = if (part.visible) Color.White else Color(0xFF78909C),
                                                    maxLines = 1,
                                                    modifier = Modifier.weight(1f)
                                                )
                                                Surface(
                                                    color = when {
                                                        part.role.isFlap -> Color(0xAAFF8F00)
                                                        part.role.isMoving -> Color(0xAAE64A19)
                                                        else -> Color(0x6637474F)
                                                    },
                                                    shape = RoundedCornerShape(4.dp)
                                                ) {
                                                    Text(
                                                        text = part.role.shortLabel,
                                                        fontSize = 8.sp,
                                                        fontWeight = FontWeight.Bold,
                                                        color = Color.White,
                                                        modifier = Modifier.padding(horizontal = 4.dp, vertical = 1.dp)
                                                    )
                                                }
                                                IconButton(
                                                    onClick = { updateAssemblyPart(part.id) { it.copy(visible = !it.visible) } },
                                                    modifier = Modifier.size(22.dp)
                                                ) {
                                                    Icon(
                                                        if (part.visible) Icons.Default.Visibility else Icons.Default.VisibilityOff,
                                                        contentDescription = "Toggle visible",
                                                        tint = if (part.visible) Color(0xFF80DEEA) else Color(0xFF607D8B),
                                                        modifier = Modifier.size(14.dp)
                                                    )
                                                }
                                            }
                                        }
                                    }
                                }

                                // Selected Part Detailed Editor
                                if (selectedPart != null) {
                                    HorizontalDivider(color = Color(0x3381D4FA))
                                    Row(verticalAlignment = Alignment.CenterVertically, horizontalArrangement = Arrangement.spacedBy(4.dp)) {
                                        Text(
                                            text = "Edit: ${selectedPart.name}",
                                            fontWeight = FontWeight.Bold,
                                            fontSize = 11.sp,
                                            color = Color(0xFFFFEE58),
                                            maxLines = 1,
                                            modifier = Modifier.weight(1f)
                                        )
                                        OutlinedButton(
                                            onClick = {
                                                isProcessingCad = true
                                                processingLabel = "Splitting ${selectedPart.name} into separate shells..."
                                                Thread {
                                                    val split = runCatching { splitPartByConnectedIslands(selectedPart) }.getOrElse { listOf(selectedPart) }
                                                    mainHandler.post {
                                                        isProcessingCad = false
                                                        if (split.size > 1) {
                                                            val nextList = assemblyParts.flatMap { if (it.id == selectedPart.id) split else listOf(it) }
                                                            onCadLabStateChange(
                                                                cadLabState.copy(
                                                                    topPicName = "${nextList.size} CAD parts split",
                                                                    assemblyParts = nextList,
                                                                    selectedPartId = split.first().id
                                                                )
                                                            )
                                                            onStatus("Split ${selectedPart.name} into ${split.size} separate editable parts!")
                                                        } else {
                                                            onStatus("${selectedPart.name} is already a single connected solid shell")
                                                        }
                                                    }
                                                }.start()
                                            },
                                            modifier = Modifier.height(24.dp),
                                            contentPadding = PaddingValues(horizontal = 5.dp, vertical = 0.dp)
                                        ) { Text("Split", fontSize = 9.sp) }
                                        OutlinedButton(
                                            onClick = {
                                                val mirrored = mirrorAssemblyPartX(selectedPart)
                                                val nextList = assemblyParts + mirrored
                                                onCadLabStateChange(cadLabState.copy(assemblyParts = nextList, selectedPartId = mirrored.id))
                                                onStatus("Mirrored ${selectedPart.name} → ${mirrored.name} (L↔R)")
                                            },
                                            modifier = Modifier.height(24.dp),
                                            contentPadding = PaddingValues(horizontal = 5.dp, vertical = 0.dp)
                                        ) { Text("Mirror", fontSize = 9.sp) }
                                        IconButton(
                                            onClick = {
                                                val rem = assemblyParts.filterNot { it.id == selectedPart.id }
                                                onCadLabStateChange(cadLabState.copy(assemblyParts = rem, selectedPartId = rem.firstOrNull()?.id))
                                                onStatus("Removed part ${selectedPart.name}")
                                            },
                                            modifier = Modifier.size(24.dp)
                                        ) {
                                            Icon(Icons.Default.Delete, contentDescription = "Delete part", tint = Color(0xFFEF5350), modifier = Modifier.size(15.dp))
                                        }
                                    }

                                    // Moving Part Binding for 3D Sim
                                    Text("3D Sim Motion Role (Select Moving Part)", fontSize = 10.sp, fontWeight = FontWeight.Bold, color = Color(0xFF81D4FA))
                                    val roleRows = listOf(
                                        listOf(ControlSurfaceRole.FIXED, ControlSurfaceRole.LEFT_ELEVON, ControlSurfaceRole.RIGHT_ELEVON, ControlSurfaceRole.LEFT_FLAP, ControlSurfaceRole.RIGHT_FLAP),
                                        listOf(ControlSurfaceRole.LEFT_AILERON, ControlSurfaceRole.RIGHT_AILERON, ControlSurfaceRole.ELEVATOR, ControlSurfaceRole.RUDDER, ControlSurfaceRole.PROPELLER)
                                    )
                                    roleRows.forEach { rowRoles ->
                                        Row(horizontalArrangement = Arrangement.spacedBy(3.dp), modifier = Modifier.fillMaxWidth()) {
                                            rowRoles.forEach { r ->
                                                FilterChip(
                                                    selected = selectedPart.role == r,
                                                    onClick = {
                                                        updateAssemblyPart(selectedPart.id) {
                                                            it.copy(
                                                                role = r,
                                                                partTag = if (r.isMoving) 3 else it.partTag
                                                            )
                                                        }
                                                    },
                                                    label = { Text(r.shortLabel, fontSize = 8.sp, maxLines = 1) },
                                                    modifier = Modifier.weight(1f).height(24.dp)
                                                )
                                            }
                                        }
                                    }

                                    if (selectedPart.role.isMoving) {
                                        Row(verticalAlignment = Alignment.CenterVertically, horizontalArrangement = Arrangement.spacedBy(4.dp)) {
                                            Text(
                                                "Test Deflect: ${testDeflectDeg.roundToInt()}° (Max ±${selectedPart.maxDeflectDeg.roundToInt()}°)",
                                                fontSize = 10.sp,
                                                color = Color(0xFFFF80AB),
                                                modifier = Modifier.weight(1f)
                                            )
                                            FilterChip(
                                                selected = selectedPart.invertDeflect,
                                                onClick = { updateAssemblyPart(selectedPart.id) { it.copy(invertDeflect = !it.invertDeflect) } },
                                                label = { Text("Invert", fontSize = 9.sp) },
                                                modifier = Modifier.height(22.dp)
                                            )
                                        }
                                        Slider(
                                            value = testDeflectDeg.coerceIn(-35f, 35f),
                                            onValueChange = { testDeflectDeg = it },
                                            valueRange = -35f..35f,
                                            modifier = Modifier.height(24.dp)
                                        )
                                        Row(horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                                            Column(modifier = Modifier.weight(1f)) {
                                                Text("Max Defl: ${selectedPart.maxDeflectDeg.roundToInt()}°", fontSize = 9.sp)
                                                Slider(
                                                    value = selectedPart.maxDeflectDeg.coerceIn(5f, 45f),
                                                    onValueChange = { v -> updateAssemblyPart(selectedPart.id) { it.copy(maxDeflectDeg = v.roundToInt().toFloat()) } },
                                                    valueRange = 5f..45f,
                                                    modifier = Modifier.height(22.dp)
                                                )
                                            }
                                            Column(modifier = Modifier.weight(1f)) {
                                                Text("Hinge Shift: ${selectedPart.hingeOffsetPct.roundToInt()}%", fontSize = 9.sp)
                                                Slider(
                                                    value = selectedPart.hingeOffsetPct.coerceIn(-40f, 40f),
                                                    onValueChange = { v -> updateAssemblyPart(selectedPart.id) { it.copy(hingeOffsetPct = v.roundToInt().toFloat()) } },
                                                    valueRange = -40f..40f,
                                                    modifier = Modifier.height(22.dp)
                                                )
                                            }
                                        }
                                    }

                                    // Procedural Flap / Control Surface Geometry Sliders
                                    val proc = selectedPart.proceduralSpec
                                    if (proc != null) {
                                        Text(
                                            "Control Size: Span ${proc.spanMm.roundToInt()}mm • Chord ${proc.chordMm.roundToInt()}mm • Thick ${fmt(proc.thicknessMm.toDouble(), 1)}mm",
                                            fontSize = 10.sp,
                                            color = Color(0xFFFFD54F)
                                        )
                                        Row(horizontalArrangement = Arrangement.spacedBy(4.dp)) {
                                            Slider(
                                                value = proc.spanMm.coerceIn(25f, 800f),
                                                onValueChange = { v -> updateAssemblyPart(selectedPart.id) { rebuildProceduralPart(it, proc.copy(spanMm = v.roundToInt().toFloat())) } },
                                                valueRange = 25f..800f,
                                                modifier = Modifier.weight(1f).height(24.dp)
                                            )
                                            Slider(
                                                value = proc.chordMm.coerceIn(12f, 200f),
                                                onValueChange = { v -> updateAssemblyPart(selectedPart.id) { rebuildProceduralPart(it, proc.copy(chordMm = v.roundToInt().toFloat())) } },
                                                valueRange = 12f..200f,
                                                modifier = Modifier.weight(1f).height(24.dp)
                                            )
                                        }
                                        Row(horizontalArrangement = Arrangement.spacedBy(4.dp)) {
                                            Slider(
                                                value = proc.thicknessMm.coerceIn(3f, 45f),
                                                onValueChange = { v -> updateAssemblyPart(selectedPart.id) { rebuildProceduralPart(it, proc.copy(thicknessMm = (v * 2f).roundToInt() / 2f)) } },
                                                valueRange = 3f..45f,
                                                modifier = Modifier.weight(1f).height(24.dp)
                                            )
                                            Slider(
                                                value = proc.sweepDeg.coerceIn(0f, 40f),
                                                onValueChange = { v -> updateAssemblyPart(selectedPart.id) { rebuildProceduralPart(it, proc.copy(sweepDeg = v.roundToInt().toFloat())) } },
                                                valueRange = 0f..40f,
                                                modifier = Modifier.weight(1f).height(24.dp)
                                            )
                                        }
                                    }

                                    // Position (mm) Controls
                                    val posRange = max(350f, airframeSpec.wingspanMm.toFloat() * 0.8f)
                                    Text(
                                        "Move (mm): X ${selectedPart.posXmm.roundToInt()} • Y ${selectedPart.posYmm.roundToInt()} • Z ${selectedPart.posZmm.roundToInt()}",
                                        fontSize = 10.sp
                                    )
                                    Row(horizontalArrangement = Arrangement.spacedBy(4.dp)) {
                                        Slider(
                                            value = selectedPart.posXmm.coerceIn(-posRange, posRange),
                                            onValueChange = { v -> updateAssemblyPart(selectedPart.id) { it.copy(posXmm = v.roundToInt().toFloat()) } },
                                            valueRange = -posRange..posRange,
                                            modifier = Modifier.weight(1f).height(22.dp)
                                        )
                                        Slider(
                                            value = selectedPart.posYmm.coerceIn(-posRange * 0.6f, posRange * 0.6f),
                                            onValueChange = { v -> updateAssemblyPart(selectedPart.id) { it.copy(posYmm = v.roundToInt().toFloat()) } },
                                            valueRange = (-posRange * 0.6f)..(posRange * 0.6f),
                                            modifier = Modifier.weight(1f).height(22.dp)
                                        )
                                        Slider(
                                            value = selectedPart.posZmm.coerceIn(-posRange, posRange),
                                            onValueChange = { v -> updateAssemblyPart(selectedPart.id) { it.copy(posZmm = v.roundToInt().toFloat()) } },
                                            valueRange = -posRange..posRange,
                                            modifier = Modifier.weight(1f).height(22.dp)
                                        )
                                    }

                                    // Rotation (deg) Controls
                                    Text(
                                        "Rotate (°): Pitch ${selectedPart.rotXDeg.roundToInt()} • Yaw ${selectedPart.rotYDeg.roundToInt()} • Roll ${selectedPart.rotZDeg.roundToInt()}",
                                        fontSize = 10.sp
                                    )
                                    Row(horizontalArrangement = Arrangement.spacedBy(4.dp)) {
                                        Slider(
                                            value = selectedPart.rotXDeg.coerceIn(-180f, 180f),
                                            onValueChange = { v -> updateAssemblyPart(selectedPart.id) { it.copy(rotXDeg = (v / 5f).roundToInt() * 5f) } },
                                            valueRange = -180f..180f,
                                            modifier = Modifier.weight(1f).height(22.dp)
                                        )
                                        Slider(
                                            value = selectedPart.rotYDeg.coerceIn(-180f, 180f),
                                            onValueChange = { v -> updateAssemblyPart(selectedPart.id) { it.copy(rotYDeg = (v / 5f).roundToInt() * 5f) } },
                                            valueRange = -180f..180f,
                                            modifier = Modifier.weight(1f).height(22.dp)
                                        )
                                        Slider(
                                            value = selectedPart.rotZDeg.coerceIn(-180f, 180f),
                                            onValueChange = { v -> updateAssemblyPart(selectedPart.id) { it.copy(rotZDeg = (v / 5f).roundToInt() * 5f) } },
                                            valueRange = -180f..180f,
                                            modifier = Modifier.weight(1f).height(22.dp)
                                        )
                                    }

                                    // Scale (Uniform & Independent X/Y/Z) so user can stretch wing span, widen chord, or thicken part!
                                    Text(
                                        "Scale: X ${(selectedPart.scaleX * 100f).roundToInt()}% • Y ${(selectedPart.scaleY * 100f).roundToInt()}% • Z ${(selectedPart.scaleZ * 100f).roundToInt()}%",
                                        fontSize = 10.sp
                                    )
                                    val uniScale = ((selectedPart.scaleX + selectedPart.scaleY + selectedPart.scaleZ) / 3f).coerceIn(0.25f, 3.0f)
                                    Row(verticalAlignment = Alignment.CenterVertically, horizontalArrangement = Arrangement.spacedBy(4.dp)) {
                                        Text("All:", fontSize = 9.sp)
                                        Slider(
                                            value = uniScale,
                                            onValueChange = { v ->
                                                val s = (v * 20f).roundToInt() / 20f
                                                updateAssemblyPart(selectedPart.id) { it.copy(scaleX = s, scaleY = s, scaleZ = s) }
                                            },
                                            valueRange = 0.25f..3.0f,
                                            modifier = Modifier.weight(1f).height(22.dp)
                                        )
                                        TextButton(
                                            onClick = {
                                                updateAssemblyPart(selectedPart.id) {
                                                    it.copy(
                                                        posXmm = it.basePosMm.x,
                                                        posYmm = it.basePosMm.y,
                                                        posZmm = it.basePosMm.z,
                                                        rotXDeg = 0f, rotYDeg = 0f, rotZDeg = 0f,
                                                        scaleX = 1f, scaleY = 1f, scaleZ = 1f
                                                    )
                                                }
                                                testDeflectDeg = 0f
                                            },
                                            contentPadding = PaddingValues(horizontal = 4.dp, vertical = 0.dp),
                                            modifier = Modifier.height(22.dp)
                                        ) { Text("Reset", fontSize = 9.sp) }
                                    }
                                    Row(horizontalArrangement = Arrangement.spacedBy(4.dp)) {
                                        Slider(
                                            value = selectedPart.scaleX.coerceIn(0.25f, 3.0f),
                                            onValueChange = { v -> updateAssemblyPart(selectedPart.id) { it.copy(scaleX = (v * 20f).roundToInt() / 20f) } },
                                            valueRange = 0.25f..3.0f,
                                            modifier = Modifier.weight(1f).height(22.dp)
                                        )
                                        Slider(
                                            value = selectedPart.scaleY.coerceIn(0.25f, 3.0f),
                                            onValueChange = { v -> updateAssemblyPart(selectedPart.id) { it.copy(scaleY = (v * 20f).roundToInt() / 20f) } },
                                            valueRange = 0.25f..3.0f,
                                            modifier = Modifier.weight(1f).height(22.dp)
                                        )
                                        Slider(
                                            value = selectedPart.scaleZ.coerceIn(0.25f, 3.0f),
                                            onValueChange = { v -> updateAssemblyPart(selectedPart.id) { it.copy(scaleZ = (v * 20f).roundToInt() / 20f) } },
                                            valueRange = 0.25f..3.0f,
                                            modifier = Modifier.weight(1f).height(22.dp)
                                        )
                                    }

                                    // Full-Resolution Binary .STL Export for 3D Printing!
                                    HorizontalDivider(color = Color(0x3381D4FA))
                                    Text("Export Modified STL for 3D Printing (mm)", fontWeight = FontWeight.Bold, fontSize = 10.sp, color = Color(0xFF69F0AE))
                                    Row(horizontalArrangement = Arrangement.spacedBy(4.dp), modifier = Modifier.fillMaxWidth()) {
                                        Button(
                                            onClick = {
                                                pendingExportSelectedOnly = true
                                                val safeName = selectedPart.name.replace(Regex("[^A-Za-z0-9_-]"), "_")
                                                stlExportLauncher.launch("${safeName}_modified.stl")
                                            },
                                            colors = ButtonDefaults.buttonColors(containerColor = Color(0xFF1B5E20), contentColor = Color.White),
                                            modifier = Modifier.weight(1f).height(32.dp),
                                            contentPadding = PaddingValues(horizontal = 4.dp, vertical = 0.dp)
                                        ) {
                                            Icon(Icons.Default.SaveAlt, contentDescription = null, modifier = Modifier.size(14.dp))
                                            Spacer(Modifier.width(3.dp))
                                            Text("Export Part .STL", fontSize = 9.sp, maxLines = 1)
                                        }
                                        OutlinedButton(
                                            onClick = {
                                                pendingExportSelectedOnly = false
                                                val safeName = aircraftName.replace(Regex("[^A-Za-z0-9_-]"), "_")
                                                stlExportLauncher.launch("${safeName}_assembled.stl")
                                            },
                                            modifier = Modifier.weight(1f).height(32.dp),
                                            contentPadding = PaddingValues(horizontal = 4.dp, vertical = 0.dp)
                                        ) {
                                            Text("Export Frame .STL", fontSize = 9.sp, maxLines = 1)
                                        }
                                    }
                                }
                            }
                        }
                    }

                    2 -> {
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
                            Text("Aerodynamic & Propulsion Test", fontWeight = FontWeight.Bold, fontSize = 12.sp, color = Color(0xFF81D4FA))
                            Text(
                                "Airspeed: ${fmt(testAirspeedMs.toDouble(), 1)} m/s (${fmt(testAirspeedMs * 3.6, 0)} km/h)",
                                style = MaterialTheme.typography.bodySmall
                            )
                            Slider(
                                value = testAirspeedMs,
                                onValueChange = { testAirspeedMs = (it * 2f).roundToInt() / 2f },
                                valueRange = 8f..60f,
                                modifier = Modifier.height(26.dp)
                            )

                            Text(
                                "Motor Thrust: ${airframeSpec.motorThrustGrams} g  •  T/W ${fmt(airframeSpec.thrustToWeightRatio, 2)}:1",
                                style = MaterialTheme.typography.bodySmall,
                                color = if (aeroResult.canSustainLevelFlight) Color(0xFFFFD54F) else Color(0xFFFF5252)
                            )
                            Slider(
                                value = airframeSpec.thrustToWeightRatio.toFloat().coerceIn(0.25f, 2.50f),
                                onValueChange = { sliderTw ->
                                    val snappedTw = (sliderTw * 20f).roundToInt() / 20.0
                                    val nextThrust = (airframeSpec.weightGrams * snappedTw).roundToInt().coerceIn(100, 40000)
                                    thrustText = nextThrust.toString()
                                    onAirframeSpecChange(airframeSpec.copy(motorThrustGrams = nextThrust))
                                },
                                valueRange = 0.25f..2.50f,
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

                            if (activeFlapClBoostMax > 0.0) {
                                Text(
                                    "Wing Flaps Deploy: ${aeroFlapDeployPct.roundToInt()}% (Area ${fmt(activeFlapAreaM2 * 100.0, 2)} dm² • +${fmt(activeFlapClBoostMax * (aeroFlapDeployPct / 100.0), 2)} CLmax)",
                                    style = MaterialTheme.typography.bodySmall,
                                    color = Color(0xFFFFD54F)
                                )
                                Slider(
                                    value = aeroFlapDeployPct,
                                    onValueChange = { aeroFlapDeployPct = (it / 5f).roundToInt() * 5f },
                                    valueRange = 0f..100f,
                                    modifier = Modifier.height(26.dp)
                                )
                            }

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
                                        "• Propulsion: ${airframeSpec.motorThrustGrams}g (T/W ${fmt(aeroResult.thrustToWeight, 2)}) • Pitch ${fmt(aeroResult.propPitchSpeedMs, 0)} m/s",
                                        fontSize = 10.sp,
                                        color = Color(0xFFFFD54F)
                                    )
                                    Text(
                                        text = if (aeroResult.canSustainLevelFlight) {
                                            "• Max Speed: ${fmt(aeroResult.maxLevelSpeedMs, 1)} m/s • Max Climb: +${fmt(aeroResult.maxClimbRateMs.coerceAtLeast(0.0), 1)} m/s"
                                        } else {
                                            "• UNDERPOWERED: Max ${fmt(aeroResult.topThrustLimitedSpeedMs, 1)} m/s < Vstall ${fmt(aeroResult.stallSpeedMs, 1)} m/s!"
                                        },
                                        fontSize = 10.sp,
                                        fontWeight = FontWeight.SemiBold,
                                        color = if (aeroResult.canSustainLevelFlight) Color(0xFF69F0AE) else Color(0xFFFF5252)
                                    )
                                    Text(
                                        "• Throttle @ ${fmt(testAirspeedMs.toDouble(), 0)} m/s: ${if (aeroResult.throttleRequiredPct > 100.0) ">100% (OVER)" else "${fmt(aeroResult.throttleRequiredPct, 0)}%"} • Cruise ${fmt(aeroResult.powerElecW, 0)}W (Peak ${fmt(aeroResult.peakMotorElecW, 0)}W)",
                                        fontSize = 10.sp
                                    )
                                    val (afFlightMin, afRangeKm) = remember(batteryProfile, aeroResult.powerElecW, testAirspeedMs) {
                                        FlightTimeEstimator(batteryProfile).estimateFromAeroPower(
                                            aeroElecPowerW = aeroResult.powerElecW,
                                            cruiseSpeedMs = testAirspeedMs.toDouble()
                                        )
                                    }
                                    Text(
                                        text = "• Est. Flight Time (${batteryProfile.capacityMah.toInt()}mAh ${batteryProfile.cells}S ${batteryProfile.chemistry.name}): ${fmt(afFlightMin, 1)} min • Range ${fmt(afRangeKm, 1)} km (incl. Pi 5)",
                                        fontSize = 10.sp,
                                        fontWeight = FontWeight.SemiBold,
                                        color = Color(0xFF69F0AE)
                                    )
                                }
                            }

                            Row(horizontalArrangement = Arrangement.spacedBy(6.dp), modifier = Modifier.fillMaxWidth()) {
                                OutlinedButton(
                                    onClick = onOpenBatteryConfig,
                                    modifier = Modifier.height(34.dp),
                                    contentPadding = PaddingValues(horizontal = 8.dp, vertical = 2.dp)
                                ) {
                                    Text("Battery (${batteryProfile.capacityMah.toInt()}mAh)", fontSize = 10.sp, maxLines = 1)
                                }
                                Button(
                                    onClick = {
                                        val recSpd = aeroResult.safeApproachMs.coerceIn(10.0, 48.0)
                                        onApplyApproachSpeed(recSpd)
                                        onStatus("Set Net Approach Speed to ${fmt(recSpd, 1)} m/s (1.35x stall)")
                                    },
                                    modifier = Modifier.weight(1f).height(34.dp),
                                    contentPadding = PaddingValues(horizontal = 8.dp, vertical = 2.dp)
                                ) {
                                    Text("Safe Appr (${fmt(aeroResult.safeApproachMs, 1)} m/s) → Net", fontSize = 10.sp, maxLines = 1)
                                }
                            }
                        }
                    }
                }

                HorizontalDivider(color = Color(0x3381D4FA))

                // Persistent 1-Tap Deploy Tested Airframe -> 3D Sim Flight Testing!
                val oneGStress = remember(airframeSpec, approachConfig.approachSpeedMs, netStopDistM) {
                    computeAirframeStress(
                        spec = airframeSpec,
                        loadG = 1.0,
                        isNetImpact = false,
                        approachSpeedMs = approachConfig.approachSpeedMs,
                        netStopDistM = netStopDistM.toDouble()
                    )
                }
                val isSynced = deployedAirframe != null &&
                    deployedAirframe.sourceLabel == activeMesh.sourceLabel &&
                    deployedAirframe.spec == airframeSpec

                Button(
                    onClick = {
                        val (simRigidTris, simMoving) = if (assemblyParts.isNotEmpty() && assemblyPreview != null) {
                            buildSimGeometryFromAssembly(assemblyParts, assemblyPreview.centerMm)
                        } else {
                            Pair(buildSimLightweightTris(activeMesh, maxSimTris = 1150), emptyList())
                        }
                        val maxSafeG = oneGStress.safetyFactor.coerceIn(1.2, 18.0)
                        val profile = TestedAirframeProfile(
                            sourceLabel = activeMesh.sourceLabel,
                            simTris = simRigidTris,
                            halfSpanM = activeMesh.halfSpanM,
                            halfLenM = activeMesh.halfLenM,
                            spec = airframeSpec,
                            wingAreaM2 = aeroResult.wingAreaM2,
                            aspectRatio = aeroResult.aspectRatio,
                            wingLoadingGDm2 = aeroResult.wingLoadingGDm2,
                            stallSpeedMs = aeroResult.stallSpeedMs,
                            recommendedCruiseMs = aeroResult.recommendedCruiseMs,
                            safeApproachMs = aeroResult.safeApproachMs,
                            ldRatio = aeroResult.ldRatio,
                            maxSafeG = maxSafeG,
                            netStopDistM = netStopDistM.toDouble(),
                            motorThrustGrams = airframeSpec.motorThrustGrams,
                            thrustToWeight = aeroResult.thrustToWeight,
                            staticThrustN = aeroResult.staticThrustN,
                            propPitchSpeedMs = aeroResult.propPitchSpeedMs,
                            maxLevelSpeedMs = aeroResult.maxLevelSpeedMs,
                            topThrustLimitedSpeedMs = aeroResult.topThrustLimitedSpeedMs,
                            maxClimbRateMs = aeroResult.maxClimbRateMs,
                            canSustainLevelFlight = aeroResult.canSustainLevelFlight,
                            movingSurfaces = simMoving,
                            flapAreaM2 = activeFlapAreaM2,
                            flapClBoostMax = activeFlapClBoostMax,
                            tailMechanismRig = if (tailMechCfg.enabled) {
                                val sledPart = assemblyParts.firstOrNull { it.name == MC01_SLED_NAME }
                                val deployedCfg = if (sledPart != null) {
                                    tailMechCfg.copy(tailPosYmm = sledPart.posYmm, tailPosZmm = sledPart.posZmm)
                                } else {
                                    tailMechCfg
                                }
                                SimTailMechanismRig(
                                    config = deployedCfg,
                                    centerOffsetMm = assemblyPreview?.centerMm ?: Vec3f(0f, 0f, 0f),
                                    sledId = sledPart?.id
                                )
                            } else {
                                null
                            }
                        )
                        onDeployToSim3D(profile)
                    },
                    colors = ButtonDefaults.buttonColors(
                        containerColor = if (isSynced) Color(0xFF2E7D32) else Color(0xFF00838F),
                        contentColor = Color.White
                    ),
                    modifier = Modifier.fillMaxWidth().height(36.dp),
                    contentPadding = PaddingValues(horizontal = 8.dp, vertical = 2.dp)
                ) {
                    Icon(Icons.Default.FlightTakeoff, contentDescription = null, modifier = Modifier.size(16.dp))
                    Spacer(Modifier.width(5.dp))
                    Text(
                        text = run {
                            val mv = assemblyPreview?.movingCount ?: 0
                            val mvTag = if (mv > 0) " ($mv moving)" else ""
                            if (isSynced) "Synced in 3D Sim$mvTag • Open Test" else "Deploy Airframe$mvTag → 3D Sim"
                        },
                        fontSize = 11.sp,
                        fontWeight = FontWeight.Bold,
                        maxLines = 1
                    )
                }
            }
        }
    }
}

// ======================= PHYSICS & ANALYTICAL SOLVERS =======================

internal fun computeAirframeAero(
    spec: AirframeSpec,
    mesh: AirframeMesh3D,
    frameType: FrameType,
    weather: FlightWeather,
    airspeedMs: Double,
    aoaDeg: Double,
    flapClBoost: Double = 0.0
): AeroResult {
    val b = (spec.wingspanMm / 1000.0).coerceAtLeast(0.15)
    val c = (spec.meanChordMm / 1000.0).coerceAtLeast(0.03)
    val sArea = mesh.extractedAreaM2 ?: (b * c)
    val ar = (b * b) / sArea.coerceAtLeast(0.005)
    val weightKg = spec.weightGrams / 1000.0
    val weightN = weightKg * 9.81
    val rho = ((weather.pressureHpa * 100.0) / (287.05 * (weather.tempC + 273.15))).coerceIn(0.85, 1.45)

    val isWing = frameType == FrameType.FLYING_WING
    val eOswald = if (isWing) 0.78 else 0.83
    val sweepRad = Math.toRadians(spec.sweepDeg)
    val aSlope = (2.0 * PI * ar) / (2.0 + sqrt(4.0 + ar * ar * (1.0 + tan(sweepRad) * tan(sweepRad))))
    val cl0 = (if (isWing) 0.14 else 0.22) + flapClBoost * 0.55
    val clMax = (if (isWing) 1.15 else 1.38) + flapClBoost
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

    val cd0 = (if (isWing) 0.028 else 0.039) + flapClBoost * 0.085
    val cdi = (cl * cl) / (PI * eOswald * ar.coerceAtLeast(1.0))
    val cd = cd0 + cdi + stallDragAdd
    val fuselageParasiticArea = 0.0045
    val q = 0.5 * rho * airspeedMs * airspeedMs
    val liftN = q * sArea * cl
    val dragN = q * (sArea * cd + fuselageParasiticArea)
    val ld = (sArea * cl) / (sArea * cd + fuselageParasiticArea).coerceAtLeast(0.001)
    val powerMechW = dragN * airspeedMs
    val powerElecW = powerMechW / 0.62

    val vStall = sqrt((2.0 * weightN) / (rho * sArea * clMax).coerceAtLeast(0.005))
    val safeAppr = (vStall * 1.35).coerceIn(10.0, 48.0)
    val wingLoadingGDm2 = spec.weightGrams.toDouble() / (sArea * 100.0).coerceAtLeast(0.25)
    val reynolds = (rho * airspeedMs * c) / 1.81e-5

    // Propulsion model: static thrust -> dynamic prop thrust roll-off vs pitch speed
    val staticThrustN = (spec.motorThrustGrams / 1000.0) * 9.81
    val twRatio = spec.thrustToWeightRatio
    val propPitchSpeedMs = (22.0 + 18.0 * twRatio).coerceIn(22.0, 68.0)

    fun dynamicThrustAt(v: Double): Double {
        if (v >= propPitchSpeedMs) return 0.0
        return staticThrustN * (1.0 - (v / propPitchSpeedMs).pow(1.6)).coerceAtLeast(0.0)
    }

    fun levelDragAt(v: Double): Double {
        val qv = 0.5 * rho * v * v
        val clv = (weightN / (qv * sArea).coerceAtLeast(1e-4)).coerceAtMost(clMax * 1.15)
        val cdv = cd0 + (clv * clv) / (PI * eOswald * ar.coerceAtLeast(1.0))
        return qv * (sArea * cdv + fuselageParasiticArea)
    }

    var canSustain = false
    var vMaxLevel = 0.0
    var maxClimbRate = -10.0
    if (propPitchSpeedMs > vStall) {
        val steps = 160
        for (i in 1..steps) {
            val v = vStall + (propPitchSpeedMs - vStall) * (i.toDouble() / steps.toDouble())
            val tAvail = dynamicThrustAt(v)
            val dReq = levelDragAt(v)
            val roc = ((tAvail - dReq) * v) / weightN.coerceAtLeast(0.1)
            if (roc > maxClimbRate) maxClimbRate = roc
            if (tAvail >= dReq) {
                canSustain = true
                vMaxLevel = v
            }
        }
    }

    var vTopThrust = 8.0
    for (i in 1..160) {
        val v = 5.0 + (propPitchSpeedMs - 5.0) * (i.toDouble() / 160.0)
        if (dynamicThrustAt(v) >= levelDragAt(v)) {
            vTopThrust = v
        }
    }

    val recCruise = if (canSustain) {
        val lo = (vStall * 1.12).coerceIn(10.0, 58.0)
        val hi = max(lo, (vMaxLevel * 0.88).coerceIn(10.0, 58.0))
        (vStall * 1.40).coerceIn(lo, hi)
    } else {
        vTopThrust.coerceIn(10.0, 58.0)
    }

    val dynThrustNow = dynamicThrustAt(airspeedMs)
    val thrReqPct = if (dynThrustNow > 0.05) {
        ((dragN / dynThrustNow) * 100.0).coerceIn(0.0, 250.0)
    } else {
        250.0
    }
    val peakMotorElecW = (spec.motorThrustGrams / 1000.0) * (145.0 + 35.0 * min(twRatio, 2.2))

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
        reynoldsNumber = reynolds,
        thrustToWeight = twRatio,
        staticThrustN = staticThrustN,
        dynamicThrustN = dynThrustNow,
        propPitchSpeedMs = propPitchSpeedMs,
        maxLevelSpeedMs = vMaxLevel,
        topThrustLimitedSpeedMs = vTopThrust,
        recommendedCruiseMs = recCruise,
        maxClimbRateMs = if (canSustain) maxClimbRate else 0.0,
        throttleRequiredPct = thrReqPct,
        canSustainLevelFlight = canSustain,
        peakMotorElecW = peakMotorElecW
    )
}

internal fun computeAirframeStress(
    spec: AirframeSpec,
    loadG: Double,
    isNetImpact: Boolean,
    approachSpeedMs: Double,
    netStopDistM: Double
): StressResult {
    val b = (spec.wingspanMm / 1000.0).coerceAtLeast(0.15)
    val c = (spec.meanChordMm / 1000.0).coerceAtLeast(0.03)
    val weightKg = spec.weightGrams / 1000.0
    val weightN = weightKg * 9.81

    val halfSpan = b * 0.5
    val fHalfN = 0.5 * loadG * weightN
    val yCp = (4.0 / (3.0 * PI)) * halfSpan
    val mRootNm = fHalfN * yCp

    val hRoot = (c * (spec.thicknessPct / 100.0)).coerceAtLeast(0.008)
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

    val skinStressMpa = ((2.2 * mRootNm * (hRoot * 0.5) * eSkinPa) / eiTotal) / 1e6
    val sparStressMpa = if (eiSpar > 0.0) {
        ((1.3 * mRootNm * (doM * 0.5) * eSparPa) / eiTotal) / 1e6
    } else {
        0.0
    }

    val tipDeflMm = ((fHalfN * halfSpan.pow(3)) / (8.0 * eiTotal)) * 1000.0

    val netG = (approachSpeedMs * approachSpeedMs) / (2.0 * 9.81 * netStopDistM.coerceAtLeast(0.5))
    val netForceN = weightKg * netG * 9.81
    val noseContactAreaM2 = (0.045 * wallM * 4.0).coerceAtLeast(1e-5)
    val netNoseStressMpa = (netForceN / noseContactAreaM2) / 1e6 * 0.35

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
            val u = i.toFloat() / (stations - 1)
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
    val tc = (spec.thicknessPct / 100.0).toFloat().coerceIn(0.06f, 0.22f)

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
            tris.add(MeshTri(u0[k], u1[k], u1[k + 1], tag))
            tris.add(MeshTri(u0[k], u1[k + 1], u0[k + 1], tag))
            tris.add(MeshTri(l0[k], l1[k + 1], l1[k], tag))
            tris.add(MeshTri(l0[k], l0[k + 1], l1[k + 1], tag))
        }
    }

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
        extractedAreaM2 = areaAcc.coerceAtLeast(0.01),
        extractedAspectRatio = ar,
        extractedSweepDeg = top.estimatedSweepDeg,
        extractedMeanChordMm = ((areaAcc / spanM) * 1000.0).roundToInt()
    )
}

// ======================= WATERTIGHT .STL / .OBJ CAD PARSER + SYMMETRY AUTO-ALIGN =======================

internal fun readUriBytesLimited(context: Context, uri: Uri, maxBytes: Int = 32 * 1024 * 1024): ByteArray? {
    return context.contentResolver.openInputStream(uri)?.use { input ->
        val bis = BufferedInputStream(input)
        val out = ByteArrayOutputStream()
        val buf = ByteArray(16384)
        var total = 0
        while (true) {
            val n = bis.read(buf)
            if (n <= 0) break
            total += n
            if (total > maxBytes) break
            out.write(buf, 0, n)
        }
        out.toByteArray()
    }
}

private fun parseStlOrObjFromUri(context: Context, uri: Uri, displayName: String): AirframeMesh3D? {
    val bytes = readUriBytesLimited(context, uri, 32 * 1024 * 1024) ?: return null

    val lower = displayName.lowercase()
    val rawFloats = when {
        lower.endsWith(".obj") -> parseObjFloatArray(bytes)
        else -> parseStlFloatArray(bytes)
    }
    val rawTriCount = rawFloats.size / 9
    if (rawTriCount == 0) return null

    // 1. Compute raw bounding box across ALL triangles
    var minX = Float.MAX_VALUE; var maxX = -Float.MAX_VALUE
    var minY = Float.MAX_VALUE; var maxY = -Float.MAX_VALUE
    var minZ = Float.MAX_VALUE; var maxZ = -Float.MAX_VALUE
    var vi = 0
    while (vi < rawFloats.size) {
        val x = rawFloats[vi]; val y = rawFloats[vi + 1]; val z = rawFloats[vi + 2]
        if (x < minX) minX = x; if (x > maxX) maxX = x
        if (y < minY) minY = y; if (y > maxY) maxY = y
        if (z < minZ) minZ = z; if (z > maxZ) maxZ = z
        vi += 3
    }
    val ext = floatArrayOf(
        (maxX - minX).coerceAtLeast(1e-4f),
        (maxY - minY).coerceAtLeast(1e-4f),
        (maxZ - minZ).coerceAtLeast(1e-4f)
    )
    val ctr = floatArrayOf((minX + maxX) * 0.5f, (minY + maxY) * 0.5f, (minZ + maxZ) * 0.5f)
    val maxExt = max(ext[0], max(ext[1], ext[2]))

    // Auto-detect STL CAD units -> convert to millimeters!
    val unitToMm = when {
        maxExt in 0.08f..6.5f -> 1000f    // meters -> mm
        maxExt in 6.5f..65f -> 10f        // centimeters -> mm
        else -> 1f                        // already mm (standard for 3D printing / CAD)
    }

    // 2. Watertight Adaptive Vertex-Clustering Decimation (NEVER skips random triangles!)
    val decimated = decimateWatertightVertexCluster(rawFloats, minX, minY, minZ, maxExt, targetMaxTris = 2800)
    if (decimated.isEmpty()) return null

    // 3. Auto-detect Up axis (smallest extent) and Wingspan vs Length via 3D bilateral mirror symmetry!
    val upAxis = when {
        ext[0] <= ext[1] && ext[0] <= ext[2] -> 0
        ext[1] <= ext[0] && ext[1] <= ext[2] -> 1
        else -> 2
    }
    val horizAxes = (0..2).filter { it != upAxis }
    val h0 = horizAxes[0]
    val h1 = horizAxes[1]

    fun axisVal(v: Vec3f, axis: Int): Float = when (axis) {
        0 -> v.x; 1 -> v.y; else -> v.z
    }
    val mins = floatArrayOf(minX, minY, minZ)

    val gRes = 32
    val uRes = 16
    val occ = HashSet<Int>(decimated.size)
    for (t in decimated) {
        for (v in listOf(t.a, t.b, t.c)) {
            val i0 = (((axisVal(v, h0) - mins[h0]) / ext[h0]) * gRes).toInt().coerceIn(0, gRes - 1)
            val i1 = (((axisVal(v, h1) - mins[h1]) / ext[h1]) * gRes).toInt().coerceIn(0, gRes - 1)
            val iu = (((axisVal(v, upAxis) - mins[upAxis]) / ext[upAxis]) * uRes).toInt().coerceIn(0, uRes - 1)
            occ.add((i0 shl 10) or (i1 shl 5) or iu)
        }
    }

    var hitsH0 = 0
    var hitsH1 = 0
    for (code in occ) {
        val i0 = (code shr 10) and 31
        val i1 = (code shr 5) and 31
        val iu = code and 31
        if (occ.contains(((gRes - 1 - i0) shl 10) or (i1 shl 5) or iu)) hitsH0 += 1
        if (occ.contains((i0 shl 10) or ((gRes - 1 - i1) shl 5) or iu)) hitsH1 += 1
    }
    val symH0 = hitsH0.toFloat() / occ.size.coerceAtLeast(1)
    val symH1 = hitsH1.toFloat() / occ.size.coerceAtLeast(1)

    // Higher mirror symmetry = Left-Right Wingspan axis!
    val spanAxis: Int
    val lenAxis: Int
    if (symH0 > symH1 + 0.04f) {
        spanAxis = h0; lenAxis = h1
    } else if (symH1 > symH0 + 0.04f) {
        spanAxis = h1; lenAxis = h0
    } else {
        if (ext[h0] >= ext[h1]) { spanAxis = h0; lenAxis = h1 } else { spanAxis = h1; lenAxis = h0 }
    }

    // 4. Identify Tail end (-Z) vs Nose end (+Z) by vertical fin / tail height asymmetry
    var posMinU = Float.MAX_VALUE; var posMaxU = -Float.MAX_VALUE
    var negMinU = Float.MAX_VALUE; var negMaxU = -Float.MAX_VALUE
    val posThresh = ctr[lenAxis] + ext[lenAxis] * 0.25f
    val negThresh = ctr[lenAxis] - ext[lenAxis] * 0.25f
    for (t in decimated) {
        for (v in listOf(t.a, t.b, t.c)) {
            val lv = axisVal(v, lenAxis)
            val uv = axisVal(v, upAxis)
            if (lv > posThresh) {
                if (uv < posMinU) posMinU = uv
                if (uv > posMaxU) posMaxU = uv
            } else if (lv < negThresh) {
                if (uv < negMinU) negMinU = uv
                if (uv > negMaxU) negMaxU = uv
            }
        }
    }
    val posTailSpan = if (posMaxU > posMinU) posMaxU - posMinU else 0f
    val negTailSpan = if (negMaxU > negMinU) negMaxU - negMinU else 0f
    // Tail end goes to -Z, Nose goes to +Z (into incoming airflow!)
    val lenSign = if (posTailSpan > negTailSpan + ext[upAxis] * 0.06f) -1f else 1f

    // Ensure vertical tail fin points UP (+Y)
    val tailAbove = if (lenSign < 0f) (posMaxU - ctr[upAxis]) else (negMaxU - ctr[upAxis])
    val tailBelow = if (lenSign < 0f) (ctr[upAxis] - posMinU) else (ctr[upAxis] - negMinU)
    val upSign = if (tailBelow > tailAbove * 1.15f) -1f else 1f

    // Transform decimated mesh into right-handed millimeter coordinates: X = wingspan, Y = up, Z = nose (+Z)
    val alignedMmTris = decimated.map { t ->
        fun mapPt(v: Vec3f): Vec3f {
            val sx = (axisVal(v, spanAxis) - ctr[spanAxis]) * unitToMm
            val sy = (axisVal(v, upAxis) - ctr[upAxis]) * upSign * unitToMm
            val sz = (axisVal(v, lenAxis) - ctr[lenAxis]) * lenSign * unitToMm
            return Vec3f(sx, sy, sz)
        }
        MeshTri(mapPt(t.a), mapPt(t.b), mapPt(t.c), 0)
    }

    return finalizeAlignedMeshFromMillimeterTris(alignedMmTris, "3D CAD: $displayName")
}

internal fun finalizeAlignedMeshFromMillimeterTris(
    mmTris: List<MeshTri>,
    sourceLabel: String
): AirframeMesh3D {
    var minX = Float.MAX_VALUE; var maxX = -Float.MAX_VALUE
    var minY = Float.MAX_VALUE; var maxY = -Float.MAX_VALUE
    var minZ = Float.MAX_VALUE; var maxZ = -Float.MAX_VALUE
    for (t in mmTris) {
        for (v in listOf(t.a, t.b, t.c)) {
            if (v.x < minX) minX = v.x; if (v.x > maxX) maxX = v.x
            if (v.y < minY) minY = v.y; if (v.y > maxY) maxY = v.y
            if (v.z < minZ) minZ = v.z; if (v.z > maxZ) maxZ = v.z
        }
    }
    val cx = (minX + maxX) * 0.5f
    val cy = (minY + maxY) * 0.5f
    val cz = (minZ + maxZ) * 0.5f
    val spanMm = (maxX - minX).coerceAtLeast(10f)
    val heightMm = (maxY - minY).coerceAtLeast(5f)
    val lenMm = (maxZ - minZ).coerceAtLeast(10f)

    // Center & assign semantic partTag (0=wing, 1=fuselage, 2=tail) for clean visual shading
    val centered = mmTris.map { t ->
        val a = Vec3f(t.a.x - cx, t.a.y - cy, t.a.z - cz)
        val b = Vec3f(t.b.x - cx, t.b.y - cy, t.b.z - cz)
        val c = Vec3f(t.c.x - cx, t.c.y - cy, t.c.z - cz)
        val avgAbsX = (abs(a.x) + abs(b.x) + abs(c.x)) / 3f
        val avgZ = (a.z + b.z + c.z) / 3f
        val tag = when {
            avgZ < -lenMm * 0.30f -> 2
            avgAbsX < spanMm * 0.10f -> 1
            else -> 0
        }
        MeshTri(a, b, c, tag)
    }

    // Rasterize aligned top-down (X, Z) planform onto 80x80 grid to measure REAL wing area, chord & sweep!
    val gW = 80
    val gH = 80
    val grid = BooleanArray(gW * gH)
    val halfSpan = spanMm * 0.5f
    val halfLen = lenMm * 0.5f

    for (t in centered) {
        val ax = ((t.a.x + halfSpan) / spanMm) * (gW - 1)
        val az = ((t.a.z + halfLen) / lenMm) * (gH - 1)
        val bx = ((t.b.x + halfSpan) / spanMm) * (gW - 1)
        val bz = ((t.b.z + halfLen) / lenMm) * (gH - 1)
        val cx2 = ((t.c.x + halfSpan) / spanMm) * (gW - 1)
        val cz2 = ((t.c.z + halfLen) / lenMm) * (gH - 1)

        val x0 = floor(min(ax, min(bx, cx2))).toInt().coerceIn(0, gW - 1)
        val x1 = ceil(max(ax, max(bx, cx2))).toInt().coerceIn(0, gW - 1)
        val z0 = floor(min(az, min(bz, cz2))).toInt().coerceIn(0, gH - 1)
        val z1 = ceil(max(az, max(bz, cz2))).toInt().coerceIn(0, gH - 1)

        val denom = (bz - cz2) * (ax - cx2) + (cx2 - bx) * (az - cz2)
        if (abs(denom) < 1e-4f) {
            grid[z0 * gW + x0] = true
            continue
        }
        for (gz in z0..z1) {
            val pz = gz + 0.5f
            for (gx in x0..x1) {
                val px = gx + 0.5f
                val w1 = ((bz - cz2) * (px - cx2) + (cx2 - bx) * (pz - cz2)) / denom
                val w2 = ((cz2 - az) * (px - cx2) + (ax - cx2) * (pz - cz2)) / denom
                val w3 = 1f - w1 - w2
                if (w1 >= -0.05f && w2 >= -0.05f && w3 >= -0.05f) {
                    grid[gz * gW + gx] = true
                }
            }
        }
    }

    // 1-pass morphological bridge fill: close tiny 1-cell seams between decimated triangles before measuring wing area!
    val filled = grid.copyOf()
    for (gz in 1 until gH - 1) {
        for (gx in 1 until gW - 1) {
            val idxCell = gz * gW + gx
            if (!grid[idxCell]) {
                val hBridge = grid[idxCell - 1] && grid[idxCell + 1]
                val vBridge = grid[idxCell - gW] && grid[idxCell + gW]
                if (hBridge || vBridge) filled[idxCell] = true
            }
        }
    }
    System.arraycopy(filled, 0, grid, 0, grid.size)

    var occupiedTotal = 0
    var wingChordSum = 0.0
    var wingColCount = 0
    val colLeadZ = FloatArray(gW) { Float.NaN }
    for (gx in 0 until gW) {
        var minGz = gH
        var maxGz = -1
        var colCells = 0
        for (gz in 0 until gH) {
            if (grid[gz * gW + gx]) {
                occupiedTotal += 1
                colCells += 1
                if (gz < minGz) minGz = gz
                if (gz > maxGz) maxGz = gz
            }
        }
        val spanFrac = abs((gx.toFloat() / (gW - 1)) - 0.5f) * 2f // 0 at fuselage, 1 at tip
        if (colCells > 0 && spanFrac in 0.22f..0.92f) {
            // Measure actual wing chord outside fuselage!
            wingChordSum += (colCells.toDouble() / gH.toDouble()) * lenMm.toDouble()
            wingColCount += 1
            colLeadZ[gx] = ((maxGz.toFloat() / (gH - 1)) - 0.5f) * lenMm
        }
    }

    val fillRatio = (occupiedTotal.toDouble() / (gW * gH).toDouble()).coerceIn(0.08, 0.85)
    // Wing-only mean chord (falls back cleanly if silhouette is blended wing-body)
    val wingChordMm = if (wingColCount >= 6) {
        (wingChordSum / wingColCount).roundToInt().coerceIn(30, 800)
    } else {
        (lenMm * fillRatio).roundToInt().coerceIn(30, 800)
    }

    // Measure wing airfoil thickness % in mid-span wing stations (excluding tall fuselage & tail fin)
    var wMinY = Float.MAX_VALUE
    var wMaxY = -Float.MAX_VALUE
    for (t in centered) {
        for (v in listOf(t.a, t.b, t.c)) {
            val sf = abs(v.x) / halfSpan
            if (sf in 0.30f..0.80f) {
                if (v.y < wMinY) wMinY = v.y
                if (v.y > wMaxY) wMaxY = v.y
            }
        }
    }
    val wingThickMm = if (wMaxY > wMinY) (wMaxY - wMinY) else (wingChordMm * 0.12f)
    val estTcPct = ((wingThickMm / wingChordMm.toFloat().coerceAtLeast(15f)) * 100.0).coerceIn(7.0, 20.0)

    // Estimate leading-edge sweep between 25% and 82% semispan
    val idxInner = ((0.5f + 0.14f) * (gW - 1)).roundToInt().coerceIn(0, gW - 1)
    val idxOuter = ((0.5f + 0.42f) * (gW - 1)).roundToInt().coerceIn(0, gW - 1)
    val estSweep = if (!colLeadZ[idxInner].isNaN() && !colLeadZ[idxOuter].isNaN()) {
        val dz = (colLeadZ[idxInner] - colLeadZ[idxOuter]).coerceAtLeast(0f)
        val dx = ((idxOuter - idxInner).toFloat() / (gW - 1)) * spanMm
        Math.toDegrees(atan2(dz.toDouble(), dx.toDouble().coerceAtLeast(10.0))).coerceIn(0.0, 45.0)
    } else {
        8.0
    }

    val spanM = spanMm / 1000.0
    val lenM = lenMm / 1000.0
    val estWingAreaM2 = (spanM * (wingChordMm / 1000.0)).coerceAtLeast(spanM * lenM * fillRatio * 0.55)

    val metrics = ImportedCadMetrics(
        wingspanMm = spanMm.roundToInt(),
        lengthMm = lenMm.roundToInt(),
        heightMm = heightMm.roundToInt(),
        meanChordMm = wingChordMm,
        thicknessPct = estTcPct,
        sweepDeg = estSweep,
        planformFillRatio = fillRatio
    )

    // Store normalized to real meters (centered at origin)
    val meterTris = centered.map { t ->
        MeshTri(t.a * 0.001f, t.b * 0.001f, t.c * 0.001f, t.partTag)
    }

    return AirframeMesh3D(
        tris = meterTris,
        sourceLabel = sourceLabel,
        halfSpanM = (spanMm * 0.0005f),
        halfLenM = (lenMm * 0.0005f),
        baseSpanMm = spanMm,
        baseLenMm = lenMm,
        baseHeightMm = heightMm,
        planformFillRatio = fillRatio,
        extractedAreaM2 = estWingAreaM2,
        extractedAspectRatio = (spanM * spanM) / estWingAreaM2.coerceAtLeast(0.005),
        extractedSweepDeg = estSweep,
        extractedMeanChordMm = wingChordMm,
        importedMetrics = metrics
    )
}

private fun scaleImportedMesh(raw: AirframeMesh3D, spec: AirframeSpec): AirframeMesh3D {
    val sx = (spec.wingspanMm.toFloat() / raw.baseSpanMm.coerceAtLeast(10f)).coerceIn(0.15f, 10f)
    val sz = (spec.lengthMm.toFloat() / raw.baseLenMm.coerceAtLeast(10f)).coerceIn(0.15f, 10f)
    val sy = ((sx + sz) * 0.5f).coerceIn(0.15f, 10f)
    val scaled = raw.tris.map { t ->
        MeshTri(
            Vec3f(t.a.x * sx, t.a.y * sy, t.a.z * sz),
            Vec3f(t.b.x * sx, t.b.y * sy, t.b.z * sz),
            Vec3f(t.c.x * sx, t.c.y * sy, t.c.z * sz),
            t.partTag
        )
    }
    val spanM = spec.wingspanMm / 1000.0
    val chordM = spec.meanChordMm / 1000.0
    val areaM2 = (spanM * chordM).coerceAtLeast(0.005)
    return raw.copy(
        tris = scaled,
        halfSpanM = (spec.wingspanMm * 0.0005f),
        halfLenM = (spec.lengthMm * 0.0005f),
        extractedAreaM2 = areaM2,
        extractedAspectRatio = (spanM * spanM) / areaM2
    )
}

internal fun decimateWatertightVertexCluster(
    rawFloats: FloatArray,
    minX: Float,
    minY: Float,
    minZ: Float,
    maxExt: Float,
    targetMaxTris: Int
): List<MeshTri> {
    val rawTriCount = rawFloats.size / 9
    if (rawTriCount <= targetMaxTris) {
        val out = ArrayList<MeshTri>(rawTriCount)
        var i = 0
        while (i + 8 < rawFloats.size) {
            out.add(
                MeshTri(
                    Vec3f(rawFloats[i], rawFloats[i + 1], rawFloats[i + 2]),
                    Vec3f(rawFloats[i + 3], rawFloats[i + 4], rawFloats[i + 5]),
                    Vec3f(rawFloats[i + 6], rawFloats[i + 7], rawFloats[i + 8])
                )
            )
            i += 9
        }
        return out
    }

    // Measure exact per-axis bounds so thin wings, flat tail fins & slender fuselages NEVER collapse across their thin axis!
    var bMinX = Float.MAX_VALUE; var bMaxX = -Float.MAX_VALUE
    var bMinY = Float.MAX_VALUE; var bMaxY = -Float.MAX_VALUE
    var bMinZ = Float.MAX_VALUE; var bMaxZ = -Float.MAX_VALUE
    var bi = 0
    while (bi + 2 < rawFloats.size) {
        val x = rawFloats[bi]; val y = rawFloats[bi + 1]; val z = rawFloats[bi + 2]
        if (x < bMinX) bMinX = x; if (x > bMaxX) bMaxX = x
        if (y < bMinY) bMinY = y; if (y > bMaxY) bMaxY = y
        if (z < bMinZ) bMinZ = z; if (z > bMaxZ) bMaxZ = z
        bi += 3
    }
    val extX = (bMaxX - bMinX).coerceAtLeast(1e-4f)
    val extY = (bMaxY - bMinY).coerceAtLeast(1e-4f)
    val extZ = (bMaxZ - bMinZ).coerceAtLeast(1e-4f)
    val trueMaxExt = max(extX, max(extY, extZ)).coerceAtLeast(maxExt.coerceAtLeast(1e-4f))

    // Anisotropic grid levels: give thin axes at least 42% of primary grid resolution so airfoil skins stay 100% solid!
    val gridLevels = intArrayOf(96, 76, 60, 46, 34, 24, 16)
    var bestResult: List<MeshTri> = emptyList()

    for (gridN in gridLevels) {
        val gxN = max((gridN * 0.42f).roundToInt().coerceAtLeast(6), (gridN * sqrt((extX / trueMaxExt).toDouble())).roundToInt()).coerceAtMost(gridN)
        val gyN = max((gridN * 0.42f).roundToInt().coerceAtLeast(6), (gridN * sqrt((extY / trueMaxExt).toDouble())).roundToInt()).coerceAtMost(gridN)
        val gzN = max((gridN * 0.42f).roundToInt().coerceAtLeast(6), (gridN * sqrt((extZ / trueMaxExt).toDouble())).roundToInt()).coerceAtMost(gridN)

        val invX = gxN.toFloat() / extX
        val invY = gyN.toFloat() / extY
        val invZ = gzN.toFloat() / extZ

        val sumX = HashMap<Long, Float>(4096)
        val sumY = HashMap<Long, Float>(4096)
        val sumZ = HashMap<Long, Float>(4096)
        val cnt = HashMap<Long, Int>(4096)

        val triA = ArrayList<Long>(min(rawTriCount, targetMaxTris * 3))
        val triB = ArrayList<Long>(min(rawTriCount, targetMaxTris * 3))
        val triC = ArrayList<Long>(min(rawTriCount, targetMaxTris * 3))

        fun packCell(x: Float, y: Float, z: Float): Long {
            val ix = ((x - bMinX) * invX).toInt().coerceIn(0, gxN)
            val iy = ((y - bMinY) * invY).toInt().coerceIn(0, gyN)
            val iz = ((z - bMinZ) * invZ).toInt().coerceIn(0, gzN)
            return (ix.toLong() shl 24) or (iy.toLong() shl 12) or iz.toLong()
        }

        fun accum(k: Long, x: Float, y: Float, z: Float) {
            val c = cnt[k]
            if (c == null) {
                sumX[k] = x; sumY[k] = y; sumZ[k] = z; cnt[k] = 1
            } else {
                sumX[k] = sumX[k]!! + x
                sumY[k] = sumY[k]!! + y
                sumZ[k] = sumZ[k]!! + z
                cnt[k] = c + 1
            }
        }

        var i = 0
        while (i + 8 < rawFloats.size) {
            val ax = rawFloats[i]; val ay = rawFloats[i + 1]; val az = rawFloats[i + 2]
            val bx = rawFloats[i + 3]; val by = rawFloats[i + 4]; val bz = rawFloats[i + 5]
            val cx = rawFloats[i + 6]; val cy = rawFloats[i + 7]; val cz = rawFloats[i + 8]

            val ca = packCell(ax, ay, az)
            val cb = packCell(bx, by, bz)
            val cc = packCell(cx, cy, cz)
            accum(ca, ax, ay, az)
            accum(cb, bx, by, bz)
            accum(cc, cx, cy, cz)

            if (ca != cb && cb != cc && cc != ca) {
                triA.add(ca); triB.add(cb); triC.add(cc)
            }
            i += 9
        }

        val seen = HashSet<String>(triA.size)
        val clustered = ArrayList<MeshTri>(min(triA.size, targetMaxTris + 600))
        for (k in triA.indices) {
            val a = triA[k]; val b = triB[k]; val c = triC[k]
            var k0 = a; var k1 = b; var k2 = c
            if (k0 > k1) { val tmp = k0; k0 = k1; k1 = tmp }
            if (k1 > k2) { val tmp = k1; k1 = k2; k2 = tmp }
            if (k0 > k1) { val tmp = k0; k0 = k1; k1 = tmp }
            val key = "$k0:$k1:$k2"
            if (!seen.add(key)) continue

            val na = cnt[a]!!.toFloat(); val nb = cnt[b]!!.toFloat(); val nc = cnt[c]!!.toFloat()
            clustered.add(
                MeshTri(
                    Vec3f(sumX[a]!! / na, sumY[a]!! / na, sumZ[a]!! / na),
                    Vec3f(sumX[b]!! / nb, sumY[b]!! / nb, sumZ[b]!! / nb),
                    Vec3f(sumX[c]!! / nc, sumY[c]!! / nc, sumZ[c]!! / nc)
                )
            )
        }
        if (clustered.isNotEmpty()) bestResult = clustered
        if (clustered.size <= targetMaxTris) break
    }
    return bestResult
}

internal fun parseStlFloatArray(bytes: ByteArray): FloatArray {
    if (bytes.size < 84) return FloatArray(0)
    val bb = ByteBuffer.wrap(bytes).order(ByteOrder.LITTLE_ENDIAN)
    val triCount = bb.getInt(80)
    val expectedBinarySize = 84L + triCount.toLong() * 50L
    val isBinary = triCount > 0 && abs(bytes.size.toLong() - expectedBinarySize) <= 64L

    if (isBinary) {
        val safeCount = min(triCount, (bytes.size - 84) / 50).coerceAtMost(550_000)
        val out = FloatArray(safeCount * 9)
        var oi = 0
        for (i in 0 until safeCount) {
            val base = 84 + i * 50
            val ax = bb.getFloat(base + 12); val ay = bb.getFloat(base + 16); val az = bb.getFloat(base + 20)
            val bx = bb.getFloat(base + 24); val by = bb.getFloat(base + 28); val bz = bb.getFloat(base + 32)
            val cx = bb.getFloat(base + 36); val cy = bb.getFloat(base + 40); val cz = bb.getFloat(base + 44)
            if (ax.isFinite() && ay.isFinite() && az.isFinite() &&
                bx.isFinite() && by.isFinite() && bz.isFinite() &&
                cx.isFinite() && cy.isFinite() && cz.isFinite()
            ) {
                out[oi] = ax; out[oi + 1] = ay; out[oi + 2] = az
                out[oi + 3] = bx; out[oi + 4] = by; out[oi + 5] = bz
                out[oi + 6] = cx; out[oi + 7] = cy; out[oi + 8] = cz
                oi += 9
            }
        }
        return if (oi == out.size) out else out.copyOf(oi)
    }

    // ASCII STL parser
    val text = bytes.toString(Charsets.UTF_8)
    val coords = ArrayList<Float>(18000)
    for (line in text.lineSequence()) {
        val t = line.trim()
        if (t.startsWith("vertex ")) {
            val parts = t.split(Regex("\\s+"))
            if (parts.size >= 4) {
                val x = parts[1].toFloatOrNull() ?: continue
                val y = parts[2].toFloatOrNull() ?: continue
                val z = parts[3].toFloatOrNull() ?: continue
                coords.add(x); coords.add(y); coords.add(z)
            }
        }
    }
    val usable = (coords.size / 9) * 9
    return FloatArray(usable) { coords[it] }
}

internal fun parseObjFloatArray(bytes: ByteArray): FloatArray {
    val text = bytes.toString(Charsets.UTF_8)
    val verts = ArrayList<Vec3f>(4000)
    val coords = ArrayList<Float>(18000)
    for (line in text.lineSequence()) {
        val t = line.trim()
        if ((t.startsWith("v ") || t.startsWith("v\t") || t.startsWith("V ") || t.startsWith("V\t"))) {
            val p = t.split(Regex("\\s+"))
            if (p.size >= 4) {
                val x = p[1].toFloatOrNull() ?: continue
                val y = p[2].toFloatOrNull() ?: continue
                val z = p[3].toFloatOrNull() ?: continue
                if (x.isFinite() && y.isFinite() && z.isFinite()) verts.add(Vec3f(x, y, z))
            }
        } else if (t.startsWith("f ") || t.startsWith("f\t") || t.startsWith("F ") || t.startsWith("F\t")) {
            val p = t.split(Regex("\\s+")).drop(1)
            val idxs = p.mapNotNull { tok ->
                val rawIdx = tok.substringBefore("/").toIntOrNull() ?: return@mapNotNull null
                val resolved = if (rawIdx < 0) verts.size + rawIdx else rawIdx - 1
                resolved.takeIf { it in verts.indices }
            }
            for (k in 1 until idxs.size - 1) {
                val a = verts[idxs[0]]; val b = verts[idxs[k]]; val c = verts[idxs[k + 1]]
                coords.add(a.x); coords.add(a.y); coords.add(a.z)
                coords.add(b.x); coords.add(b.y); coords.add(b.z)
                coords.add(c.x); coords.add(c.y); coords.add(c.z)
            }
        }
    }
    val usable = (coords.size / 9) * 9
    return FloatArray(usable) { coords[it] }
}

// ======================= PARAMETRIC 3D AIRFRAME GENERATOR =======================

private fun buildParametricAirframeMesh(frameType: FrameType, spec: AirframeSpec): AirframeMesh3D {
    val tris = ArrayList<MeshTri>(320)
    val spanM = spec.wingspanMm / 1000f
    val halfSpan = spanM * 0.5f
    val lenM = spec.lengthMm / 1000f
    val halfLen = lenM * 0.5f
    val chordM = spec.meanChordMm / 1000f
    val tc = (spec.thicknessPct / 100.0).toFloat().coerceIn(0.06f, 0.22f)
    val sweepTan = tan(Math.toRadians(spec.sweepDeg)).toFloat()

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

    when (frameType) {
        FrameType.FLYING_WING -> {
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
    zoomScale: Float,
    selectedHingeM: Pair<Vec3f, Vec3f>? = null,
    showXRayShell: Boolean = false,
    tailMechFrame: TailMechanismFrame? = null
) {
    val refScale = max(mesh.halfSpanM, mesh.halfLenM).coerceAtLeast(0.12f)
    // Keep camera safely OUTSIDE the aircraft bounding sphere at every zoom level so wings & nose NEVER clip!
    val camDist = refScale * 4.6f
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

    val focal = min(size.width, size.height) * 1.62f * zoomScale.coerceIn(0.42f, 3.2f)
    val cx = size.width * 0.5f
    val cy = size.height * 0.52f

    fun project(p: Vec3f): Pair<Offset, Float>? {
        val rel = p - camPos
        val zCam = rel.dot(camFwd)
        if (zCam <= 0.02f) return null
        val xCam = rel.dot(camRight)
        val yCam = rel.dot(camUp)
        return Pair(Offset(cx + (xCam / zCam) * focal, cy - (yCam / zCam) * focal), zCam)
    }

    // 1. Reference CAD floor grid below aircraft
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

    // Draw clear Forward (+Z) Nose Reference Arrow on the floor grid
    val arrowTail = project(Vec3f(0f, gridY, mesh.halfLenM * 1.02f))
    val arrowHead = project(Vec3f(0f, gridY, mesh.halfLenM * 1.38f))
    val arrowLeft = project(Vec3f(-refScale * 0.08f, gridY, mesh.halfLenM * 1.24f))
    val arrowRight = project(Vec3f(refScale * 0.08f, gridY, mesh.halfLenM * 1.24f))
    if (arrowTail != null && arrowHead != null) {
        drawLine(Color(0xCC00E5FF), arrowTail.first, arrowHead.first, strokeWidth = 2.4f, cap = StrokeCap.Round)
        if (arrowLeft != null) drawLine(Color(0xCC00E5FF), arrowHead.first, arrowLeft.first, strokeWidth = 2.2f, cap = StrokeCap.Round)
        if (arrowRight != null) drawLine(Color(0xCC00E5FF), arrowHead.first, arrowRight.first, strokeWidth = 2.2f, cap = StrokeCap.Round)
    }

    val visualDeflM = if (viewMode == LabViewMode.STRESS && !isNetImpact) {
        ((stress.tipDeflectionMm / 1000.0).toFloat() * 1.8f).coerceIn(0f, mesh.halfSpanM * 0.35f)
    } else {
        0f
    }

    fun deformVertex(v: Vec3f): Vec3f {
        if (visualDeflM <= 0.0005f) return v
        val spanFrac = (abs(v.x) / mesh.halfSpanM.coerceAtLeast(0.08f)).coerceIn(0f, 1.2f)
        return Vec3f(v.x, v.y + visualDeflM * spanFrac * spanFrac, v.z)
    }

    val lightDir = Vec3f(0.45f, 0.82f, 0.36f).normalized()
    val fillLight = Vec3f(-0.4f, 0.3f, -0.7f).normalized()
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
        val shade = (0.36f + 0.50f * abs(n.dot(lightDir)) + 0.16f * abs(n.dot(fillLight))).coerceIn(0.28f, 1.0f)
        val avgX = (va.x + vb.x + vc.x) / 3f
        val avgY = (va.y + vb.y + vc.y) / 3f
        val avgZ = (va.z + vb.z + vc.z) / 3f
        val spanFrac = (abs(avgX) / mesh.halfSpanM.coerceAtLeast(0.08f)).coerceIn(0f, 1f)

        val baseColor = when (viewMode) {
            LabViewMode.MODEL -> when (t.partTag) {
                4 -> Color(0xFF00E5FF) // Selected part highlight!
                5 -> Color(0xFFFFCA28) // Wing flap control surface
                3 -> Color(0xFFFF7043) // Moving elevon / aileron / rudder / prop
                1 -> Color(0xFFD8E4F0)
                2 -> Color(0xFFFFB74D)
                else -> Color(0xFF42A5F5)
            }

            LabViewMode.STRESS -> {
                if (isNetImpact) {
                    val noseProx = ((avgZ / mesh.halfLenM.coerceAtLeast(0.08f)) * 0.5f + 0.5f).coerceIn(0f, 1f)
                    val localStress = (stressRatioRoot * noseProx * noseProx * 1.25f)
                    heatColor(localStress)
                } else {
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
                    lerpColor(Color(0xFF4FC3F7), Color(0xFF00E5FF), (liftNorm * elliptic).coerceIn(0f, 1f))
                } else {
                    lerpColor(Color(0xFF81C784), Color(0xFFFFB74D), (liftNorm * elliptic).coerceIn(0f, 1f))
                }
            }
        }

        val isShellPart = t.partTag == 0 || t.partTag == 1
        val triAlpha = if (showXRayShell && viewMode == LabViewMode.MODEL && isShellPart) 0.22f else 0.98f
        val shaded = Color(
            red = (baseColor.red * shade).coerceIn(0f, 1f),
            green = (baseColor.green * shade).coerceIn(0f, 1f),
            blue = (baseColor.blue * shade).coerceIn(0f, 1f),
            alpha = triAlpha
        )
        val wireCol = when {
            showWireframe -> Color(0x99FFFFFF)
            showXRayShell && viewMode == LabViewMode.MODEL && isShellPart -> Color(0x4480DEEA)
            else -> shaded
        }
        val maxZTri = max(pa.second, max(pb.second, pc.second))
        val depth = (pa.second + pb.second + pc.second) / 3f + maxZTri * 0.04f
        projectedTris.add(ProjectedTri(pa.first, pb.first, pc.first, depth, shaded, wireCol))
    }

    // Add internal twin SDS2101 servo body meshes (always crisp & opaque even in X-Ray mode!)
    if (tailMechFrame != null) {
        for (st in tailMechFrame.servoBodyTris) {
            val pa = project(st.a) ?: continue
            val pb = project(st.b) ?: continue
            val pc = project(st.c) ?: continue
            val n = (st.b - st.a).cross(st.c - st.a).normalized()
            val shade = (0.38f + 0.62f * abs(n.dot(lightDir))).coerceIn(0.32f, 1.0f)
            val sCol = Color(
                red = (0.16f * shade).coerceIn(0f, 1f),
                green = (0.24f * shade).coerceIn(0f, 1f),
                blue = (0.34f * shade).coerceIn(0f, 1f),
                alpha = 0.98f
            )
            val depth = (pa.second + pb.second + pc.second) / 3f
            projectedTris.add(ProjectedTri(pa.first, pb.first, pc.first, depth, sCol, Color(0xAA80DEEA)))
        }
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
        drawPath(path, color = pt.stroke, style = Stroke(width = if (showWireframe) 1.0f else 1.05f))
    }

    // 1a. Draw Live MC-01P90 Dual-Servo Fitting Rings, Rotating Horns, Articulated Pushrods & Carbon Torque Shafts!
    if (tailMechFrame != null) {
        for (ln in tailMechFrame.lines) {
            val pa = project(ln.a) ?: continue
            val pb = project(ln.b) ?: continue
            val (col, strokeW) = when (ln.kind) {
                0 -> Color(0xBB69F0AE) to 1.6f  // 35mm bay ring (fits cleanly)
                1 -> Color(0xEEFF5252) to 2.2f  // 35mm bay ring (CLASH!)
                2 -> Color(0xFFFF7043) to 3.4f  // L-SDS2101 rotating servo horn
                3 -> Color(0xFF69F0AE) to 3.4f  // R-SDS2101 rotating servo horn
                4 -> Color(0xFFFFEA00) to 2.6f  // Articulated pushrod linkage
                5 -> Color(0xFF00E5FF) to 3.0f  // Elevon control horn
                else -> Color(0xFFE0E0E0) to 3.2f // Carbon torque shaft
            }
            drawLine(col, pa.first, pb.first, strokeWidth = strokeW, cap = StrokeCap.Round)
            if (ln.kind == 2 || ln.kind == 3 || ln.kind == 5) {
                drawCircle(Color.White, radius = 3.0f, center = pb.first)
            }
        }
    }

    // 1b. Draw 3D Hinge Axis Line for selected moving control surface!
    if (selectedHingeM != null) {
        val hA = project(selectedHingeM.first)
        val hB = project(selectedHingeM.second)
        if (hA != null && hB != null) {
            drawLine(Color(0xFFFF4081), hA.first, hB.first, strokeWidth = 3.2f, cap = StrokeCap.Round)
            drawCircle(Color(0xFFFFEA00), radius = 4.5f, center = hA.first)
            drawCircle(Color(0xFFFFEA00), radius = 4.5f, center = hB.first)
        }
    }

    // 2. Draw CG Marker (Yellow) in MODEL mode
    if (viewMode == LabViewMode.MODEL) {
        val cgShift = ((0.25 - spec.cgMacPct / 100.0) * (spec.meanChordMm / 1000.0)).toFloat()
        val cgP = project(Vec3f(0f, refScale * 0.08f, cgShift))
        if (cgP != null) {
            drawCircle(Color(0xFFFFEA00), radius = 6.5f, center = cgP.first)
            drawCircle(Color.Black, radius = 6.5f, center = cgP.first, style = Stroke(width = 1.6f))
        }
    }

    // 3. Draw Animated 3D Airflow Streamlines & Wingtip Vortices (nose +Z -> tail -Z) in AERO mode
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

        // Trailing Wingtip Vortices off ±halfSpanM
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

internal fun resolveUriDisplayName(context: Context, uri: Uri): String {
    return runCatching {
        context.contentResolver.query(uri, null, null, null, null)?.use { c ->
            val idx = c.getColumnIndex(android.provider.OpenableColumns.DISPLAY_NAME)
            if (idx >= 0 && c.moveToFirst()) c.getString(idx) else null
        }
    }.getOrNull() ?: uri.lastPathSegment?.substringAfterLast("/") ?: "cad_file"
}
