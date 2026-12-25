package com.mc01.gcs

import com.mc01.gcs.api.AirframeSpec
import java.util.UUID
import kotlin.math.*

internal enum class ServoBayLayout(val label: String, val shortLabel: String) {
    STAGGERED("Staggered (35mm Fit)", "Staggered"),
    SIDE_BY_SIDE("Side-by-Side", "Parallel")
}

internal data class TailMechanismConfig(
    val enabled: Boolean = false,
    val bayDiameterMm: Float = 35f,
    val layout: ServoBayLayout = ServoBayLayout.STAGGERED,
    val tailPosZmm: Float = -185f,
    val tailPosYmm: Float = 0f,
    val elevonSpanMm: Float = 95f,
    val elevonChordMm: Float = 52f,
    val elevonSweepDeg: Float = 16f,
    val servoArmMm: Float = 10f,
    val controlHornMm: Float = 12f,
    val becVoltage: Float = 6.0f, // 5.0V, 6.0V (BEC), or 7.2V (Matek F405-WTE rail)
    val maxThrowDeg: Float = 26f
)

internal data class TailFitAnalysis(
    val bayClearanceMm: Double,
    val fitsInBay: Boolean,
    val mechRatio: Double,
    val maxSurfaceThrowDeg: Double,
    val requiredTorqueKgCm: Double,
    val ratedTorqueKgCm: Double,
    val torqueOk: Boolean,
    val kitWeightGrams: Int,
    val cgShiftAftMm: Double,
    val batteryMoveFwdMm: Double
)

// Deployed kinematic descriptor carried into 3D Sim so twin servos, horns & pushrods animate in flight!
internal data class SimTailMechanismRig(
    val config: TailMechanismConfig,
    val centerOffsetMm: Vec3f, // assembly center subtracted before converting mm -> meters
    val sledId: String? = null
)

internal data class TailLinkageLine(
    val a: Vec3f,
    val b: Vec3f,
    val kind: Int // 0 = bay ring (fit), 1 = bay ring (clash), 2 = servo horn L, 3 = servo horn R, 4 = pushrod, 5 = control horn, 6 = carbon torque shaft
)

internal data class TailMechanismFrame(
    val servoBodyTris: List<MeshTri>, // Dark metallic SDS2101 servo housings (meters)
    val lines: List<TailLinkageLine>  // Bay rings, rotating horns, articulated pushrods & torque tubes (meters)
)

internal const val MC01_SLED_NAME = "MC01P90_Servo_Sled"
internal const val MC01_ELEVON_L_NAME = "MC01P90_Elevon_L"
internal const val MC01_ELEVON_R_NAME = "MC01P90_Elevon_R"

// SDS2101 micro metal-gear servo physical dimensions (mm)
private const val SDS_LEN_MM = 23.0f
private const val SDS_WID_MM = 12.0f
private const val SDS_HGT_MM = 24.0f

internal fun computeTailFitAnalysis(
    cfg: TailMechanismConfig,
    spec: AirframeSpec,
    cruiseSpeedMs: Double
): TailFitAnalysis {
    val bayR = cfg.bayDiameterMm * 0.5
    val innerR = (bayR - 1.2).coerceAtLeast(6.0) // 1.2 mm fuselage skin thickness

    val cornerR = when (cfg.layout) {
        ServoBayLayout.STAGGERED -> {
            // Staggered fore-aft: servo center shifted +/- 3.0 mm in X -> clears a 35 mm circular bay!
            hypot(3.0 + SDS_WID_MM * 0.5, SDS_HGT_MM * 0.5)
        }
        ServoBayLayout.SIDE_BY_SIDE -> {
            // Side-by-side with 2.0 mm center divider -> requires ~38 mm+ bay
            hypot(7.0 + SDS_WID_MM * 0.5, SDS_HGT_MM * 0.5)
        }
    }
    val clearanceMm = innerR - cornerR
    val fits = clearanceMm >= 0.0

    val ratio = (cfg.servoArmMm / cfg.controlHornMm.coerceAtLeast(4f)).toDouble()
    val maxThrowAt45 = Math.toDegrees(atan(tan(Math.toRadians(45.0)) * ratio)).coerceIn(8.0, 55.0)

    // Aerodynamic hinge moment per taileron at cruise speed (all-moving taileron pivoted near 25% MAC, residual CP offset ~ 12% chord)
    val rho = 1.225
    val v = cruiseSpeedMs.coerceIn(10.0, 55.0)
    val sElevonM2 = (cfg.elevonSpanMm / 1000.0) * (cfg.elevonChordMm / 1000.0)
    val cElevonM = cfg.elevonChordMm / 1000.0
    val deflRad = Math.toRadians(cfg.maxThrowDeg.toDouble())
    // Peak maneuvering force on one taileron + linkage ratio + 1.5x safety margin
    val clTail = (2.8 * deflRad).coerceIn(0.2, 1.35)
    val forceN = 0.5 * rho * v * v * sElevonM2 * clTail
    val hingeMomentNm = forceN * (cElevonM * 0.14)
    val servoTorqueNm = hingeMomentNm * ratio * 1.5
    val reqTorqueKgCm = (servoTorqueNm / 0.0980665).coerceAtLeast(0.15)

    // SDS2101 torque scales with BEC rail voltage (5.0V ~ 1.9, 6.0V ~ 2.4, 7.2V ~ 2.8 kg·cm)
    val ratedTorqueKgCm = when {
        cfg.becVoltage >= 7.0f -> 2.8
        cfg.becVoltage >= 5.8f -> 2.4
        else -> 1.9
    }

    // Mass budget: 2x SDS2101 (26g) + printed sled (9g) + carbon shafts/horns/pushrods (7g) = 42g
    val kitWeightG = 42
    val totalWeightG = (spec.weightGrams + kitWeightG).coerceAtLeast(100)
    val leverArmMm = abs(cfg.tailPosZmm).toDouble().coerceAtLeast(60.0)
    val cgShiftAftMm = (kitWeightG.toDouble() * leverArmMm) / totalWeightG.toDouble()
    // How far forward to shift a typical 300g flight battery to zero out the aft CG shift
    val battMoveFwdMm = (kitWeightG.toDouble() * leverArmMm) / 300.0

    return TailFitAnalysis(
        bayClearanceMm = clearanceMm,
        fitsInBay = fits,
        mechRatio = ratio,
        maxSurfaceThrowDeg = maxThrowAt45,
        requiredTorqueKgCm = reqTorqueKgCm,
        ratedTorqueKgCm = ratedTorqueKgCm,
        torqueOk = reqTorqueKgCm <= ratedTorqueKgCm,
        kitWeightGrams = kitWeightG,
        cgShiftAftMm = cgShiftAftMm,
        batteryMoveFwdMm = battMoveFwdMm
    )
}

// ======================= WATERTIGHT SOLID PRIMITIVES (MM) =======================

private fun appendBoxTris(out: MutableList<MeshTri>, cx: Float, cy: Float, cz: Float, sx: Float, sy: Float, sz: Float, tag: Int) {
    val hx = sx * 0.5f; val hy = sy * 0.5f; val hz = sz * 0.5f
    val v = arrayOf(
        Vec3f(cx - hx, cy - hy, cz - hz), // 0
        Vec3f(cx + hx, cy - hy, cz - hz), // 1
        Vec3f(cx + hx, cy + hy, cz - hz), // 2
        Vec3f(cx - hx, cy + hy, cz - hz), // 3
        Vec3f(cx - hx, cy - hy, cz + hz), // 4
        Vec3f(cx + hx, cy - hy, cz + hz), // 5
        Vec3f(cx + hx, cy + hy, cz + hz), // 6
        Vec3f(cx - hx, cy + hy, cz + hz)  // 7
    )
    val idx = intArrayOf(
        0, 2, 1, 0, 3, 2, // -Z
        4, 5, 6, 4, 6, 7, // +Z
        0, 1, 5, 0, 5, 4, // -Y
        3, 7, 6, 3, 6, 2, // +Y
        0, 4, 7, 0, 7, 3, // -X
        1, 2, 6, 1, 6, 5  // +X
    )
    var k = 0
    while (k < idx.size) {
        out.add(MeshTri(v[idx[k]], v[idx[k + 1]], v[idx[k + 2]], tag))
        k += 3
    }
}

private fun appendBulkheadRingTris(
    out: MutableList<MeshTri>,
    cx: Float,
    cy: Float,
    cz: Float,
    rOuter: Float,
    rInner: Float,
    lenZ: Float,
    segs: Int,
    tag: Int
) {
    val hz = lenZ * 0.5f
    for (i in 0 until segs) {
        val a0 = (2.0 * PI * i / segs).toFloat()
        val a1 = (2.0 * PI * ((i + 1) % segs) / segs).toFloat()
        val c0 = cos(a0); val s0 = sin(a0)
        val c1 = cos(a1); val s1 = sin(a1)

        val fo0 = Vec3f(cx + rOuter * c0, cy + rOuter * s0, cz + hz)
        val fo1 = Vec3f(cx + rOuter * c1, cy + rOuter * s1, cz + hz)
        val bo0 = Vec3f(cx + rOuter * c0, cy + rOuter * s0, cz - hz)
        val bo1 = Vec3f(cx + rOuter * c1, cy + rOuter * s1, cz - hz)

        val fi0 = Vec3f(cx + rInner * c0, cy + rInner * s0, cz + hz)
        val fi1 = Vec3f(cx + rInner * c1, cy + rInner * s1, cz + hz)
        val bi0 = Vec3f(cx + rInner * c0, cy + rInner * s0, cz - hz)
        val bi1 = Vec3f(cx + rInner * c1, cy + rInner * s1, cz - hz)

        out.add(MeshTri(bo0, bo1, fo1, tag)); out.add(MeshTri(bo0, fo1, fo0, tag))
        out.add(MeshTri(bi0, fi1, bi1, tag)); out.add(MeshTri(bi0, fi0, fi1, tag))
        out.add(MeshTri(fi0, fo0, fo1, tag)); out.add(MeshTri(fi0, fo1, fi1, tag))
        out.add(MeshTri(bi0, bo1, bo0, tag)); out.add(MeshTri(bi0, bi1, bo1, tag))
    }
}

private fun trisToFloatArray(tris: List<MeshTri>): FloatArray {
    val arr = FloatArray(tris.size * 9)
    var i = 0
    for (t in tris) {
        arr[i++] = t.a.x; arr[i++] = t.a.y; arr[i++] = t.a.z
        arr[i++] = t.b.x; arr[i++] = t.b.y; arr[i++] = t.b.z
        arr[i++] = t.c.x; arr[i++] = t.c.y; arr[i++] = t.c.z
    }
    return arr
}

// ======================= PRINTABLE MC-01P90 SLED + ELEVON PARTS =======================

internal fun buildMc01P90SledPart(cfg: TailMechanismConfig, existingId: String? = null): AssemblyPart {
    val sledTris = ArrayList<MeshTri>(420)
    val rOut = (cfg.bayDiameterMm * 0.5f - 1.0f).coerceAtLeast(10f)
    val rIn = (rOut - 2.6f).coerceAtLeast(6f)
    val sledLenZ = if (cfg.layout == ServoBayLayout.STAGGERED) 72f else 54f
    val halfL = sledLenZ * 0.5f

    // Front & Rear circular 35mm bay bulkhead rings
    appendBulkheadRingTris(sledTris, 0f, 0f, halfL - 2.5f, rOut, rIn, 4.5f, segs = 16, tag = 2)
    appendBulkheadRingTris(sledTris, 0f, 0f, -halfL + 2.5f, rOut, rIn, 4.5f, segs = 16, tag = 2)

    // Bottom structural tray + side stiffening rails
    val trayW = (rOut * 1.45f).coerceAtLeast(16f)
    appendBoxTris(sledTris, 0f, -rIn * 0.72f, 0f, trayW, 2.4f, sledLenZ - 2f, tag = 2)
    appendBoxTris(sledTris, -rIn * 0.78f, 0f, 0f, 2.2f, 6.0f, sledLenZ - 2f, tag = 2)
    appendBoxTris(sledTris, rIn * 0.78f, 0f, 0f, 2.2f, 6.0f, sledLenZ - 2f, tag = 2)

    // Dual SDS2101 servo mounting saddles (front/rear ears)
    val (lCx, lCz, rCx, rCz) = servoOffsetsLocalMm(cfg)
    for ((sx, sz) in listOf(Pair(lCx, lCz), Pair(rCx, rCz))) {
        appendBoxTris(sledTris, sx, -4f, sz + SDS_LEN_MM * 0.5f + 2.2f, SDS_WID_MM + 3.2f, 8f, 3.6f, tag = 2)
        appendBoxTris(sledTris, sx, -4f, sz - SDS_LEN_MM * 0.5f - 2.2f, SDS_WID_MM + 3.2f, 8f, 3.6f, tag = 2)
    }

    // Rear torque-tube bearing bridge (supports 4mm left/right carbon pivot rods)
    val shaftZ = -halfL - 10f
    appendBoxTris(sledTris, 0f, 0f, shaftZ, rOut * 1.92f, 8.5f, 9.0f, tag = 2)
    // Connecting booms from rear bulkhead to torque-tube bearing bridge
    appendBoxTris(sledTris, -rIn * 0.65f, 0f, -halfL - 4f, 3.0f, 7.0f, 14f, tag = 2)
    appendBoxTris(sledTris, rIn * 0.65f, 0f, -halfL - 4f, 3.0f, 7.0f, 14f, tag = 2)

    val rawFloats = trisToFloatArray(sledTris)
    return AssemblyPart(
        id = existingId ?: UUID.randomUUID().toString(),
        name = MC01_SLED_NAME,
        rawMmFloats = rawFloats,
        displayTris = sledTris,
        basePosMm = Vec3f(0f, cfg.tailPosYmm, cfg.tailPosZmm),
        role = ControlSurfaceRole.FIXED,
        partTag = 2
    )
}

internal fun buildMc01P90ElevonParts(
    cfg: TailMechanismConfig,
    existingLeftId: String? = null,
    existingRightId: String? = null
): Pair<AssemblyPart, AssemblyPart> {
    val sledHalfL = if (cfg.layout == ServoBayLayout.STAGGERED) 36f else 27f
    val hingeZ = cfg.tailPosZmm - sledHalfL - 10f
    // Root sits just outside the 35mm bay wall (+1.8mm clearance)
    val rootX = cfg.bayDiameterMm * 0.5f + 1.8f
    val centerX = rootX + cfg.elevonSpanMm * 0.5f
    // All-moving taileron pivots at ~28% chord from leading edge -> center of chord sits slightly aft of hingeZ
    val centerZ = hingeZ - cfg.elevonChordMm * 0.22f
    val thickMm = (cfg.elevonChordMm * 0.13f).coerceIn(5.5f, 16f)

    val leftSpec = ProceduralControlSpec(
        spanMm = cfg.elevonSpanMm,
        chordMm = cfg.elevonChordMm,
        thicknessMm = thickMm,
        sweepDeg = cfg.elevonSweepDeg,
        sideSign = -1,
        isVertical = false
    )
    val rightSpec = leftSpec.copy(sideSign = 1)

    val (lFloats, lTris) = buildProceduralControlSurfaceMesh(leftSpec, partTag = 3)
    val (rFloats, rTris) = buildProceduralControlSurfaceMesh(rightSpec, partTag = 3)

    val leftPart = AssemblyPart(
        id = existingLeftId ?: UUID.randomUUID().toString(),
        name = MC01_ELEVON_L_NAME,
        rawMmFloats = lFloats,
        displayTris = lTris,
        basePosMm = Vec3f(-centerX, cfg.tailPosYmm, centerZ),
        role = ControlSurfaceRole.LEFT_ELEVON,
        hingeOffsetPct = 24f, // Pivot axis at ~24% chord (all-moving taileron balance point!)
        maxDeflectDeg = cfg.maxThrowDeg,
        proceduralSpec = leftSpec,
        partTag = 3
    )
    val rightPart = AssemblyPart(
        id = existingRightId ?: UUID.randomUUID().toString(),
        name = MC01_ELEVON_R_NAME,
        rawMmFloats = rFloats,
        displayTris = rTris,
        basePosMm = Vec3f(centerX, cfg.tailPosYmm, centerZ),
        role = ControlSurfaceRole.RIGHT_ELEVON,
        hingeOffsetPct = 24f,
        maxDeflectDeg = cfg.maxThrowDeg,
        proceduralSpec = rightSpec,
        partTag = 3
    )
    return Pair(leftPart, rightPart)
}

internal fun installOrUpdateMc01P90Kit(
    existingParts: List<AssemblyPart>,
    cfg: TailMechanismConfig
): Pair<List<AssemblyPart>, String> {
    val oldSled = existingParts.firstOrNull { it.name == MC01_SLED_NAME }
    val oldLeft = existingParts.firstOrNull { it.name == MC01_ELEVON_L_NAME }
    val oldRight = existingParts.firstOrNull { it.name == MC01_ELEVON_R_NAME }

    val newSled = buildMc01P90SledPart(cfg, existingId = oldSled?.id)
    val (newLeft, newRight) = buildMc01P90ElevonParts(cfg, existingLeftId = oldLeft?.id, existingRightId = oldRight?.id)

    val cleaned = existingParts.filterNot {
        it.name == MC01_SLED_NAME || it.name == MC01_ELEVON_L_NAME || it.name == MC01_ELEVON_R_NAME
    }
    return Pair(cleaned + listOf(newSled, newLeft, newRight), newSled.id)
}

internal fun removeMc01P90Kit(existingParts: List<AssemblyPart>): List<AssemblyPart> {
    return existingParts.filterNot {
        it.name == MC01_SLED_NAME || it.name == MC01_ELEVON_L_NAME || it.name == MC01_ELEVON_R_NAME
    }
}

private data class QuadFloat(val a: Float, val b: Float, val c: Float, val d: Float)

private fun servoOffsetsLocalMm(cfg: TailMechanismConfig): QuadFloat {
    return when (cfg.layout) {
        ServoBayLayout.STAGGERED -> {
            // Left servo slightly forward (+14mm Z, -3.0mm X), Right servo slightly aft (-14mm Z, +3.0mm X)
            QuadFloat(-3.0f, 14.0f, 3.0f, -14.0f)
        }
        ServoBayLayout.SIDE_BY_SIDE -> {
            // Left & Right side-by-side at +/- 7.0mm X, same Z = 0
            QuadFloat(-7.0f, 0.0f, 7.0f, 0.0f)
        }
    }
}

// ======================= LIVE KINEMATIC 3D MECHANISM FRAME (LAB & 3D SIM) =======================

internal fun buildTailMechanismFrame(
    cfg: TailMechanismConfig,
    centerOffsetMm: Vec3f,
    leftCmdNorm: Float,   // -1..+1 (CH2 L-Elevon)
    rightCmdNorm: Float,  // -1..+1 (CH3 R-Elevon)
    fitsInBay: Boolean = true,
    sledOverridePosMm: Vec3f? = null
): TailMechanismFrame {
    val originMm = sledOverridePosMm ?: Vec3f(0f, cfg.tailPosYmm, cfg.tailPosZmm)
    val sledHalfL = if (cfg.layout == ServoBayLayout.STAGGERED) 36f else 27f
    val bayR = cfg.bayDiameterMm * 0.5f

    fun toM(pMm: Vec3f): Vec3f = (pMm - centerOffsetMm) * 0.001f

    val servoTris = ArrayList<MeshTri>(48)
    val lines = ArrayList<TailLinkageLine>(64)

    // 1. 35mm Fuselage Bay Clearance Rings (Front & Rear)
    val ringKind = if (fitsInBay) 0 else 1
    val segs = 20
    for (zOff in listOf(sledHalfL - 2f, -sledHalfL + 2f)) {
        for (i in 0 until segs) {
            val a0 = (2.0 * PI * i / segs).toFloat()
            val a1 = (2.0 * PI * ((i + 1) % segs) / segs).toFloat()
            val p0 = originMm + Vec3f(cos(a0) * bayR, sin(a0) * bayR, zOff)
            val p1 = originMm + Vec3f(cos(a1) * bayR, sin(a1) * bayR, zOff)
            lines.add(TailLinkageLine(toM(p0), toM(p1), ringKind))
        }
    }

    // 2. Twin SDS2101 Servo Bodies + Rotating Output Horns + Articulated Pushrods + Control Horns + Carbon Torque Shafts
    val (lCx, lCz, rCx, rCz) = servoOffsetsLocalMm(cfg)
    val shaftZ = originMm.z - sledHalfL - 10f
    val ratio = (cfg.servoArmMm / cfg.controlHornMm.coerceAtLeast(4f)).coerceIn(0.35f, 2.0f)
    val maxSurfRad = Math.toRadians(cfg.maxThrowDeg.toDouble()).toFloat()

    val sides = listOf(
        Triple(-1f, Pair(lCx, lCz), leftCmdNorm.coerceIn(-1f, 1f)),
        Triple(1f, Pair(rCx, rCz), rightCmdNorm.coerceIn(-1f, 1f))
    )

    for ((sideSign, posXZ, cmdNorm) in sides) {
        val sx = originMm.x + posXZ.first
        val sy = originMm.y
        val sz = originMm.z + posXZ.second

        // Solid SDS2101 Servo Body (tag 6 = dark metallic servo case)
        val localBox = ArrayList<MeshTri>(12)
        appendBoxTris(localBox, sx, sy, sz, SDS_WID_MM, SDS_HGT_MM, SDS_LEN_MM, tag = 6)
        for (t in localBox) {
            servoTris.add(MeshTri(toM(t.a), toM(t.b), toM(t.c), 6))
        }

        // Servo Output Spline sits near the top (+Y) of the SDS2101 case, protruding outward along sideSign * X
        val splinePosMm = Vec3f(sx + sideSign * (SDS_WID_MM * 0.5f + 1.4f), sy + SDS_HGT_MM * 0.30f, sz + SDS_LEN_MM * 0.22f)
        val surfDeflRad = cmdNorm * maxSurfRad
        // Servo horn rotates around X axis so positive deflection drives pushrod aft/forward to pitch trailing edge down
        val servoAngleRad = (surfDeflRad / ratio).coerceIn(-0.95f, 0.95f)
        val hornTipMm = splinePosMm + Vec3f(0f, cos(servoAngleRad) * cfg.servoArmMm, sin(servoAngleRad) * cfg.servoArmMm)

        val hornKind = if (sideSign < 0f) 2 else 3
        lines.add(TailLinkageLine(toM(splinePosMm), toM(hornTipMm), hornKind))

        // Carbon Torque Shaft running from center bearing out into the elevon root
        val shaftInnerMm = Vec3f(originMm.x + sideSign * 2.5f, originMm.y, shaftZ)
        val shaftOuterMm = Vec3f(originMm.x + sideSign * (bayR + cfg.elevonSpanMm * 0.38f), originMm.y, shaftZ)
        lines.add(TailLinkageLine(toM(shaftInnerMm), toM(shaftOuterMm), 6))

        // Control Horn mounted on the torque shaft inside/at bay wall -> rotates by exact surfDeflRad!
        val ctrlPivotMm = Vec3f(splinePosMm.x, originMm.y, shaftZ)
        val ctrlTipMm = ctrlPivotMm + Vec3f(0f, cos(surfDeflRad) * cfg.controlHornMm, sin(surfDeflRad) * cfg.controlHornMm)
        lines.add(TailLinkageLine(toM(ctrlPivotMm), toM(ctrlTipMm), 5))

        // Articulated Pushrod linking Servo Horn Tip <-> Elevon Control Horn Tip!
        lines.add(TailLinkageLine(toM(hornTipMm), toM(ctrlTipMm), 4))
    }

    return TailMechanismFrame(servoBodyTris = servoTris, lines = lines)
}
