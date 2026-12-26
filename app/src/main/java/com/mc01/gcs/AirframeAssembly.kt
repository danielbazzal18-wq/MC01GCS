package com.mc01.gcs

import android.content.Context
import android.net.Uri
import com.mc01.gcs.api.AirframeSpec
import java.io.BufferedInputStream
import java.io.BufferedOutputStream
import java.io.BufferedReader
import java.io.InputStreamReader
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.nio.charset.Charset
import java.util.UUID
import kotlin.math.*

internal enum class ControlSurfaceRole(
    val label: String,
    val shortLabel: String,
    val isMoving: Boolean,
    val isFlap: Boolean,
    val isProp: Boolean
) {
    FIXED("Fixed Part", "FIXED", false, false, false),
    LEFT_ELEVON("L-Elevon (CH2)", "L-ELV", true, false, false),
    RIGHT_ELEVON("R-Elevon (CH3)", "R-ELV", true, false, false),
    LEFT_AILERON("L-Aileron (CH2)", "L-AIL", true, false, false),
    RIGHT_AILERON("R-Aileron (CH2 Inv)", "R-AIL", true, false, false),
    ELEVATOR("Elevator (CH3)", "ELEV", true, false, false),
    RUDDER("Rudder (CH4)", "RUD", true, false, false),
    LEFT_FLAP("L-Flap (Flaps)", "L-FLP", true, true, false),
    RIGHT_FLAP("R-Flap (Flaps)", "R-FLP", true, true, false),
    PROPELLER("Propeller (THR)", "PROP", true, false, true);

    fun mirrored(): ControlSurfaceRole = when (this) {
        LEFT_ELEVON -> RIGHT_ELEVON
        RIGHT_ELEVON -> LEFT_ELEVON
        LEFT_AILERON -> RIGHT_AILERON
        RIGHT_AILERON -> LEFT_AILERON
        LEFT_FLAP -> RIGHT_FLAP
        RIGHT_FLAP -> LEFT_FLAP
        else -> this
    }
}

internal data class ProceduralControlSpec(
    val spanMm: Float,
    val chordMm: Float,
    val thicknessMm: Float,
    val sweepDeg: Float,
    val sideSign: Int, // -1 left, +1 right, 0 center
    val isVertical: Boolean = false
)

internal data class AssemblyAlignment(
    val spanAxis: Int,
    val upAxis: Int,
    val lenAxis: Int,
    val upSign: Float,
    val lenSign: Float,
    val centerRaw: Vec3f,
    val unitToMm: Float
)

internal data class AssemblyPart(
    val id: String,
    val name: String,
    val rawMmFloats: FloatArray, // Full-res local vertices in mm centered at part's own origin (for crisp STL export!)
    val displayTris: List<MeshTri>, // Watertight decimated local tris in mm (for smooth 60 FPS editing)
    val basePosMm: Vec3f,
    val posXmm: Float = basePosMm.x,
    val posYmm: Float = basePosMm.y,
    val posZmm: Float = basePosMm.z,
    val rotXDeg: Float = 0f, // Pitch
    val rotYDeg: Float = 0f, // Yaw
    val rotZDeg: Float = 0f, // Roll
    val scaleX: Float = 1f,
    val scaleY: Float = 1f,
    val scaleZ: Float = 1f,
    val role: ControlSurfaceRole = ControlSurfaceRole.FIXED,
    val hingeOffsetPct: Float = 0f, // -40..+40% shift along chord from leading edge
    val maxDeflectDeg: Float = 25f,
    val invertDeflect: Boolean = false,
    val visible: Boolean = true,
    val proceduralSpec: ProceduralControlSpec? = null,
    val partTag: Int = 0, // 0=wing, 1=fuselage, 2=tail, 3=moving control
    val revision: Int = 1
) {
    val rawTriCount: Int get() = rawMmFloats.size / 9
}

internal data class SimMovingSurface(
    val name: String,
    val role: ControlSurfaceRole,
    val tris: List<MeshTri>, // Aircraft-space meters
    val hingePivot: Vec3f,   // Aircraft-space meters
    val hingeAxis: Vec3f,    // Unit axis vector in aircraft space
    val maxDeflectRad: Float,
    val invertDeflect: Boolean
)

internal data class PartHingeLine(
    val pivotMm: Vec3f,
    val axisUnit: Vec3f,
    val startMm: Vec3f,
    val endMm: Vec3f
)

internal data class AssembledPreviewResult(
    val mesh: AirframeMesh3D,
    val selectedHingeM: Pair<Vec3f, Vec3f>?,
    val centerMm: Vec3f,
    val flapAreaM2: Double,
    val movingCount: Int
)

internal fun rotateAroundAxis(p: Vec3f, pivot: Vec3f, axis: Vec3f, angleRad: Float): Vec3f {
    if (abs(angleRad) < 1e-5f) return p
    val u = axis.normalized()
    val r = p - pivot
    val c = cos(angleRad)
    val s = sin(angleRad)
    val dot = u.dot(r)
    val cr = u.cross(r)
    return pivot + Vec3f(
        r.x * c + cr.x * s + u.x * dot * (1f - c),
        r.y * c + cr.y * s + u.y * dot * (1f - c),
        r.z * c + cr.z * s + u.z * dot * (1f - c)
    )
}

internal fun transformPartPointMm(v: Vec3f, part: AssemblyPart): Vec3f {
    var x = v.x * part.scaleX
    var y = v.y * part.scaleY
    var z = v.z * part.scaleZ

    if (abs(part.rotXDeg) > 1e-3f) {
        val r = Math.toRadians(part.rotXDeg.toDouble()).toFloat()
        val c = cos(r); val s = sin(r)
        val ny = y * c - z * s
        val nz = y * s + z * c
        y = ny; z = nz
    }
    if (abs(part.rotYDeg) > 1e-3f) {
        val r = Math.toRadians(part.rotYDeg.toDouble()).toFloat()
        val c = cos(r); val s = sin(r)
        val nx = x * c + z * s
        val nz = -x * s + z * c
        x = nx; z = nz
    }
    if (abs(part.rotZDeg) > 1e-3f) {
        val r = Math.toRadians(part.rotZDeg.toDouble()).toFloat()
        val c = cos(r); val s = sin(r)
        val nx = x * c - y * s
        val ny = x * s + y * c
        x = nx; y = ny
    }

    return Vec3f(x + part.posXmm, y + part.posYmm, z + part.posZmm)
}

internal fun computePartHingeMm(part: AssemblyPart): PartHingeLine {
    // Find bounding extents in transformed assembly mm
    var minX = Float.MAX_VALUE; var maxX = -Float.MAX_VALUE
    var minY = Float.MAX_VALUE; var maxY = -Float.MAX_VALUE
    var minZ = Float.MAX_VALUE; var maxZ = -Float.MAX_VALUE

    // Track leading-edge Z at left & right ends so swept wings get an accurately swept hinge line!
    var leftEdgeZ = -Float.MAX_VALUE; var leftEdgeY = 0f
    var rightEdgeZ = -Float.MAX_VALUE; var rightEdgeY = 0f

    val pts = ArrayList<Vec3f>(part.displayTris.size * 3)
    for (t in part.displayTris) {
        val a = transformPartPointMm(t.a, part)
        val b = transformPartPointMm(t.b, part)
        val c = transformPartPointMm(t.c, part)
        pts.add(a); pts.add(b); pts.add(c)
        for (p in listOf(a, b, c)) {
            if (p.x < minX) minX = p.x; if (p.x > maxX) maxX = p.x
            if (p.y < minY) minY = p.y; if (p.y > maxY) maxY = p.y
            if (p.z < minZ) minZ = p.z; if (p.z > maxZ) maxZ = p.z
        }
    }
    if (pts.isEmpty()) {
        val c = Vec3f(part.posXmm, part.posYmm, part.posZmm)
        return PartHingeLine(c, Vec3f(-1f, 0f, 0f), c - Vec3f(25f, 0f, 0f), c + Vec3f(25f, 0f, 0f))
    }

    val cx = (minX + maxX) * 0.5f
    val cy = (minY + maxY) * 0.5f
    val cz = (minZ + maxZ) * 0.5f
    val spanX = (maxX - minX).coerceAtLeast(1f)
    val spanY = (maxY - minY).coerceAtLeast(1f)
    val spanZ = (maxZ - minZ).coerceAtLeast(1f)
    val offsetZ = (part.hingeOffsetPct / 100f) * spanZ

    if (part.role == ControlSurfaceRole.PROPELLER) {
        val pivot = Vec3f(cx, cy, cz)
        return PartHingeLine(pivot, Vec3f(0f, 0f, 1f), pivot - Vec3f(0f, 0f, 18f), pivot + Vec3f(0f, 0f, 18f))
    }

    if (part.role == ControlSurfaceRole.RUDDER) {
        // Vertical hinge along leading edge (+Z)
        val hz = maxZ - spanZ * 0.08f - offsetZ
        val start = Vec3f(cx, minY, hz)
        val end = Vec3f(cx, maxY, hz)
        return PartHingeLine(Vec3f(cx, cy, hz), Vec3f(0f, 1f, 0f), start, end)
    }

    // Horizontal / swept hinge along the leading edge (+Z) from minX to maxX
    val leftBand = minX + spanX * 0.22f
    val rightBand = maxX - spanX * 0.22f
    for (p in pts) {
        if (p.x <= leftBand && p.z > leftEdgeZ) {
            leftEdgeZ = p.z; leftEdgeY = p.y
        }
        if (p.x >= rightBand && p.z > rightEdgeZ) {
            rightEdgeZ = p.z; rightEdgeY = p.y
        }
    }
    if (leftEdgeZ < minZ) { leftEdgeZ = maxZ; leftEdgeY = cy }
    if (rightEdgeZ < minZ) { rightEdgeZ = maxZ; rightEdgeY = cy }

    val pLeft = Vec3f(minX, leftEdgeY, leftEdgeZ - offsetZ)
    val pRight = Vec3f(maxX, rightEdgeY, rightEdgeZ - offsetZ)
    val pivot = (pLeft + pRight) * 0.5f
    // Use (-X) oriented axis so positive deflection angle pushes trailing edge (-Z) DOWN (-Y)!
    val rawAxis = (pLeft - pRight)
    val axis = if (rawAxis.length() > 1e-3f) rawAxis.normalized() else Vec3f(-1f, 0f, 0f)
    return PartHingeLine(pivot, axis, pLeft, pRight)
}

internal fun guessPartRole(name: String, centerXmm: Float): ControlSurfaceRole {
    val l = name.lowercase()
    val isLeft = l.contains("left") || l.contains("_l.") || l.contains("-l.") || l.contains("_l_") || l.endsWith("_l") || centerXmm < -18f
    val isRight = l.contains("right") || l.contains("_r.") || l.contains("-r.") || l.contains("_r_") || l.endsWith("_r") || centerXmm > 18f
    return when {
        l.contains("prop") || l.contains("spinner") || l.contains("blade") -> ControlSurfaceRole.PROPELLER
        l.contains("elevon") -> if (isLeft && !l.contains("right")) ControlSurfaceRole.LEFT_ELEVON else ControlSurfaceRole.RIGHT_ELEVON
        l.contains("aileron") || l.contains("ail_") -> if (isLeft && !l.contains("right")) ControlSurfaceRole.LEFT_AILERON else ControlSurfaceRole.RIGHT_AILERON
        l.contains("flap") -> if (isLeft && !l.contains("right")) ControlSurfaceRole.LEFT_FLAP else ControlSurfaceRole.RIGHT_FLAP
        l.contains("rudder") -> ControlSurfaceRole.RUDDER
        l.contains("elevator") -> ControlSurfaceRole.ELEVATOR
        else -> {
            if (isLeft || isRight) ControlSurfaceRole.FIXED else ControlSurfaceRole.FIXED
        }
    }
}

private fun guessPartTag(name: String, role: ControlSurfaceRole, centerXmm: Float, centerZmm: Float, lenMm: Float): Int {
    if (role.isMoving) return 3
    val l = name.lowercase()
    return when {
        l.contains("fuse") || l.contains("body") || l.contains("nose") || l.contains("pod") || l.contains("canopy") -> 1
        l.contains("tail") || l.contains("fin") || l.contains("stab") || centerZmm < -lenMm * 0.28f -> 2
        abs(centerXmm) < 28f && !l.contains("wing") -> 1
        else -> 0
    }
}

internal data class ImportAssemblyOutcome(
    val parts: List<AssemblyPart>,
    val alignment: AssemblyAlignment?,
    val errorReason: String? = null
)

private class PrimitiveFloatBuffer(initialCapacity: Int = 4096) {
    var data: FloatArray = FloatArray(initialCapacity.coerceAtLeast(64))
        private set
    var size: Int = 0
        private set

    fun add(v: Float) {
        if (size >= data.size) {
            val nextCap = (data.size.toLong() * 2L).coerceAtMost(Int.MAX_VALUE.toLong()).toInt()
            data = data.copyOf(nextCap)
        }
        data[size++] = v
    }

    fun addTri(ax: Float, ay: Float, az: Float, bx: Float, by: Float, bz: Float, cx: Float, cy: Float, cz: Float) {
        val need = size + 9
        if (need > data.size) {
            var nextCap = data.size
            while (nextCap < need) nextCap *= 2
            data = data.copyOf(nextCap)
        }
        val d = data
        var s = size
        d[s++] = ax; d[s++] = ay; d[s++] = az
        d[s++] = bx; d[s++] = by; d[s++] = bz
        d[s++] = cx; d[s++] = cy; d[s++] = cz
        size = s
    }

    fun toTrimmedArray(): FloatArray = if (size == data.size) data else data.copyOf(size)
}

private fun detectTextCharset(head: ByteArray, len: Int): Pair<Charset, Int> {
    if (len >= 3 && (head[0].toInt() and 0xFF) == 0xEF && (head[1].toInt() and 0xFF) == 0xBB && (head[2].toInt() and 0xFF) == 0xBF) {
        return Pair(Charsets.UTF_8, 3)
    }
    if (len >= 2 && (head[0].toInt() and 0xFF) == 0xFF && (head[1].toInt() and 0xFF) == 0xFE) {
        return Pair(Charsets.UTF_16LE, 2)
    }
    if (len >= 2 && (head[0].toInt() and 0xFF) == 0xFE && (head[1].toInt() and 0xFF) == 0xFF) {
        return Pair(Charsets.UTF_16BE, 2)
    }
    // Check UTF-16 without BOM (lots of 0x00 bytes on alternating positions)
    if (len >= 32) {
        var zeroEven = 0; var zeroOdd = 0
        val n = min(len, 256)
        var i = 0
        while (i + 1 < n) {
            if (head[i].toInt() == 0) zeroEven++
            if (head[i + 1].toInt() == 0) zeroOdd++
            i += 2
        }
        if (zeroOdd > n / 4 && zeroEven < n / 16) return Pair(Charsets.UTF_16LE, 0)
        if (zeroEven > n / 4 && zeroOdd < n / 16) return Pair(Charsets.UTF_16BE, 0)
    }
    return Pair(Charsets.UTF_8, 0)
}

private fun looksLikeObjText(sample: String): Boolean {
    var vHits = 0
    var fHits = 0
    var headerHits = 0
    for (rawLine in sample.lineSequence()) {
        val t = rawLine.trimStart()
        if (t.isEmpty()) continue
        if (t.startsWith("mtllib", ignoreCase = true) || t.startsWith("usemtl", ignoreCase = true) || t.startsWith("# Blender") || t.startsWith("# Wavefront")) {
            headerHits++
        }
        if (t.length >= 2) {
            val c0 = t[0]
            val c1 = t[1]
            if ((c0 == 'v' || c0 == 'V') && (c1 == ' ' || c1 == '	')) vHits++
            else if ((c0 == 'f' || c0 == 'F') && (c1 == ' ' || c1 == '	')) fHits++
        }
        if (vHits >= 3 || (vHits >= 1 && fHits >= 1) || headerHits >= 1) return true
    }
    return false
}

private fun looksLikeAsciiStlText(sample: String): Boolean {
    val lower = sample.lowercase()
    return lower.contains("facet normal") || (lower.contains("solid") && lower.contains("vertex "))
}

private fun splitWhitespaceTokens(line: String, startIdx: Int, out: MutableList<String>) {
    out.clear()
    val n = line.length
    var i = startIdx
    while (i < n) {
        while (i < n && line[i] <= ' ') i++
        if (i >= n || line[i] == '#') break
        val tokStart = i
        while (i < n && line[i] > ' ' && line[i] != '#') i++
        out.add(line.substring(tokStart, i))
    }
}

private fun parseObjVertexIndex(tok: String, vertsSeenSoFar: Int, totalVerts: Int): Int {
    val slash = tok.indexOf('/')
    val numStr = if (slash >= 0) tok.substring(0, slash) else tok
    val rawIdx = numStr.toIntOrNull() ?: return -1
    val resolved = if (rawIdx < 0) vertsSeenSoFar + rawIdx else rawIdx - 1
    return if (resolved in 0 until totalVerts) resolved else -1
}

private fun isGenericObjGroupName(name: String): Boolean {
    val l = name.lowercase().trim()
    return l.isEmpty() || l == "default" || l == "off" || l == "(null)" || l == "none" || l == "null"
}

private fun objPrefixKey(name: String): String {
    val clean = name.trim()
    if (clean.isEmpty()) return "Part"
    val cut = clean.substringBefore(":").substringBefore(".").substringBefore("_").substringBefore("-")
    return if (cut.length >= 2) cut else clean.take(12)
}

private data class ObjParseResult(
    val groups: List<Pair<String, FloatArray>>,
    val vertCount: Int,
    val faceLines: Int,
    val totalTrisRead: Int
)

private class FloatBounds3D {
    var minX = Float.MAX_VALUE; var maxX = -Float.MAX_VALUE
    var minY = Float.MAX_VALUE; var maxY = -Float.MAX_VALUE
    var minZ = Float.MAX_VALUE; var maxZ = -Float.MAX_VALUE
    fun include(x: Float, y: Float, z: Float) {
        if (x < minX) minX = x; if (x > maxX) maxX = x
        if (y < minY) minY = y; if (y > maxY) maxY = y
        if (z < minZ) minZ = z; if (z > maxZ) maxZ = z
    }
    fun isValid(): Boolean = maxX >= minX && maxY >= minY && maxZ >= minZ
}

// Streams 100% of triangles in a huge CAD part into an anisotropic voxel grid with ZERO skipped faces (zero holes!)
private class StreamingVoxelClusterer(
    private val bMinX: Float,
    private val bMaxX: Float,
    private val bMinY: Float,
    private val bMaxY: Float,
    private val bMinZ: Float,
    private val bMaxZ: Float,
    gridN: Int
) {
    private val extX = (bMaxX - bMinX).coerceAtLeast(1e-4f)
    private val extY = (bMaxY - bMinY).coerceAtLeast(1e-4f)
    private val extZ = (bMaxZ - bMinZ).coerceAtLeast(1e-4f)
    private val maxExt = max(extX, max(extY, extZ))

    private val gxN = max((gridN * 0.45f).roundToInt().coerceAtLeast(10), (gridN * sqrt((extX / maxExt).toDouble())).roundToInt()).coerceAtMost(gridN)
    private val gyN = max((gridN * 0.45f).roundToInt().coerceAtLeast(10), (gridN * sqrt((extY / maxExt).toDouble())).roundToInt()).coerceAtMost(gridN)
    private val gzN = max((gridN * 0.45f).roundToInt().coerceAtLeast(10), (gridN * sqrt((extZ / maxExt).toDouble())).roundToInt()).coerceAtMost(gridN)

    private val invX = gxN.toFloat() / extX
    private val invY = gyN.toFloat() / extY
    private val invZ = gzN.toFloat() / extZ

    private val sumX = HashMap<Long, Float>(2048)
    private val sumY = HashMap<Long, Float>(2048)
    private val sumZ = HashMap<Long, Float>(2048)
    private val cnt = HashMap<Long, Int>(2048)
    private val seen = HashSet<String>(4096)
    private val outA = ArrayList<Long>(4096)
    private val outB = ArrayList<Long>(4096)
    private val outC = ArrayList<Long>(4096)

    private fun packCell(x: Float, y: Float, z: Float): Long {
        val ix = ((x - bMinX) * invX).toInt().coerceIn(0, gxN)
        val iy = ((y - bMinY) * invY).toInt().coerceIn(0, gyN)
        val iz = ((z - bMinZ) * invZ).toInt().coerceIn(0, gzN)
        return (ix.toLong() shl 24) or (iy.toLong() shl 12) or iz.toLong()
    }

    private fun accum(k: Long, x: Float, y: Float, z: Float) {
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

    fun addTri(ax: Float, ay: Float, az: Float, bx: Float, by: Float, bz: Float, cx: Float, cy: Float, cz: Float) {
        val ca = packCell(ax, ay, az)
        val cb = packCell(bx, by, bz)
        val cc = packCell(cx, cy, cz)
        accum(ca, ax, ay, az)
        accum(cb, bx, by, bz)
        accum(cc, cx, cy, cz)
        if (ca != cb && cb != cc && cc != ca) {
            var k0 = ca; var k1 = cb; var k2 = cc
            if (k0 > k1) { val t = k0; k0 = k1; k1 = t }
            if (k1 > k2) { val t = k1; k1 = k2; k2 = t }
            if (k0 > k1) { val t = k0; k0 = k1; k1 = t }
            val key = "$k0:$k1:$k2"
            if (seen.add(key)) {
                // Keep original (ca, cb, cc) winding order so outward normals remain valid for 3D printing!
                outA.add(ca); outB.add(cb); outC.add(cc)
            }
        }
    }

    fun toFloatArray(): FloatArray {
        val n = outA.size
        if (n == 0) return FloatArray(0)
        val res = FloatArray(n * 9)
        var oi = 0
        for (i in 0 until n) {
            val a = outA[i]; val b = outB[i]; val c = outC[i]
            val na = cnt[a]!!.toFloat(); val nb = cnt[b]!!.toFloat(); val nc = cnt[c]!!.toFloat()
            res[oi++] = sumX[a]!! / na; res[oi++] = sumY[a]!! / na; res[oi++] = sumZ[a]!! / na
            res[oi++] = sumX[b]!! / nb; res[oi++] = sumY[b]!! / nb; res[oi++] = sumZ[b]!! / nb
            res[oi++] = sumX[c]!! / nc; res[oi++] = sumY[c]!! / nc; res[oi++] = sumZ[c]!! / nc
        }
        return res
    }
}

private fun streamObjLines(
    context: Context,
    uri: Uri,
    charset: Charset,
    bomSkip: Int,
    onLine: (String) -> Unit
) {
    context.contentResolver.openInputStream(uri)?.use { rawIn ->
        val bis = BufferedInputStream(rawIn, 65536)
        if (bomSkip > 0) bis.skip(bomSkip.toLong())
        BufferedReader(InputStreamReader(bis, charset), 65536).use { reader ->
            val pending = StringBuilder()
            while (true) {
                val rawLine = reader.readLine() ?: break
                val trimmedEnd = rawLine.trimEnd()
                if (trimmedEnd.endsWith('\\')) {
                    pending.append(trimmedEnd, 0, trimmedEnd.length - 1).append(' ')
                    continue
                }
                val fullLine = if (pending.isNotEmpty()) {
                    pending.append(trimmedEnd)
                    val s = pending.toString()
                    pending.setLength(0)
                    s
                } else {
                    trimmedEnd
                }
                onLine(fullLine)
            }
        }
    }
}

private fun streamParseObjFromUri(context: Context, uri: Uri, baseName: String): ObjParseResult? {
    val probe = ByteArray(512)
    val probeLen = context.contentResolver.openInputStream(uri)?.use { it.read(probe) } ?: return null
    if (probeLen <= 0) return null
    val (charset, bomSkip) = detectTextCharset(probe, probeLen)

    // ===== PASS 1: Stream ALL vertices + count triangles + measure exact per-group 3D bounds =====
    val vx = PrimitiveFloatBuffer(16384)
    val vy = PrimitiveFloatBuffer(16384)
    val vz = PrimitiveFloatBuffer(16384)
    val tokens = ArrayList<String>(16)

    val oCounts = LinkedHashMap<String, Int>(16)
    val gCounts = LinkedHashMap<String, Int>(16)
    val mCounts = LinkedHashMap<String, Int>(16)
    val oBounds = HashMap<String, FloatBounds3D>(16)
    val gBounds = HashMap<String, FloatBounds3D>(16)
    val mBounds = HashMap<String, FloatBounds3D>(16)
    val allBounds = FloatBounds3D()

    var curO = ""
    var curG = ""
    var curM = ""
    var faceLines = 0
    var totalEstTris = 0

    streamObjLines(context, uri, charset, bomSkip) { fullLine ->
        var p = 0
        val len = fullLine.length
        while (p < len && (fullLine[p] <= ' ' || fullLine[p] == '\uFEFF')) p++
        if (p >= len || fullLine[p] == '#') return@streamObjLines

        val c0 = fullLine[p]
        val c1 = if (p + 1 < len) fullLine[p + 1] else ' '

        if ((c0 == 'v' || c0 == 'V') && (c1 == ' ' || c1 == '\t')) {
            splitWhitespaceTokens(fullLine, p + 1, tokens)
            if (tokens.size >= 3) {
                val x = tokens[0].toFloatOrNull()
                val y = tokens[1].toFloatOrNull()
                val z = tokens[2].toFloatOrNull()
                if (x != null && y != null && z != null && x.isFinite() && y.isFinite() && z.isFinite()) {
                    vx.add(x); vy.add(y); vz.add(z)
                    allBounds.include(x, y, z)
                }
            }
        } else if ((c0 == 'o' || c0 == 'O') && (c1 == ' ' || c1 == '\t')) {
            val rawO = fullLine.substring(p + 1).substringBefore('#').trim()
            if (rawO.isNotEmpty()) {
                curO = rawO
                curG = ""
            }
        } else if ((c0 == 'g' || c0 == 'G') && (c1 == ' ' || c1 == '\t')) {
            val rawG = fullLine.substring(p + 1).substringBefore('#').trim()
            if (!isGenericObjGroupName(rawG)) {
                curG = rawG
            }
        } else if ((c0 == 'u' || c0 == 'U') && len - p >= 7 && fullLine.regionMatches(p, "usemtl", 0, 6, ignoreCase = true)) {
            val rawM = fullLine.substring(p + 6).substringBefore('#').trim()
            if (rawM.isNotEmpty()) curM = rawM
        } else if ((c0 == 'f' || c0 == 'F') && (c1 == ' ' || c1 == '\t')) {
            faceLines++
            splitWhitespaceTokens(fullLine, p + 1, tokens)
            val nt = (tokens.size - 2).coerceAtLeast(0)
            if (nt > 0) {
                totalEstTris += nt
                val oKey = curO.ifEmpty { baseName }
                val gKey = curG.ifEmpty { oKey }
                val mKey = curM.ifEmpty { oKey }
                oCounts[oKey] = (oCounts[oKey] ?: 0) + nt
                gCounts[gKey] = (gCounts[gKey] ?: 0) + nt
                mCounts[mKey] = (mCounts[mKey] ?: 0) + nt

                // Update per-group bounds from vertices already seen so Pass 2 streaming clusterer knows exact part box!
                val vNow = vx.size
                if (vNow > 0) {
                    val ob = oBounds.getOrPut(oKey) { FloatBounds3D() }
                    val gb = gBounds.getOrPut(gKey) { FloatBounds3D() }
                    val mb = mBounds.getOrPut(mKey) { FloatBounds3D() }
                    for (tIdx in tokens.indices) {
                        val vi = parseObjVertexIndex(tokens[tIdx], vNow, vNow)
                        if (vi >= 0) {
                            val px = vx.data[vi]; val py = vy.data[vi]; val pz = vz.data[vi]
                            ob.include(px, py, pz); gb.include(px, py, pz); mb.include(px, py, pz)
                        }
                    }
                }
            }
        }
    }

    val totalVerts = vx.size
    if (totalVerts < 3 || totalEstTris == 0) {
        return ObjParseResult(emptyList(), totalVerts, faceLines, 0)
    }

    val splitMode = when {
        oCounts.size in 2..48 -> 0
        gCounts.size in 2..48 -> 1
        mCounts.size in 2..32 -> 2
        oCounts.size > 48 -> 3
        gCounts.size > 48 -> 4
        else -> 5
    }

    // NEVER stride-skip faces! If totalEstTris > 550,000, stream 100% of every triangle into StreamingVoxelClusterer!
    val useStreamingCluster = totalEstTris > 750_000
    val streamGridN = when {
        totalEstTris > 2_000_000 -> 58
        totalEstTris > 1_100_000 -> 72
        else -> 88
    }

    // ===== PASS 2: Process 100% of EVERY SINGLE TRIANGLE across EVERY part (zero dropped faces, zero confetti!) =====
    val groupOrder = ArrayList<String>(24)
    val rawGroupMap = LinkedHashMap<String, PrimitiveFloatBuffer>(24)
    val clusterGroupMap = LinkedHashMap<String, StreamingVoxelClusterer>(24)
    curO = ""
    curG = ""
    curM = ""
    var vertsSeenSoFar = 0
    var totalTrisRead = 0

    fun pickGroupKey(): String {
        val oKey = curO.ifEmpty { baseName }
        return when (splitMode) {
            0 -> oKey
            1 -> curG.ifEmpty { oKey }
            2 -> curM.ifEmpty { oKey }
            3 -> objPrefixKey(oKey)
            4 -> objPrefixKey(curG.ifEmpty { oKey })
            else -> baseName
        }
    }

    fun resolveBoundsForKey(key: String): FloatBounds3D {
        val b = when (splitMode) {
            0 -> oBounds[key]
            1 -> gBounds[key]
            2 -> mBounds[key]
            else -> allBounds
        }
        return if (b != null && b.isValid()) b else allBounds
    }

    fun getRawBuf(key: String): PrimitiveFloatBuffer {
        return rawGroupMap.getOrPut(key) {
            groupOrder.add(key)
            val est = when (splitMode) {
                0 -> oCounts[key] ?: 512
                1 -> gCounts[key] ?: 512
                2 -> mCounts[key] ?: 512
                else -> 2048
            }
            PrimitiveFloatBuffer((est.coerceIn(64, 150_000)) * 9)
        }
    }

    fun getClusterer(key: String): StreamingVoxelClusterer {
        return clusterGroupMap.getOrPut(key) {
            groupOrder.add(key)
            val b = resolveBoundsForKey(key)
            StreamingVoxelClusterer(b.minX, b.maxX, b.minY, b.maxY, b.minZ, b.maxZ, streamGridN)
        }
    }

    streamObjLines(context, uri, charset, bomSkip) { fullLine ->
        var p = 0
        val len = fullLine.length
        while (p < len && (fullLine[p] <= ' ' || fullLine[p] == '\uFEFF')) p++
        if (p >= len || fullLine[p] == '#') return@streamObjLines

        val c0 = fullLine[p]
        val c1 = if (p + 1 < len) fullLine[p + 1] else ' '

        if ((c0 == 'v' || c0 == 'V') && (c1 == ' ' || c1 == '\t')) {
            splitWhitespaceTokens(fullLine, p + 1, tokens)
            if (tokens.size >= 3) {
                val x = tokens[0].toFloatOrNull()
                val y = tokens[1].toFloatOrNull()
                val z = tokens[2].toFloatOrNull()
                if (x != null && y != null && z != null && x.isFinite() && y.isFinite() && z.isFinite()) {
                    vertsSeenSoFar++
                }
            }
        } else if ((c0 == 'o' || c0 == 'O') && (c1 == ' ' || c1 == '\t')) {
            val rawO = fullLine.substring(p + 1).substringBefore('#').trim()
            if (rawO.isNotEmpty()) {
                curO = rawO
                curG = ""
            }
        } else if ((c0 == 'g' || c0 == 'G') && (c1 == ' ' || c1 == '\t')) {
            val rawG = fullLine.substring(p + 1).substringBefore('#').trim()
            if (!isGenericObjGroupName(rawG)) {
                curG = rawG
            }
        } else if ((c0 == 'u' || c0 == 'U') && len - p >= 7 && fullLine.regionMatches(p, "usemtl", 0, 6, ignoreCase = true)) {
            val rawM = fullLine.substring(p + 6).substringBefore('#').trim()
            if (rawM.isNotEmpty()) curM = rawM
        } else if ((c0 == 'f' || c0 == 'F') && (c1 == ' ' || c1 == '\t')) {
            splitWhitespaceTokens(fullLine, p + 1, tokens)
            if (tokens.size < 3) return@streamObjLines

            val i0 = parseObjVertexIndex(tokens[0], vertsSeenSoFar, totalVerts)
            if (i0 < 0) return@streamObjLines
            var prevIdx = parseObjVertexIndex(tokens[1], vertsSeenSoFar, totalVerts)
            if (prevIdx < 0) return@streamObjLines

            val key = pickGroupKey()
            val ax = vx.data[i0]; val ay = vy.data[i0]; val az = vz.data[i0]

            if (useStreamingCluster) {
                val cl = getClusterer(key)
                for (k in 2 until tokens.size) {
                    val curIdx = parseObjVertexIndex(tokens[k], vertsSeenSoFar, totalVerts)
                    if (curIdx >= 0 && curIdx != i0 && curIdx != prevIdx) {
                        cl.addTri(
                            ax, ay, az,
                            vx.data[prevIdx], vy.data[prevIdx], vz.data[prevIdx],
                            vx.data[curIdx], vy.data[curIdx], vz.data[curIdx]
                        )
                        totalTrisRead++
                        prevIdx = curIdx
                    }
                }
            } else {
                val buf = getRawBuf(key)
                for (k in 2 until tokens.size) {
                    val curIdx = parseObjVertexIndex(tokens[k], vertsSeenSoFar, totalVerts)
                    if (curIdx >= 0 && curIdx != i0 && curIdx != prevIdx) {
                        buf.addTri(
                            ax, ay, az,
                            vx.data[prevIdx], vy.data[prevIdx], vz.data[prevIdx],
                            vx.data[curIdx], vy.data[curIdx], vz.data[curIdx]
                        )
                        totalTrisRead++
                        prevIdx = curIdx
                    }
                }
            }
        }
    }

    val nonEmpty = groupOrder.mapNotNull { gName ->
        val arr = if (useStreamingCluster) {
            clusterGroupMap[gName]?.toFloatArray()
        } else {
            rawGroupMap[gName]?.toTrimmedArray()
        } ?: return@mapNotNull null
        if (arr.size >= 9) Pair(gName, arr) else null
    }

    val finalGroups = if (nonEmpty.size <= 36) {
        nonEmpty
    } else {
        val sorted = nonEmpty.sortedByDescending { it.second.size }
        val kept = ArrayList<Pair<String, FloatArray>>(33)
        kept.addAll(sorted.take(32))
        val rest = sorted.drop(32)
        val restFloats = rest.sumOf { it.second.size }
        val mergedRest = FloatArray(restFloats)
        var off = 0
        for ((_, arr) in rest) {
            System.arraycopy(arr, 0, mergedRest, off, arr.size)
            off += arr.size
        }
        if (mergedRest.size >= 9) kept.add(Pair("${baseName}_Misc", mergedRest))
        kept
    }

    return ObjParseResult(finalGroups, totalVerts, faceLines, totalTrisRead)
}

private fun loadPartsFromSingleUri(
    context: Context,
    uri: Uri,
    displayName: String
): Pair<List<Pair<String, FloatArray>>, String?> {
    val cleanBase = displayName.substringBeforeLast(".").ifBlank { "airframe" }
    val lower = displayName.lowercase().trim()

    // Sniff the first 4 KB to auto-detect OBJ vs ASCII STL vs Binary STL (independent of filename quirks!)
    val head = ByteArray(4096)
    val headLen = context.contentResolver.openInputStream(uri)?.use { it.read(head) }
        ?: return Pair(emptyList(), "Could not open file $displayName")
    if (headLen <= 0) return Pair(emptyList(), "File $displayName is empty")

    val (charset, bomSkip) = detectTextCharset(head, headLen)
    val sampleText = runCatching {
        String(head, bomSkip, (headLen - bomSkip).coerceAtLeast(0), charset)
    }.getOrDefault("")

    val preferObj = lower.endsWith(".obj") || lower.endsWith(".obj.txt") ||
        (!looksLikeAsciiStlText(sampleText) && looksLikeObjText(sampleText))

    if (preferObj) {
        val objRes = streamParseObjFromUri(context, uri, cleanBase)
        if (objRes != null && objRes.groups.isNotEmpty()) {
            return Pair(objRes.groups, null)
        }
        // Fallback: maybe it was actually an STL renamed .obj
        val bytes = readUriBytesLimited(context, uri, maxBytes = 48 * 1024 * 1024)
        if (bytes != null) {
            val stlFloats = parseStlFloatArray(bytes)
            if (stlFloats.size >= 9) return Pair(listOf(Pair(cleanBase, stlFloats)), null)
        }
        val detail = if (objRes != null) {
            "OBJ $displayName has ${objRes.vertCount} vertices and ${objRes.faceLines} face lines (0 valid triangles)"
        } else {
            "Could not parse OBJ $displayName"
        }
        return Pair(emptyList(), detail)
    } else {
        val bytes = readUriBytesLimited(context, uri, maxBytes = 48 * 1024 * 1024)
            ?: return Pair(emptyList(), "Could not read $displayName")
        val stlFloats = parseStlFloatArray(bytes)
        if (stlFloats.size >= 9) {
            return Pair(listOf(Pair(cleanBase, stlFloats)), null)
        }
        // Fallback: Android picker omitted .obj extension -> try streaming OBJ parser!
        val objRes = streamParseObjFromUri(context, uri, cleanBase)
        if (objRes != null && objRes.groups.isNotEmpty()) {
            return Pair(objRes.groups, null)
        }
        return Pair(emptyList(), "Unrecognized 3D mesh in $displayName (expected Binary/ASCII .STL or Wavefront .OBJ)")
    }
}

internal fun importAssemblyPartsFromUris(
    context: Context,
    uris: List<Uri>,
    existingAlignment: AssemblyAlignment?
): ImportAssemblyOutcome {
    if (uris.isEmpty()) return ImportAssemblyOutcome(emptyList(), existingAlignment, "No files selected")

    // 1. Read every selected STL / OBJ with content sniffing + streaming OBJ support
    val rawParts = ArrayList<Pair<String, FloatArray>>(uris.size)
    var lastErr: String? = null
    for (uri in uris) {
        val name = resolveUriDisplayName(context, uri)
        val (loaded, err) = loadPartsFromSingleUri(context, uri, name)
        if (loaded.isNotEmpty()) {
            rawParts.addAll(loaded)
        } else if (err != null) {
            lastErr = err
        }
    }
    if (rawParts.isEmpty()) {
        return ImportAssemblyOutcome(emptyList(), existingAlignment, lastErr ?: "No valid 3D triangles found")
    }

    // 2. Compute or reuse shared CAD assembly alignment so multi-part CAD exports stay assembled!
    val alignment = existingAlignment ?: run {
        var minX = Float.MAX_VALUE; var maxX = -Float.MAX_VALUE
        var minY = Float.MAX_VALUE; var maxY = -Float.MAX_VALUE
        var minZ = Float.MAX_VALUE; var maxZ = -Float.MAX_VALUE
        val totalFloats = rawParts.sumOf { it.second.size }
        val combinedSample = PrimitiveFloatBuffer(min(totalFloats, 180_000))
        val sampleStrideTris = max(1, (totalFloats / 9) / 18_000)

        for ((_, arr) in rawParts) {
            var i = 0
            while (i < arr.size) {
                val x = arr[i]; val y = arr[i + 1]; val z = arr[i + 2]
                if (x < minX) minX = x; if (x > maxX) maxX = x
                if (y < minY) minY = y; if (y > maxY) maxY = y
                if (z < minZ) minZ = z; if (z > maxZ) maxZ = z
                i += 3
            }
            val nTris = arr.size / 9
            var t = 0
            while (t < nTris) {
                val base = t * 9
                combinedSample.addTri(
                    arr[base], arr[base + 1], arr[base + 2],
                    arr[base + 3], arr[base + 4], arr[base + 5],
                    arr[base + 6], arr[base + 7], arr[base + 8]
                )
                t += sampleStrideTris
            }
        }
        val ext = floatArrayOf(
            (maxX - minX).coerceAtLeast(1e-4f),
            (maxY - minY).coerceAtLeast(1e-4f),
            (maxZ - minZ).coerceAtLeast(1e-4f)
        )
        val ctr = floatArrayOf((minX + maxX) * 0.5f, (minY + maxY) * 0.5f, (minZ + maxZ) * 0.5f)
        val maxExt = max(ext[0], max(ext[1], ext[2]))
        val unitToMm = when {
            maxExt in 0.08f..5.5f -> 1000f
            else -> 1f
        }

        val sampleArr = combinedSample.toTrimmedArray()
        val decimated = decimateWatertightVertexCluster(sampleArr, minX, minY, minZ, maxExt, targetMaxTris = 2200)

        val upAxis = when {
            ext[0] <= ext[1] && ext[0] <= ext[2] -> 0
            ext[1] <= ext[0] && ext[1] <= ext[2] -> 1
            else -> 2
        }
        val horizAxes = (0..2).filter { it != upAxis }
        val h0 = horizAxes[0]
        val h1 = horizAxes[1]
        fun axisVal(v: Vec3f, ax: Int): Float = when (ax) { 0 -> v.x; 1 -> v.y; else -> v.z }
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

        val spanAxis: Int
        val lenAxis: Int
        if (symH0 > symH1 + 0.04f) {
            spanAxis = h0; lenAxis = h1
        } else if (symH1 > symH0 + 0.04f) {
            spanAxis = h1; lenAxis = h0
        } else {
            if (ext[h0] >= ext[h1]) { spanAxis = h0; lenAxis = h1 } else { spanAxis = h1; lenAxis = h0 }
        }

        var posMinU = Float.MAX_VALUE; var posMaxU = -Float.MAX_VALUE
        var negMinU = Float.MAX_VALUE; var negMaxU = -Float.MAX_VALUE
        val posThresh = ctr[lenAxis] + ext[lenAxis] * 0.25f
        val negThresh = ctr[lenAxis] - ext[lenAxis] * 0.25f
        for (t in decimated) {
            for (v in listOf(t.a, t.b, t.c)) {
                val lv = axisVal(v, lenAxis)
                val uv = axisVal(v, upAxis)
                if (lv > posThresh) {
                    if (uv < posMinU) posMinU = uv; if (uv > posMaxU) posMaxU = uv
                } else if (lv < negThresh) {
                    if (uv < negMinU) negMinU = uv; if (uv > negMaxU) negMaxU = uv
                }
            }
        }
        val posTailSpan = if (posMaxU > posMinU) posMaxU - posMinU else 0f
        val negTailSpan = if (negMaxU > negMinU) negMaxU - negMinU else 0f
        val lenSign = if (posTailSpan > negTailSpan + ext[upAxis] * 0.06f) -1f else 1f
        val tailAbove = if (lenSign < 0f) (posMaxU - ctr[upAxis]) else (negMaxU - ctr[upAxis])
        val tailBelow = if (lenSign < 0f) (ctr[upAxis] - posMinU) else (ctr[upAxis] - negMinU)
        val upSign = if (tailBelow > tailAbove * 1.15f) -1f else 1f

        AssemblyAlignment(
            spanAxis = spanAxis,
            upAxis = upAxis,
            lenAxis = lenAxis,
            upSign = upSign,
            lenSign = lenSign,
            centerRaw = Vec3f(ctr[0], ctr[1], ctr[2]),
            unitToMm = unitToMm
        )
    }

    // Check determinant of axis permutation to keep triangle winding right-handed for 3D printing!
    val permSign = run {
        val m = Array(3) { FloatArray(3) }
        m[0][alignment.spanAxis] = 1f
        m[1][alignment.upAxis] = alignment.upSign
        m[2][alignment.lenAxis] = alignment.lenSign
        val det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) -
            m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
            m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
        det
    }
    val flipWinding = permSign < 0f

    fun mapRawPt(rx: Float, ry: Float, rz: Float): Vec3f {
        val d0 = rx - alignment.centerRaw.x
        val d1 = ry - alignment.centerRaw.y
        val d2 = rz - alignment.centerRaw.z
        fun pick(ax: Int) = when (ax) { 0 -> d0; 1 -> d1; else -> d2 }
        return Vec3f(
            pick(alignment.spanAxis) * alignment.unitToMm,
            pick(alignment.upAxis) * alignment.upSign * alignment.unitToMm,
            pick(alignment.lenAxis) * alignment.lenSign * alignment.unitToMm
        )
    }

    // 3. Transform each part into aligned assembly mm, then center each part around its own local origin!
    val totalDisplayBudget = 9500
    val totalRawTrisAll = rawParts.sumOf { (it.second.size / 9).coerceAtLeast(1) }.coerceAtLeast(1)
    val builtParts = ArrayList<AssemblyPart>(rawParts.size)
    var totalLenEst = 500f

    // Quick pass for total assembly length estimate
    val alignedArrays = rawParts.map { (name, arr) ->
        val out = FloatArray(arr.size)
        var pMinX = Float.MAX_VALUE; var pMaxX = -Float.MAX_VALUE
        var pMinY = Float.MAX_VALUE; var pMaxY = -Float.MAX_VALUE
        var pMinZ = Float.MAX_VALUE; var pMaxZ = -Float.MAX_VALUE
        var i = 0
        while (i < arr.size) {
            val a = mapRawPt(arr[i], arr[i + 1], arr[i + 2])
            val b = mapRawPt(arr[i + 3], arr[i + 4], arr[i + 5])
            val c = mapRawPt(arr[i + 6], arr[i + 7], arr[i + 8])
            val p1 = a
            val p2 = if (flipWinding) c else b
            val p3 = if (flipWinding) b else c
            out[i] = p1.x; out[i + 1] = p1.y; out[i + 2] = p1.z
            out[i + 3] = p2.x; out[i + 4] = p2.y; out[i + 5] = p2.z
            out[i + 6] = p3.x; out[i + 7] = p3.y; out[i + 8] = p3.z
            for (p in listOf(p1, p2, p3)) {
                if (p.x < pMinX) pMinX = p.x; if (p.x > pMaxX) pMaxX = p.x
                if (p.y < pMinY) pMinY = p.y; if (p.y > pMaxY) pMaxY = p.y
                if (p.z < pMinZ) pMinZ = p.z; if (p.z > pMaxZ) pMaxZ = p.z
            }
            i += 9
        }
        totalLenEst = max(totalLenEst, (pMaxZ - pMinZ))
        Triple(name, out, floatArrayOf(pMinX, pMaxX, pMinY, pMaxY, pMinZ, pMaxZ))
    }

    for ((name, arr, bnd) in alignedArrays) {
        val pcx = (bnd[0] + bnd[1]) * 0.5f
        val pcy = (bnd[2] + bnd[3]) * 0.5f
        val pcz = (bnd[4] + bnd[5]) * 0.5f
        val localArr = FloatArray(arr.size)
        var i = 0
        while (i < arr.size) {
            localArr[i] = arr[i] - pcx
            localArr[i + 1] = arr[i + 1] - pcy
            localArr[i + 2] = arr[i + 2] - pcz
            i += 3
        }
        val lxMin = bnd[0] - pcx; val lyMin = bnd[2] - pcy; val lzMin = bnd[4] - pcz
        val pMaxExt = max(bnd[1] - bnd[0], max(bnd[3] - bnd[2], bnd[5] - bnd[4])).coerceAtLeast(1f)
        val partTrisCount = (localArr.size / 9).coerceAtLeast(1)
        val partShare = ((partTrisCount.toDouble() / totalRawTrisAll.toDouble()) * totalDisplayBudget).roundToInt()
        val partBudget = partShare.coerceIn(360, 2200)
        val dispTris = decimateWatertightVertexCluster(localArr, lxMin, lyMin, lzMin, pMaxExt, targetMaxTris = partBudget)
        val cleanName = name.substringBeforeLast(".")
        val role = guessPartRole(cleanName, pcx)
        val tag = guessPartTag(cleanName, role, pcx, pcz, totalLenEst)
        builtParts.add(
            AssemblyPart(
                id = UUID.randomUUID().toString(),
                name = cleanName,
                rawMmFloats = localArr,
                displayTris = dispTris.map { it.copy(partTag = tag) },
                basePosMm = Vec3f(pcx, pcy, pcz),
                role = role,
                partTag = tag
            )
        )
    }

    return ImportAssemblyOutcome(builtParts, alignment, null)
}

// ======================= PROCEDURAL WATERTIGHT FLAP / CONTROL SURFACE BUILDER =======================

internal fun buildProceduralControlSurfaceMesh(spec: ProceduralControlSpec, partTag: Int = 3): Pair<FloatArray, List<MeshTri>> {
    val spanMm = spec.spanMm.coerceIn(20f, 1200f)
    val chordMm = spec.chordMm.coerceIn(10f, 350f)
    val thickMm = spec.thicknessMm.coerceIn(2.5f, 80f)
    val halfC = chordMm * 0.5f
    val halfT = thickMm * 0.5f
    val teH = max(0.8f, thickMm * 0.14f) * 0.5f
    val sweepTan = tan(Math.toRadians(spec.sweepDeg.toDouble())).toFloat()

    // 5-vertex closed airfoil-wedge cross-section: LE (+halfC) to thin printable TE (-halfC)
    val profZ = floatArrayOf(halfC, halfC * 0.72f, -halfC, -halfC, halfC * 0.72f)
    val profY = floatArrayOf(0f, halfT, teH, -teH, -halfT)
    val nRing = profZ.size
    val nSpan = 4

    val rings = Array(nSpan + 1) { i ->
        val u = i.toFloat() / nSpan
        val sCoord = (u - 0.5f) * spanMm
        val zSweep = if (spec.sideSign != 0) -(spec.sideSign * sCoord) * sweepTan else -abs(sCoord) * sweepTan
        Array(nRing) { k ->
            if (spec.isVertical) {
                Vec3f(profY[k], sCoord, profZ[k] + zSweep)
            } else {
                Vec3f(sCoord, profY[k], profZ[k] + zSweep)
            }
        }
    }

    val rawTris = ArrayList<MeshTri>(nSpan * nRing * 2 + nRing * 2)
    for (i in 0 until nSpan) {
        val r0 = rings[i]
        val r1 = rings[i + 1]
        for (k in 0 until nRing) {
            val kn = (k + 1) % nRing
            rawTris.add(MeshTri(r0[k], r0[kn], r1[kn], partTag))
            rawTris.add(MeshTri(r0[k], r1[kn], r1[k], partTag))
        }
    }

    fun addCap(ring: Array<Vec3f>, flip: Boolean) {
        var cx = 0f; var cy = 0f; var cz = 0f
        for (p in ring) { cx += p.x; cy += p.y; cz += p.z }
        val ctr = Vec3f(cx / ring.size, cy / ring.size, cz / ring.size)
        for (k in ring.indices) {
            val kn = (k + 1) % ring.size
            if (flip) rawTris.add(MeshTri(ctr, ring[kn], ring[k], partTag))
            else rawTris.add(MeshTri(ctr, ring[k], ring[kn], partTag))
        }
    }
    addCap(rings[0], flip = true)
    addCap(rings[nSpan], flip = false)

    // Ensure positive outward signed volume so exported STL slices cleanly!
    var signedVol = 0.0
    for (t in rawTris) {
        val a = t.a; val b = t.b; val c = t.c
        signedVol += (a.x * (b.y * c.z - b.z * c.y) + a.y * (b.z * c.x - b.x * c.z) + a.z * (b.x * c.y - b.y * c.x)) / 6.0
    }
    val oriented = if (signedVol < 0.0) {
        rawTris.map { MeshTri(it.a, it.c, it.b, it.partTag) }
    } else {
        rawTris
    }

    val floats = FloatArray(oriented.size * 9)
    var idx = 0
    for (t in oriented) {
        floats[idx++] = t.a.x; floats[idx++] = t.a.y; floats[idx++] = t.a.z
        floats[idx++] = t.b.x; floats[idx++] = t.b.y; floats[idx++] = t.b.z
        floats[idx++] = t.c.x; floats[idx++] = t.c.y; floats[idx++] = t.c.z
    }
    return Pair(floats, oriented)
}

internal fun createProceduralControlPart(
    name: String,
    role: ControlSurfaceRole,
    procSpec: ProceduralControlSpec,
    posMm: Vec3f
): AssemblyPart {
    val (floats, tris) = buildProceduralControlSurfaceMesh(procSpec, partTag = 3)
    return AssemblyPart(
        id = UUID.randomUUID().toString(),
        name = name,
        rawMmFloats = floats,
        displayTris = tris,
        basePosMm = posMm,
        role = role,
        maxDeflectDeg = if (role.isFlap) 35f else 25f,
        proceduralSpec = procSpec,
        partTag = 3
    )
}

internal fun rebuildProceduralPart(part: AssemblyPart, newSpec: ProceduralControlSpec): AssemblyPart {
    val (floats, tris) = buildProceduralControlSurfaceMesh(newSpec, partTag = 3)
    return part.copy(
        rawMmFloats = floats,
        displayTris = tris,
        proceduralSpec = newSpec,
        revision = part.revision + 1
    )
}

internal fun mirrorAssemblyPartX(part: AssemblyPart): AssemblyPart {
    val oldArr = part.rawMmFloats
    val newArr = FloatArray(oldArr.size)
    var i = 0
    while (i < oldArr.size) {
        // Mirror X and swap vertex B <-> C to keep outward right-hand normals valid for 3D printing!
        val ax = -oldArr[i]; val ay = oldArr[i + 1]; val az = oldArr[i + 2]
        val bx = -oldArr[i + 3]; val by = oldArr[i + 4]; val bz = oldArr[i + 5]
        val cx = -oldArr[i + 6]; val cy = oldArr[i + 7]; val cz = oldArr[i + 8]
        newArr[i] = ax; newArr[i + 1] = ay; newArr[i + 2] = az
        newArr[i + 3] = cx; newArr[i + 4] = cy; newArr[i + 5] = cz
        newArr[i + 6] = bx; newArr[i + 7] = by; newArr[i + 8] = bz
        i += 9
    }
    val newTris = part.displayTris.map { t ->
        MeshTri(
            Vec3f(-t.a.x, t.a.y, t.a.z),
            Vec3f(-t.c.x, t.c.y, t.c.z),
            Vec3f(-t.b.x, t.b.y, t.b.z),
            t.partTag
        )
    }
    val newRole = part.role.mirrored()
    val newName = when {
        part.name.contains("Left", ignoreCase = true) -> part.name.replace("Left", "Right", ignoreCase = true)
        part.name.contains("Right", ignoreCase = true) -> part.name.replace("Right", "Left", ignoreCase = true)
        part.name.endsWith("_L") -> part.name.dropLast(2) + "_R"
        part.name.endsWith("_R") -> part.name.dropLast(2) + "_L"
        else -> "${part.name}_Mirror"
    }
    val newProc = part.proceduralSpec?.copy(sideSign = -part.proceduralSpec.sideSign)
    return part.copy(
        id = UUID.randomUUID().toString(),
        name = newName,
        rawMmFloats = newArr,
        displayTris = newTris,
        basePosMm = Vec3f(-part.basePosMm.x, part.basePosMm.y, part.basePosMm.z),
        posXmm = -part.posXmm,
        rotYDeg = -part.rotYDeg,
        rotZDeg = -part.rotZDeg,
        role = newRole,
        proceduralSpec = newProc,
        revision = 1
    )
}

// ======================= ASSEMBLED PREVIEW & 3D SIM DEPLOY BUILDERS =======================

internal fun buildAssembledPreview(
    parts: List<AssemblyPart>,
    selectedPartId: String?,
    testDeflectDeg: Float,
    spec: AirframeSpec,
    elevonLeftDeg: Float? = null,
    elevonRightDeg: Float? = null
): AssembledPreviewResult {
    val visibleParts = parts.filter { it.visible }
    if (visibleParts.isEmpty()) {
        val emptyMesh = AirframeMesh3D(emptyList(), "Empty Assembly", 0.5f, 0.35f)
        return AssembledPreviewResult(emptyMesh, null, Vec3f(0f, 0f, 0f), 0.0, 0)
    }

    // 1. Transform all visible parts into assembly mm (with live hinge preview on moving parts!)
    val partTrisMm = ArrayList<Pair<AssemblyPart, List<MeshTri>>>(visibleParts.size)
    var minX = Float.MAX_VALUE; var maxX = -Float.MAX_VALUE
    var minY = Float.MAX_VALUE; var maxY = -Float.MAX_VALUE
    var minZ = Float.MAX_VALUE; var maxZ = -Float.MAX_VALUE
    var selectedHingeMm: PartHingeLine? = null
    var flapAreaM2 = 0.0
    var movingCount = 0

    for (part in visibleParts) {
        if (part.role.isMoving) movingCount += 1
        val hinge = if (part.role.isMoving) computePartHingeMm(part) else null
        if (part.id == selectedPartId && hinge != null) {
            selectedHingeMm = hinge
        }

        val effectiveDeg = when {
            part.role == ControlSurfaceRole.LEFT_ELEVON && elevonLeftDeg != null -> elevonLeftDeg
            part.role == ControlSurfaceRole.RIGHT_ELEVON && elevonRightDeg != null -> elevonRightDeg
            else -> testDeflectDeg
        }
        val deflectAngleRad = if (part.role.isMoving && abs(effectiveDeg) > 0.2f) {
            val sign = if (part.invertDeflect) -1f else 1f
            val clampedDeg = effectiveDeg.coerceIn(-part.maxDeflectDeg, part.maxDeflectDeg)
            Math.toRadians((clampedDeg * sign).toDouble()).toFloat()
        } else {
            0f
        }

        var pMinX = Float.MAX_VALUE; var pMaxX = -Float.MAX_VALUE
        var pMinZ = Float.MAX_VALUE; var pMaxZ = -Float.MAX_VALUE
        val isSel = part.id == selectedPartId
        val tag = when {
            isSel -> 4 // Highlighted selected part in viewport!
            part.role.isFlap -> 5
            part.role.isMoving -> 3
            else -> part.partTag
        }

        val transformed = ArrayList<MeshTri>(part.displayTris.size)
        for (t in part.displayTris) {
            var a = transformPartPointMm(t.a, part)
            var b = transformPartPointMm(t.b, part)
            var c = transformPartPointMm(t.c, part)
            if (hinge != null && abs(deflectAngleRad) > 1e-4f) {
                a = rotateAroundAxis(a, hinge.pivotMm, hinge.axisUnit, deflectAngleRad)
                b = rotateAroundAxis(b, hinge.pivotMm, hinge.axisUnit, deflectAngleRad)
                c = rotateAroundAxis(c, hinge.pivotMm, hinge.axisUnit, deflectAngleRad)
            }
            transformed.add(MeshTri(a, b, c, tag))
            for (p in listOf(a, b, c)) {
                if (p.x < minX) minX = p.x; if (p.x > maxX) maxX = p.x
                if (p.y < minY) minY = p.y; if (p.y > maxY) maxY = p.y
                if (p.z < minZ) minZ = p.z; if (p.z > maxZ) maxZ = p.z
                if (p.x < pMinX) pMinX = p.x; if (p.x > pMaxX) pMaxX = p.x
                if (p.z < pMinZ) pMinZ = p.z; if (p.z > pMaxZ) pMaxZ = p.z
            }
        }
        if (part.role.isFlap && pMaxX > pMinX && pMaxZ > pMinZ) {
            flapAreaM2 += ((pMaxX - pMinX) / 1000.0) * ((pMaxZ - pMinZ) / 1000.0)
        }
        partTrisMm.add(Pair(part, transformed))
    }

    val centerMm = Vec3f((minX + maxX) * 0.5f, (minY + maxY) * 0.5f, (minZ + maxZ) * 0.5f)
    val spanMm = (maxX - minX).coerceAtLeast(10f)
    val lenMm = (maxZ - minZ).coerceAtLeast(10f)
    val heightMm = (maxY - minY).coerceAtLeast(5f)

    // Convert centered assembly to meters
    val allMeterTris = ArrayList<MeshTri>(partTrisMm.sumOf { it.second.size })
    for ((_, list) in partTrisMm) {
        for (t in list) {
            allMeterTris.add(
                MeshTri(
                    (t.a - centerMm) * 0.001f,
                    (t.b - centerMm) * 0.001f,
                    (t.c - centerMm) * 0.001f,
                    t.partTag
                )
            )
        }
    }

    val hingeMeters = selectedHingeMm?.let { h ->
        Pair((h.startMm - centerMm) * 0.001f, (h.endMm - centerMm) * 0.001f)
    }

    val spanM = spec.wingspanMm / 1000.0
    val chordM = spec.meanChordMm / 1000.0
    val areaM2 = (spanM * chordM).coerceAtLeast(0.005)
    val mesh = AirframeMesh3D(
        tris = allMeterTris,
        sourceLabel = "Assembly (${visibleParts.size} parts • $movingCount moving)",
        halfSpanM = (spanMm * 0.0005f),
        halfLenM = (lenMm * 0.0005f),
        baseSpanMm = spanMm,
        baseLenMm = lenMm,
        baseHeightMm = heightMm,
        extractedAreaM2 = areaM2,
        extractedAspectRatio = (spanM * spanM) / areaM2
    )
    return AssembledPreviewResult(mesh, hingeMeters, centerMm, flapAreaM2, movingCount)
}

internal fun extractAssemblyMetricsFromParts(parts: List<AssemblyPart>): ImportedCadMetrics? {
    val vis = parts.filter { it.visible }
    if (vis.isEmpty()) return null
    val allMmTris = ArrayList<MeshTri>(vis.sumOf { it.displayTris.size })
    for (p in vis) {
        for (t in p.displayTris) {
            allMmTris.add(MeshTri(transformPartPointMm(t.a, p), transformPartPointMm(t.b, p), transformPartPointMm(t.c, p), p.partTag))
        }
    }
    return finalizeAlignedMeshFromMillimeterTris(allMmTris, "Assembly").importedMetrics
}

internal fun buildSimGeometryFromAssembly(
    parts: List<AssemblyPart>,
    centerMm: Vec3f
): Pair<List<MeshTri>, List<SimMovingSurface>> {
    val vis = parts.filter { it.visible }
    val rigidTrisM = ArrayList<MeshTri>(900)
    val movingSurfaces = ArrayList<SimMovingSurface>()

    for (p in vis) {
        if (p.role.isMoving) {
            val hinge = computePartHingeMm(p)
            val surfTrisM = p.displayTris.map { t ->
                MeshTri(
                    (transformPartPointMm(t.a, p) - centerMm) * 0.001f,
                    (transformPartPointMm(t.b, p) - centerMm) * 0.001f,
                    (transformPartPointMm(t.c, p) - centerMm) * 0.001f,
                    if (p.role.isFlap) 5 else 3
                )
            }
            val lightSurfTris = if (surfTrisM.size > 160) {
                buildSimLightweightTris(AirframeMesh3D(surfTrisM, p.name, 0.25f, 0.25f), maxSimTris = 140)
            } else {
                surfTrisM
            }
            movingSurfaces.add(
                SimMovingSurface(
                    name = p.name,
                    role = p.role,
                    tris = lightSurfTris,
                    hingePivot = (hinge.pivotMm - centerMm) * 0.001f,
                    hingeAxis = hinge.axisUnit,
                    maxDeflectRad = Math.toRadians(p.maxDeflectDeg.toDouble()).toFloat(),
                    invertDeflect = p.invertDeflect
                )
            )
        } else {
            for (t in p.displayTris) {
                rigidTrisM.add(
                    MeshTri(
                        (transformPartPointMm(t.a, p) - centerMm) * 0.001f,
                        (transformPartPointMm(t.b, p) - centerMm) * 0.001f,
                        (transformPartPointMm(t.c, p) - centerMm) * 0.001f,
                        p.partTag
                    )
                )
            }
        }
    }

    val lightRigid = if (rigidTrisM.size > 1050) {
        buildSimLightweightTris(AirframeMesh3D(rigidTrisM, "Rigid", 0.5f, 0.5f), maxSimTris = 1000)
    } else {
        rigidTrisM
    }
    return Pair(lightRigid, movingSurfaces)
}

// ======================= FULL-RESOLUTION BINARY .STL EXPORTER (3D PRINTING) =======================

internal fun exportPartsToBinaryStlUri(
    context: Context,
    uri: Uri,
    parts: List<AssemblyPart>,
    centerOnOrigin: Boolean = false
): Int {
    val active = parts.filter { it.rawMmFloats.size >= 9 }
    if (active.isEmpty()) return 0

    // Calculate optional centering offset (useful when exporting a single part onto a slicer build plate!)
    var offX = 0f; var offY = 0f; var offZ = 0f
    if (centerOnOrigin && active.size == 1) {
        val p = active.first()
        offX = p.posXmm; offY = p.posYmm; offZ = p.posZmm
    }

    val totalTris = active.sumOf { it.rawTriCount }
    context.contentResolver.openOutputStream(uri)?.use { rawOut ->
        BufferedOutputStream(rawOut, 32768).use { bos ->
            // 80-byte STL header
            val header = ByteArray(80)
            val tag = "GS Airframe Lab Binary STL (mm) - ${active.size} part(s)".toByteArray(Charsets.US_ASCII)
            System.arraycopy(tag, 0, header, 0, min(tag.size, 80))
            bos.write(header)

            // 4-byte little-endian triangle count
            val countBuf = ByteBuffer.allocate(4).order(ByteOrder.LITTLE_ENDIAN)
            countBuf.putInt(totalTris)
            bos.write(countBuf.array())

            val triBuf = ByteBuffer.allocate(50).order(ByteOrder.LITTLE_ENDIAN)
            for (part in active) {
                val arr = part.rawMmFloats
                var i = 0
                while (i + 8 < arr.size) {
                    val a0 = transformPartPointMm(Vec3f(arr[i], arr[i + 1], arr[i + 2]), part)
                    val b0 = transformPartPointMm(Vec3f(arr[i + 3], arr[i + 4], arr[i + 5]), part)
                    val c0 = transformPartPointMm(Vec3f(arr[i + 6], arr[i + 7], arr[i + 8]), part)

                    val ax = a0.x - offX; val ay = a0.y - offY; val az = a0.z - offZ
                    val bx = b0.x - offX; val by = b0.y - offY; val bz = b0.z - offZ
                    val cx = c0.x - offX; val cy = c0.y - offY; val cz = c0.z - offZ

                    // Recompute exact outward unit facet normal after scaling/rotation
                    val ux = bx - ax; val uy = by - ay; val uz = bz - az
                    val vx = cx - ax; val vy = cy - ay; val vz = cz - az
                    var nx = uy * vz - uz * vy
                    var ny = uz * vx - ux * vz
                    var nz = ux * vy - uy * vx
                    val nLen = sqrt(nx * nx + ny * ny + nz * nz)
                    if (nLen > 1e-6f) {
                        nx /= nLen; ny /= nLen; nz /= nLen
                    } else {
                        nx = 0f; ny = 1f; nz = 0f
                    }

                    triBuf.clear()
                    triBuf.putFloat(nx); triBuf.putFloat(ny); triBuf.putFloat(nz)
                    triBuf.putFloat(ax); triBuf.putFloat(ay); triBuf.putFloat(az)
                    triBuf.putFloat(bx); triBuf.putFloat(by); triBuf.putFloat(bz)
                    triBuf.putFloat(cx); triBuf.putFloat(cy); triBuf.putFloat(cz)
                    triBuf.putShort(0)
                    bos.write(triBuf.array())
                    i += 9
                }
            }
            bos.flush()
        }
    } ?: return 0

    return totalTris
}

// ======================= CONNECTED-COMPONENT SHELL SPLITTER (1 MERGED MESH -> SEPARATE PARTS) =======================

internal fun splitPartByConnectedIslands(part: AssemblyPart, maxParts: Int = 20): List<AssemblyPart> {
    val arr = part.rawMmFloats
    val nTris = arr.size / 9
    if (nTris < 4) return listOf(part)

    // Transform vertices into current assembly mm first so split parts stay locked in exact positions!
    val worldArr = FloatArray(arr.size)
    var i = 0
    while (i + 2 < arr.size) {
        val wp = transformPartPointMm(Vec3f(arr[i], arr[i + 1], arr[i + 2]), part)
        worldArr[i] = wp.x; worldArr[i + 1] = wp.y; worldArr[i + 2] = wp.z
        i += 3
    }

    // Union-Find across triangles sharing quantized vertices (0.25mm spatial hash tolerance)
    val parent = IntArray(nTris) { it }
    fun find(start: Int): Int {
        var r = start
        while (parent[r] != r) r = parent[r]
        var cur = start
        while (cur != r) {
            val nxt = parent[cur]
            parent[cur] = r
            cur = nxt
        }
        return r
    }
    fun union(a: Int, b: Int) {
        val ra = find(a); val rb = find(b)
        if (ra != rb) parent[ra] = rb
    }

    val invTol = 4.0f // 0.25mm quantization
    val vertOwner = HashMap<Long, Int>(min(nTris * 2, 260_000))
    fun packKey(x: Float, y: Float, z: Float): Long {
        val ix = (round(x * invTol).toLong() + 524_288L) and 0xFFFFFL
        val iy = (round(y * invTol).toLong() + 524_288L) and 0xFFFFFL
        val iz = (round(z * invTol).toLong() + 524_288L) and 0xFFFFFL
        return (ix shl 40) or (iy shl 20) or iz
    }

    for (ti in 0 until nTris) {
        val base = ti * 9
        for (v in 0..2) {
            val k = packKey(worldArr[base + v * 3], worldArr[base + v * 3 + 1], worldArr[base + v * 3 + 2])
            val prev = vertOwner.putIfAbsent(k, ti)
            if (prev != null) union(ti, prev)
        }
    }

    // Group triangles by connected component root
    val compCounts = HashMap<Int, Int>(32)
    for (ti in 0 until nTris) {
        val r = find(ti)
        compCounts[r] = (compCounts[r] ?: 0) + 1
    }
    if (compCounts.size <= 1) return listOf(part)

    val sortedRoots = compCounts.entries.sortedByDescending { it.value }
    val keepCount = min(sortedRoots.size, maxParts)
    val keepSet = HashSet<Int>(keepCount * 2)
    val rootToBucket = HashMap<Int, Int>(sortedRoots.size * 2)
    for (idx in 0 until keepCount) {
        val r = sortedRoots[idx].key
        keepSet.add(r)
        rootToBucket[r] = idx
    }
    val hasMisc = sortedRoots.size > keepCount
    val numBuckets = keepCount + if (hasMisc) 1 else 0
    val bucketBuffers = Array(numBuckets) { bIdx ->
        val estTris = if (bIdx < keepCount) sortedRoots[bIdx].value else 128
        PrimitiveFloatBuffer(estTris * 9)
    }

    for (ti in 0 until nTris) {
        val r = find(ti)
        val bIdx = rootToBucket[r] ?: keepCount
        val base = ti * 9
        bucketBuffers[bIdx].addTri(
            worldArr[base], worldArr[base + 1], worldArr[base + 2],
            worldArr[base + 3], worldArr[base + 4], worldArr[base + 5],
            worldArr[base + 6], worldArr[base + 7], worldArr[base + 8]
        )
    }

    val perPartBudget = (8200 / numBuckets.coerceIn(1, 18)).coerceIn(320, 2000)
    val result = ArrayList<AssemblyPart>(numBuckets)
    for (bIdx in 0 until numBuckets) {
        val wArr = bucketBuffers[bIdx].toTrimmedArray()
        if (wArr.size < 9) continue
        var minX = Float.MAX_VALUE; var maxX = -Float.MAX_VALUE
        var minY = Float.MAX_VALUE; var maxY = -Float.MAX_VALUE
        var minZ = Float.MAX_VALUE; var maxZ = -Float.MAX_VALUE
        var j = 0
        while (j + 2 < wArr.size) {
            val x = wArr[j]; val y = wArr[j + 1]; val z = wArr[j + 2]
            if (x < minX) minX = x; if (x > maxX) maxX = x
            if (y < minY) minY = y; if (y > maxY) maxY = y
            if (z < minZ) minZ = z; if (z > maxZ) maxZ = z
            j += 3
        }
        val cx = (minX + maxX) * 0.5f
        val cy = (minY + maxY) * 0.5f
        val cz = (minZ + maxZ) * 0.5f
        val localArr = FloatArray(wArr.size)
        j = 0
        while (j + 2 < wArr.size) {
            localArr[j] = wArr[j] - cx
            localArr[j + 1] = wArr[j + 1] - cy
            localArr[j + 2] = wArr[j + 2] - cz
            j += 3
        }
        val pMaxExt = max(maxX - minX, max(maxY - minY, maxZ - minZ)).coerceAtLeast(1f)
        val dispTris = decimateWatertightVertexCluster(localArr, minX - cx, minY - cy, minZ - cz, pMaxExt, targetMaxTris = perPartBudget)
        val sideHint = when {
            cx < -22f -> "_L"
            cx > 22f -> "_R"
            else -> ""
        }
        val pName = if (hasMisc && bIdx == keepCount) {
            "${part.name}_SmallParts"
        } else {
            "${part.name}_P${bIdx + 1}$sideHint"
        }
        val pTag = when {
            abs(cx) < 25f -> 1
            else -> 0
        }
        result.add(
            AssemblyPart(
                id = UUID.randomUUID().toString(),
                name = pName,
                rawMmFloats = localArr,
                displayTris = dispTris.map { it.copy(partTag = pTag) },
                basePosMm = Vec3f(cx, cy, cz),
                role = ControlSurfaceRole.FIXED,
                partTag = pTag
            )
        )
    }
    return if (result.size > 1) result else listOf(part)
}
