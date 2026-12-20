@file:OptIn(ExperimentalMaterial3Api::class)

package com.mc01.gcs

import android.content.ContentValues
import android.content.Context
import android.database.sqlite.SQLiteDatabase
import android.graphics.Bitmap
import android.graphics.BitmapFactory
import android.graphics.Color as AndroidColor
import android.net.Uri
import android.os.Build
import android.os.Bundle
import android.os.Environment
import android.os.Handler
import android.os.Looper
import android.provider.MediaStore
import android.provider.OpenableColumns
import android.view.ViewGroup
import android.webkit.WebView
import android.widget.FrameLayout
import androidx.activity.ComponentActivity
import androidx.activity.compose.rememberLauncherForActivityResult
import androidx.activity.compose.setContent
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.animation.AnimatedVisibility
import androidx.compose.animation.fadeIn
import androidx.compose.animation.fadeOut
import androidx.compose.animation.slideInHorizontally
import androidx.compose.animation.slideOutHorizontally
import androidx.compose.foundation.background
import androidx.compose.foundation.layout.*
import androidx.compose.foundation.lazy.LazyColumn
import androidx.compose.foundation.lazy.items
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.CircleShape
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
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.compose.ui.viewinterop.AndroidView
import androidx.compose.ui.zIndex
import com.mc01.gcs.api.*
import okhttp3.OkHttpClient
import okhttp3.Request
import org.osmdroid.config.Configuration
import org.osmdroid.events.MapEventsReceiver
import org.osmdroid.tileprovider.MapTileProviderBasic
import org.osmdroid.tileprovider.modules.OfflineTileProvider
import org.osmdroid.tileprovider.tilesource.OnlineTileSourceBase
import org.osmdroid.tileprovider.tilesource.TileSourceFactory
import org.osmdroid.tileprovider.tilesource.XYTileSource
import org.osmdroid.tileprovider.util.SimpleRegisterReceiver
import org.osmdroid.util.BoundingBox
import org.osmdroid.util.GeoPoint
import org.osmdroid.util.MapTileIndex
import org.osmdroid.views.MapView
import org.osmdroid.views.overlay.MapEventsOverlay
import org.osmdroid.views.overlay.Marker
import org.osmdroid.views.overlay.Polyline
import java.io.File
import java.util.Locale
import java.util.concurrent.Executors
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicInteger
import kotlin.math.*

private const val PREFS_NAME = "mc01_gcs_prefs"
private const val KEY_OFFLINE_MAP_PATH = "offline_map_path"
private const val KEY_OFFLINE_DEM_PATH = "offline_dem_path"
private const val KEY_MAP_LAYER = "map_layer"
private const val KEY_SAT_PROVIDER = "sat_provider"

private enum class MapLayerMode(val label: String) {
    SATELLITE("SAT"),
    STREET("STREET"),
    OFFLINE("OFFLINE")
}

private enum class SatelliteProvider(val label: String, val maxZoom: Int) {
    GOOGLE("Google Sat (Z20)", 20),
    ESRI("Esri Sat (Z17)", 17)
}

private enum class OfflineRadiusOption(val label: String, val radiusKm: Double) {
    R1KM("1 km", 1.0),
    R2KM("2 km", 2.0),
    R4KM("4 km", 4.0)
}

private data class MbTilesInfo(
    val minZoom: Int,
    val maxZoom: Int,
    val centerLat: Double,
    val centerLon: Double,
    val tileCount: Int,
    val format: String,
    val bounds: BoundingBox? = null
)

private val GoogleSatelliteSource: OnlineTileSourceBase = object : OnlineTileSourceBase(
    "GoogleSatellite",
    0,
    20,
    256,
    ".jpg",
    arrayOf(
        "https://mt0.google.com/vt/lyrs=s",
        "https://mt1.google.com/vt/lyrs=s",
        "https://mt2.google.com/vt/lyrs=s",
        "https://mt3.google.com/vt/lyrs=s"
    )
) {
    override fun getTileURLString(pMapTileIndex: Long): String {
        return getBaseUrl() +
            "&x=" + MapTileIndex.getX(pMapTileIndex) +
            "&y=" + MapTileIndex.getY(pMapTileIndex) +
            "&z=" + MapTileIndex.getZoom(pMapTileIndex)
    }
}

private val EsriSatelliteSource: OnlineTileSourceBase = object : OnlineTileSourceBase(
    "EsriWorldImageryZ17",
    0,
    17,
    256,
    ".jpg",
    arrayOf("https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/")
) {
    override fun getTileURLString(pMapTileIndex: Long): String {
        return getBaseUrl() +
            MapTileIndex.getZoom(pMapTileIndex) + "/" +
            MapTileIndex.getY(pMapTileIndex) + "/" +
            MapTileIndex.getX(pMapTileIndex)
    }
}

class MainActivity : ComponentActivity() {

    private val mainHandler = Handler(Looper.getMainLooper())
    private var apiClient = PiApiClient("192.168.4.1:8000")

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)

        val osmdroidBase = File(filesDir, "osmdroid").apply { mkdirs() }
        val osmdroidCache = File(osmdroidBase, "tiles").apply { mkdirs() }
        Configuration.getInstance().apply {
            load(applicationContext, getSharedPreferences("osmdroid", Context.MODE_PRIVATE))
            userAgentValue = "MC01GCS/0.7 ($packageName)"
            osmdroidBasePath = osmdroidBase
            osmdroidTileCache = osmdroidCache
        }

        setContent {
            MaterialTheme(colorScheme = darkColorScheme()) {
                Surface(modifier = Modifier.fillMaxSize()) {
                    Mc01GcsApp(
                        initialClient = apiClient,
                        mainHandler = mainHandler,
                        onClientReplaced = { apiClient = it }
                    )
                }
            }
        }
    }

    override fun onDestroy() {
        apiClient.disconnectTelemetry()
        super.onDestroy()
    }
}

private enum class GcsTab(val label: String) {
    HUD("HUD"),
    MAP("Map"),
    TESTS("Tests"),
    VISION("Vision / S2"),
    SIM3D("3D Sim")
}

@Composable
private fun Mc01GcsApp(
    initialClient: PiApiClient,
    mainHandler: Handler,
    onClientReplaced: (PiApiClient) -> Unit
) {
    val context = LocalContext.current
    val prefs = remember { context.getSharedPreferences(PREFS_NAME, Context.MODE_PRIVATE) }

    val savedOfflineFile = remember {
        prefs.getString(KEY_OFFLINE_MAP_PATH, null)
            ?.let { File(it) }
            ?.takeIf { it.exists() && it.length() > 0L }
    }
    val savedDemFile = remember {
        prefs.getString(KEY_OFFLINE_DEM_PATH, null)
            ?.let { File(it) }
            ?.takeIf { it.exists() && it.length() > 0L }
    }
    val savedSatProvider = remember {
        when (prefs.getString(KEY_SAT_PROVIDER, SatelliteProvider.GOOGLE.name)) {
            SatelliteProvider.ESRI.name -> SatelliteProvider.ESRI
            else -> SatelliteProvider.GOOGLE
        }
    }
    val savedLayerMode = remember {
        val raw = prefs.getString(KEY_MAP_LAYER, null)
        when {
            raw == MapLayerMode.OFFLINE.name && savedOfflineFile != null -> MapLayerMode.OFFLINE
            raw == MapLayerMode.STREET.name -> MapLayerMode.STREET
            savedOfflineFile != null -> MapLayerMode.OFFLINE
            else -> MapLayerMode.SATELLITE
        }
    }

    var apiHost by remember { mutableStateOf("192.168.4.1:8000") }
    var apiClient by remember { mutableStateOf(initialClient) }
    var wsConnected by remember { mutableStateOf(false) }
    var telemetry by remember { mutableStateOf(TelemetryPacket()) }
    var statusMessage by remember { mutableStateOf("Disconnected — connect to Orange Pi Wi-Fi") }
    var selectedTab by remember { mutableStateOf(GcsTab.HUD) }

    // Shared mission & map state across tabs
    var waypoints by remember { mutableStateOf(listOf<Waypoint>()) }
    var mapFileName by remember { mutableStateOf(savedOfflineFile?.name ?: "flight_zone_z18.mbtiles") }
    var demFileName by remember { mutableStateOf(savedDemFile?.name ?: "elevation_z14.mbtiles") }
    var offlineMapFile by remember { mutableStateOf<File?>(savedOfflineFile) }
    var offlineDemFile by remember { mutableStateOf<File?>(savedDemFile) }
    var mapRevision by remember { mutableIntStateOf(0) }
    var mapLayerMode by remember { mutableStateOf(savedLayerMode) }
    var satProvider by remember { mutableStateOf(savedSatProvider) }
    var lastMapCenter by remember { mutableStateOf(GeoPoint(33.8938, 35.5018)) }
    var lastMapZoom by remember { mutableDoubleStateOf(15.0) }

    fun postStatus(msg: String) {
        mainHandler.post { statusMessage = msg }
    }

    fun selectLayerMode(mode: MapLayerMode) {
        mapLayerMode = mode
        prefs.edit().putString(KEY_MAP_LAYER, mode.name).apply()
    }

    fun selectSatProvider(provider: SatelliteProvider) {
        satProvider = provider
        prefs.edit().putString(KEY_SAT_PROVIDER, provider.name).apply()
    }

    fun activateOfflineFile(file: File) {
        offlineMapFile = file
        mapFileName = file.name
        mapLayerMode = MapLayerMode.OFFLINE
        mapRevision += 1
        prefs.edit()
            .putString(KEY_OFFLINE_MAP_PATH, file.absolutePath)
            .putString(KEY_MAP_LAYER, MapLayerMode.OFFLINE.name)
            .apply()
    }

    fun activateDemFile(file: File) {
        offlineDemFile = file
        demFileName = file.name
        mapRevision += 1
        prefs.edit()
            .putString(KEY_OFFLINE_DEM_PATH, file.absolutePath)
            .apply()
    }

    fun reconnect(host: String) {
        val cleanHost = host.trim().removePrefix("http://").removePrefix("ws://").trimEnd('/')
        if (cleanHost.isEmpty()) return
        apiClient.disconnectTelemetry()
        val next = PiApiClient(cleanHost)
        apiClient = next
        onClientReplaced(next)
        postStatus("Connecting to $cleanHost...")
        next.connectTelemetry(
            onPacket = { pkt -> mainHandler.post { telemetry = pkt } },
            onStateChange = { connected ->
                mainHandler.post {
                    wsConnected = connected
                    statusMessage = if (connected) "Connected to $cleanHost" else "Telemetry disconnected"
                }
            }
        )
    }

    LaunchedEffect(Unit) {
        reconnect(apiHost)
    }

    Column(modifier = Modifier.fillMaxSize()) {
        TopStatusBar(
            wsConnected = wsConnected,
            telemetry = telemetry,
            onStopAll = {
                apiClient.stopTests { ok, body ->
                    postStatus(if (ok) "All tests stopped" else "Stop failed: $body")
                }
            },
            modifier = Modifier.zIndex(20f)
        )

        TabRow(
            selectedTabIndex = selectedTab.ordinal,
            modifier = Modifier.zIndex(20f)
        ) {
            GcsTab.entries.forEach { tab ->
                val icon = when (tab) {
                    GcsTab.HUD -> Icons.Default.Dashboard
                    GcsTab.MAP -> Icons.Default.Map
                    GcsTab.TESTS -> Icons.Default.Build
                    GcsTab.VISION -> Icons.Default.Videocam
                    GcsTab.SIM3D -> Icons.Default.Flight
                }
                Tab(
                    selected = selectedTab == tab,
                    onClick = { selectedTab = tab },
                    modifier = Modifier.height(36.dp)
                ) {
                    Row(
                        verticalAlignment = Alignment.CenterVertically,
                        horizontalArrangement = Arrangement.spacedBy(4.dp)
                    ) {
                        Icon(icon, contentDescription = tab.label, modifier = Modifier.size(15.dp))
                        Text(tab.label, fontSize = 12.sp, maxLines = 1)
                    }
                }
            }
        }

        Box(
            modifier = Modifier
                .weight(1f)
                .fillMaxWidth()
                .clipToBounds()
                .padding(if (selectedTab == GcsTab.MAP) 0.dp else 6.dp)
        ) {
            when (selectedTab) {
                GcsTab.HUD -> HudTab(
                    host = apiHost,
                    onHostChange = { apiHost = it },
                    wsConnected = wsConnected,
                    telemetry = telemetry,
                    onConnect = { reconnect(apiHost) },
                    onDisconnect = {
                        apiClient.disconnectTelemetry()
                        wsConnected = false
                        postStatus("Disconnected manually")
                    }
                )

                GcsTab.MAP -> MapTab(
                    apiClient = apiClient,
                    mainHandler = mainHandler,
                    telemetry = telemetry,
                    waypoints = waypoints,
                    onWaypointsChange = { waypoints = it },
                    mapFileName = mapFileName,
                    onMapFileNameChange = { mapFileName = it },
                    demFileName = demFileName,
                    onDemFileNameChange = { demFileName = it },
                    offlineMapFile = offlineMapFile,
                    offlineDemFile = offlineDemFile,
                    mapRevision = mapRevision,
                    mapLayerMode = mapLayerMode,
                    satProvider = satProvider,
                    onSelectLayerMode = ::selectLayerMode,
                    onSelectSatProvider = ::selectSatProvider,
                    onOfflineMapLoaded = ::activateOfflineFile,
                    onOfflineDemLoaded = ::activateDemFile,
                    initialCenter = lastMapCenter,
                    initialZoom = lastMapZoom,
                    onViewportSaved = { center, zoom ->
                        lastMapCenter = center
                        lastMapZoom = zoom
                    },
                    onStatus = ::postStatus
                )

                GcsTab.TESTS -> TestsTab(
                    apiClient = apiClient,
                    armed = telemetry.fc.armed,
                    onStatus = ::postStatus
                )

                GcsTab.VISION -> VisionStage2Tab(
                    apiClient = apiClient,
                    mainHandler = mainHandler,
                    telemetry = telemetry,
                    isTabVisible = true,
                    onStatus = ::postStatus
                )

                GcsTab.SIM3D -> Sim3DTab(
                    apiClient = apiClient,
                    mainHandler = mainHandler,
                    telemetry = telemetry,
                    waypoints = waypoints,
                    offlineMapFile = offlineMapFile,
                    offlineDemFile = offlineDemFile,
                    mapRevision = mapRevision,
                    onLoadDemoWaypoints = {
                        val c = lastMapCenter
                        waypoints = listOf(
                            Waypoint(0, c.latitude, c.longitude, 75, "NAV"),
                            Waypoint(1, c.latitude + 0.0022, c.longitude + 0.0014, 95, "NAV"),
                            Waypoint(2, c.latitude + 0.0020, c.longitude + 0.0042, 85, "STAGE2_HANDOFF"),
                            Waypoint(3, c.latitude - 0.0005, c.longitude + 0.0028, 70, "NAV")
                        )
                        postStatus("Loaded 4-point demo route for 3D Sim")
                    },
                    onStatus = ::postStatus
                )
            }
        }

        Surface(
            color = MaterialTheme.colorScheme.surfaceVariant,
            modifier = Modifier.fillMaxWidth().zIndex(20f)
        ) {
            Text(
                text = statusMessage,
                style = MaterialTheme.typography.bodySmall,
                maxLines = 1,
                modifier = Modifier.padding(horizontal = 12.dp, vertical = 3.dp)
            )
        }
    }
}

@Composable
private fun TopStatusBar(
    wsConnected: Boolean,
    telemetry: TelemetryPacket,
    onStopAll: () -> Unit,
    modifier: Modifier = Modifier
) {
    val fc = telemetry.fc
    val pi = telemetry.pi
    Surface(color = MaterialTheme.colorScheme.surfaceVariant, modifier = modifier.fillMaxWidth()) {
        Row(
            modifier = Modifier
                .fillMaxWidth()
                .padding(horizontal = 12.dp, vertical = 4.dp),
            verticalAlignment = Alignment.CenterVertically,
            horizontalArrangement = Arrangement.spacedBy(12.dp)
        ) {
            Box(
                modifier = Modifier
                    .size(10.dp)
                    .clip(CircleShape)
                    .background(if (wsConnected) Color(0xFF4CAF50) else Color(0xFFE53935))
            )
            Text("MC-01 GCS", fontWeight = FontWeight.Bold, fontSize = 14.sp)

            val armColor = if (fc.armed) Color(0xFFD32F2F) else Color(0xFF2E7D32)
            Surface(color = armColor, shape = CircleShape) {
                Text(
                    text = if (fc.armed) "ARMED" else "DISARMED",
                    color = Color.White,
                    fontSize = 11.sp,
                    fontWeight = FontWeight.Bold,
                    modifier = Modifier.padding(horizontal = 8.dp, vertical = 1.dp)
                )
            }

            Text("Mode: ${fc.mode}", fontSize = 12.sp)
            Text("VBAT: ${fmt(fc.vbat, 2)} V", fontSize = 12.sp)
            Text("GPS: ${fc.sats} sats", fontSize = 12.sp)
            Text("Stage: ${pi.stage}", fontSize = 12.sp, fontWeight = FontWeight.Medium)

            Spacer(modifier = Modifier.weight(1f))

            Button(
                onClick = onStopAll,
                colors = ButtonDefaults.buttonColors(containerColor = Color(0xFFC62828)),
                contentPadding = PaddingValues(horizontal = 12.dp, vertical = 2.dp),
                modifier = Modifier.height(28.dp)
            ) {
                Icon(Icons.Default.Stop, contentDescription = "Stop", modifier = Modifier.size(15.dp))
                Spacer(Modifier.width(4.dp))
                Text("STOP", fontSize = 11.sp, fontWeight = FontWeight.Bold)
            }
        }
    }
}

@Composable
private fun HudTab(
    host: String,
    onHostChange: (String) -> Unit,
    wsConnected: Boolean,
    telemetry: TelemetryPacket,
    onConnect: () -> Unit,
    onDisconnect: () -> Unit
) {
    val fc = telemetry.fc
    val pi = telemetry.pi

    Column(
        modifier = Modifier
            .fillMaxSize()
            .verticalScroll(rememberScrollState()),
        verticalArrangement = Arrangement.spacedBy(8.dp)
    ) {
        Card(modifier = Modifier.fillMaxWidth()) {
            Row(
                modifier = Modifier
                    .fillMaxWidth()
                    .padding(10.dp),
                verticalAlignment = Alignment.CenterVertically,
                horizontalArrangement = Arrangement.spacedBy(8.dp)
            ) {
                OutlinedTextField(
                    value = host,
                    onValueChange = onHostChange,
                    label = { Text("Orange Pi Host:Port") },
                    singleLine = true,
                    modifier = Modifier.weight(1f)
                )
                Button(onClick = onConnect) {
                    Text(if (wsConnected) "Reconnect" else "Connect")
                }
                OutlinedButton(onClick = onDisconnect, enabled = wsConnected) {
                    Text("Disconnect")
                }
            }
        }

        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.spacedBy(8.dp)
        ) {
            Card(modifier = Modifier.weight(1f)) {
                Column(modifier = Modifier.padding(10.dp), verticalArrangement = Arrangement.spacedBy(4.dp)) {
                    Text("CoreWing F405 (FC)", fontWeight = FontWeight.Bold, fontSize = 15.sp)
                    HorizontalDivider(modifier = Modifier.padding(vertical = 2.dp))
                    MetricRow("FC Link", if (fc.connected) "Online" else "Offline")
                    MetricRow("Armed", if (fc.armed) "YES" else "No")
                    MetricRow("Flight Mode", fc.mode)
                    MetricRow("Battery", "${fmt(fc.vbat, 2)} V")
                    MetricRow("Roll / Pitch / Yaw", "${fmt(fc.roll, 1)}° / ${fmt(fc.pitch, 1)}° / ${fmt(fc.yaw, 1)}°")
                    MetricRow("Baro Alt", "${fmt(fc.baro_alt, 1)} m")
                    MetricRow("GPS Fix / Sats", "Fix ${fc.gps_fix} (${fc.sats})")
                    MetricRow("Position", "${fmt(fc.lat, 6)}, ${fmt(fc.lon, 6)}")
                }
            }

            Card(modifier = Modifier.weight(1f)) {
                Column(modifier = Modifier.padding(10.dp), verticalArrangement = Arrangement.spacedBy(4.dp)) {
                    Text("Orange Pi Zero 3W", fontWeight = FontWeight.Bold, fontSize = 15.sp)
                    HorizontalDivider(modifier = Modifier.padding(vertical = 2.dp))
                    MetricRow("Active Stage", pi.stage)
                    MetricRow("CPU Temp", "${fmt(pi.cpu_temp, 1)} °C")
                    MetricRow("Free Storage", "${pi.storage_free_mb} MB")
                    MetricRow("Stage 1 Match Conf", fmt(pi.stage1_match_conf, 2))
                    MetricRow("Stage 2 FPS", fmt(pi.stage2_fps, 1))
                    MetricRow("Active Model", pi.active_model.ifEmpty { "None" })
                }
            }
        }
    }
}

@Composable
private fun MetricRow(label: String, value: String) {
    Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
        Text(label, style = MaterialTheme.typography.bodySmall, color = MaterialTheme.colorScheme.onSurfaceVariant)
        Text(value, style = MaterialTheme.typography.bodyMedium, fontWeight = FontWeight.Medium)
    }
}

@Composable
private fun MapTab(
    apiClient: PiApiClient,
    mainHandler: Handler,
    telemetry: TelemetryPacket,
    waypoints: List<Waypoint>,
    onWaypointsChange: (List<Waypoint>) -> Unit,
    mapFileName: String,
    onMapFileNameChange: (String) -> Unit,
    demFileName: String,
    onDemFileNameChange: (String) -> Unit,
    offlineMapFile: File?,
    offlineDemFile: File?,
    mapRevision: Int,
    mapLayerMode: MapLayerMode,
    satProvider: SatelliteProvider,
    onSelectLayerMode: (MapLayerMode) -> Unit,
    onSelectSatProvider: (SatelliteProvider) -> Unit,
    onOfflineMapLoaded: (File) -> Unit,
    onOfflineDemLoaded: (File) -> Unit,
    initialCenter: GeoPoint,
    initialZoom: Double,
    onViewportSaved: (GeoPoint, Double) -> Unit,
    onStatus: (String) -> Unit
) {
    val context = LocalContext.current
    var cruiseAltText by remember { mutableStateOf("80") }
    var nextAction by remember { mutableStateOf("NAV") }
    var syncToFc by remember { mutableStateOf(true) }
    var includeDemOnSave by remember { mutableStateOf(true) }
    var mergeOfflineAreas by remember { mutableStateOf(true) }
    var saveRadius by remember { mutableStateOf(OfflineRadiusOption.R2KM) }
    var mapViewRef by remember { mutableStateOf<MapView?>(null) }
    var appliedLayerKey by remember { mutableStateOf("") }
    var isSidePanelOpen by remember { mutableStateOf(false) }
    var panelSection by remember { mutableIntStateOf(0) } // 0 = Waypoints, 1 = Settings/DEM
    var waypointPendingDelete by remember { mutableStateOf<Waypoint?>(null) }
    var isDownloading by remember { mutableStateOf(false) }
    var downloadProgressText by remember { mutableStateOf("") }
    var pendingRecenterToOffline by remember { mutableStateOf(false) }
    var offlineCoverageBounds by remember { mutableStateOf<BoundingBox?>(null) }

    val latestWaypoints by rememberUpdatedState(waypoints)
    val latestCruiseAlt by rememberUpdatedState(cruiseAltText)
    val latestNextAction by rememberUpdatedState(nextAction)
    val latestOnWaypointsChange by rememberUpdatedState(onWaypointsChange)
    val latestDemFile by rememberUpdatedState(offlineDemFile)

    LaunchedEffect(offlineMapFile, mapRevision) {
        offlineCoverageBounds = offlineMapFile?.let { f ->
            runCatching { inspectMbTiles(f).bounds }.getOrNull()
        }
    }

    fun removeWaypointAt(seqToRemove: Int) {
        val updated = latestWaypoints
            .filterNot { it.seq == seqToRemove }
            .mapIndexed { idx, item -> item.copy(seq = idx) }
        latestOnWaypointsChange(updated)
        onStatus("Removed WP$seqToRemove (${updated.size} remaining)")
    }

    fun computeExpandedBounds(mv: MapView): BoundingBox {
        val bb = mv.boundingBox
        val centerLat = mv.mapCenter.latitude
        val centerLon = mv.mapCenter.longitude
        val degLat = saveRadius.radiusKm / 111.32
        val degLon = saveRadius.radiusKm / (111.32 * cos(Math.toRadians(centerLat)).coerceAtLeast(0.15))

        var north = max(bb.latNorth, centerLat + degLat)
        var south = min(bb.latSouth, centerLat - degLat)
        var east = max(bb.lonEast, centerLon + degLon)
        var west = min(bb.lonWest, centerLon - degLon)

        // Automatically include all placed waypoints + 300 m margin
        val wpMarginLat = 0.30 / 111.32
        val wpMarginLon = 0.30 / (111.32 * cos(Math.toRadians(centerLat)).coerceAtLeast(0.15))
        for (wp in latestWaypoints) {
            north = max(north, wp.lat + wpMarginLat)
            south = min(south, wp.lat - wpMarginLat)
            east = max(east, wp.lon + wpMarginLon)
            west = min(west, wp.lon - wpMarginLon)
        }
        return BoundingBox(north, east, south, west)
    }

    val mbtilesPicker = rememberLauncherForActivityResult(ActivityResultContracts.OpenDocument()) { uri ->
        if (uri != null) {
            onStatus("Importing offline .mbtiles map...")
            copyUriToAppFileAsync(context, uri, "maps", mainHandler, forceExtension = ".mbtiles") { file, err ->
                if (file != null) {
                    val info = runCatching { inspectMbTiles(file) }.getOrNull()
                    if (info == null) {
                        file.delete()
                        onStatus("Invalid .mbtiles file (no tiles table found)")
                    } else {
                        pendingRecenterToOffline = true
                        onOfflineMapLoaded(file)
                        onStatus("Offline map ready: ${file.name} (Z${info.minZoom}-${info.maxZoom}, ${info.tileCount} tiles)")
                    }
                } else {
                    onStatus("Failed to load map: $err")
                }
            }
        }
    }

    val demPicker = rememberLauncherForActivityResult(ActivityResultContracts.OpenDocument()) { uri ->
        if (uri != null) {
            onStatus("Importing DEM .mbtiles...")
            copyUriToAppFileAsync(context, uri, "dems", mainHandler, forceExtension = ".mbtiles") { file, err ->
                if (file != null) {
                    val info = runCatching { inspectMbTiles(file) }.getOrNull()
                    if (info == null) {
                        file.delete()
                        onStatus("Invalid DEM .mbtiles file")
                    } else {
                        onOfflineDemLoaded(file)
                        onStatus("DEM loaded: ${file.name} (Z${info.minZoom}-${info.maxZoom}, ${info.tileCount} tiles)")
                    }
                } else {
                    onStatus("Failed to load DEM: $err")
                }
            }
        }
    }

    fun startDemOnlyDownload() {
        val mv = mapViewRef
        if (mv == null) {
            onStatus("Map is still loading")
            return
        }
        val expanded = computeExpandedBounds(mv)
        val mergeTarget = if (mergeOfflineAreas) offlineDemFile else null
        isDownloading = true
        downloadProgressText = "DEM..."
        onStatus("Downloading AWS Terrarium DEM (${saveRadius.label} radius, Z12-Z14)...")
        downloadTerrariumDemToMbTilesAsync(
            context = context,
            bounds = expanded,
            mergeIntoFile = mergeTarget,
            mainHandler = mainHandler,
            onProgress = { done, total ->
                downloadProgressText = "DEM $done/$total"
                onStatus("Downloading DEM tiles: $done / $total")
            },
            onComplete = { file, info, err ->
                isDownloading = false
                downloadProgressText = ""
                if (file != null && info != null) {
                    onOfflineDemLoaded(file)
                    onStatus("DEM saved: ${file.name} (Z${info.minZoom}-${info.maxZoom}, ${info.tileCount} tiles)")
                } else {
                    onStatus("DEM download failed: ${err ?: "unknown error"}")
                }
            }
        )
    }

    fun startOfflineAreaDownload(forceNewFile: Boolean = false) {
        val mv = mapViewRef
        if (mv == null) {
            onStatus("Map is still loading")
            return
        }
        val expanded = computeExpandedBounds(mv)
        val mergeSatTarget = if (mergeOfflineAreas && !forceNewFile) offlineMapFile else null
        val mergeDemTarget = if (mergeOfflineAreas && !forceNewFile) offlineDemFile else null
        isDownloading = true
        downloadProgressText = "SAT..."
        onStatus("Saving ${saveRadius.label} radius ${satProvider.label} area...")

        val viewCenterLat = mv.mapCenter.latitude
        val viewCenterLon = mv.mapCenter.longitude
        val currentViewBounds = mv.boundingBox
        val currentWps = latestWaypoints.toList()
        downloadSatelliteAreaToMbTilesAsync(
            context = context,
            outerBounds = expanded,
            viewBounds = currentViewBounds,
            centerLat = viewCenterLat,
            centerLon = viewCenterLon,
            waypoints = currentWps,
            provider = satProvider,
            mergeIntoFile = mergeSatTarget,
            mainHandler = mainHandler,
            onProgress = { done, total ->
                downloadProgressText = "SAT $done/$total"
                onStatus("Saving ${saveRadius.label} satellite area: $done / $total tiles")
            },
            onComplete = { satFile, satInfo, satErr ->
                if (satFile == null || satInfo == null) {
                    isDownloading = false
                    downloadProgressText = ""
                    onStatus("Offline download failed: ${satErr ?: "unknown error"}")
                    return@downloadSatelliteAreaToMbTilesAsync
                }

                pendingRecenterToOffline = false
                onOfflineMapLoaded(satFile)

                if (!includeDemOnSave) {
                    isDownloading = false
                    downloadProgressText = ""
                    onStatus("Saved ${saveRadius.label} area: Z${satInfo.minZoom}-${satInfo.maxZoom} (${satInfo.tileCount} tiles total)")
                    return@downloadSatelliteAreaToMbTilesAsync
                }

                downloadProgressText = "DEM..."
                onStatus("Satellite saved! Downloading matching DEM (Z12-Z14)...")
                downloadTerrariumDemToMbTilesAsync(
                    context = context,
                    bounds = expanded,
                    mergeIntoFile = mergeDemTarget,
                    mainHandler = mainHandler,
                    onProgress = { done, total ->
                        downloadProgressText = "DEM $done/$total"
                        onStatus("Saving DEM tiles: $done / $total")
                    },
                    onComplete = { demFile, demInfo, demErr ->
                        isDownloading = false
                        downloadProgressText = ""
                        if (demFile != null && demInfo != null) {
                            onOfflineDemLoaded(demFile)
                            onStatus(
                                "Saved ${saveRadius.label} SAT (Z${satInfo.minZoom}-${satInfo.maxZoom}, ${satInfo.tileCount} tiles) + DEM (${demInfo.tileCount} tiles)"
                            )
                        } else {
                            onStatus("Satellite saved, but DEM failed: ${demErr ?: "error"}")
                        }
                    }
                )
            }
        )
    }

    waypointPendingDelete?.let { targetWp ->
        AlertDialog(
            onDismissRequest = { waypointPendingDelete = null },
            title = { Text("Remove WP${targetWp.seq}?") },
            text = {
                Text(
                    "${fmt(targetWp.lat, 5)}, ${fmt(targetWp.lon, 5)}\nAlt: ${targetWp.alt_m} m • Action: ${targetWp.action}"
                )
            },
            confirmButton = {
                Button(
                    onClick = {
                        removeWaypointAt(targetWp.seq)
                        waypointPendingDelete = null
                    },
                    colors = ButtonDefaults.buttonColors(containerColor = Color(0xFFC62828))
                ) {
                    Text("Remove")
                }
            },
            dismissButton = {
                OutlinedButton(onClick = { waypointPendingDelete = null }) {
                    Text("Cancel")
                }
            }
        )
    }

    // Full-screen Map container with strict native + Compose clipping and expandable side drawer
    Box(
        modifier = Modifier
            .fillMaxSize()
            .clipToBounds()
    ) {
        AndroidView(
            modifier = Modifier
                .fillMaxSize()
                .clipToBounds(),
            factory = { ctx ->
                val container = FrameLayout(ctx).apply {
                    clipChildren = true
                    clipToPadding = true
                    clipToOutline = true
                }
                val mv = MapView(ctx).apply {
                    layoutParams = FrameLayout.LayoutParams(
                        ViewGroup.LayoutParams.MATCH_PARENT,
                        ViewGroup.LayoutParams.MATCH_PARENT
                    )
                    isTilesScaledToDpi = true
                    setTileSource(if (satProvider == SatelliteProvider.ESRI) EsriSatelliteSource else GoogleSatelliteSource)
                    setMultiTouchControls(true)
                    controller.setZoom(initialZoom)
                    controller.setCenter(initialCenter)
                    val tapOverlay = MapEventsOverlay(object : MapEventsReceiver {
                        override fun singleTapConfirmedHelper(p: GeoPoint?): Boolean {
                            if (p != null) {
                                val alt = latestCruiseAlt.toIntOrNull() ?: 80
                                val updated = latestWaypoints + Waypoint(
                                    seq = latestWaypoints.size,
                                    lat = p.latitude,
                                    lon = p.longitude,
                                    alt_m = alt,
                                    action = latestNextAction
                                )
                                latestOnWaypointsChange(updated)
                                val demElev = latestDemFile?.let { f ->
                                    runCatching { queryTerrariumElevationMeters(f, p.latitude, p.longitude) }.getOrNull()
                                }
                                val elevSuffix = if (demElev != null) " • Ground ${demElev.roundToInt()}m MSL" else ""
                                onStatus("Added WP${updated.lastIndex} (${fmt(p.latitude, 5)}, ${fmt(p.longitude, 5)})$elevSuffix")
                            }
                            return true
                        }

                        override fun longPressHelper(p: GeoPoint?): Boolean = false
                    })
                    overlays.add(tapOverlay)
                    onResume()
                }
                container.addView(mv)
                mapViewRef = mv
                container
            },
            update = { container ->
                val mapView = (container.getChildAt(0) as? MapView) ?: return@AndroidView
                val effectiveMode = if (mapLayerMode == MapLayerMode.OFFLINE && offlineMapFile == null) {
                    MapLayerMode.SATELLITE
                } else {
                    mapLayerMode
                }
                val desiredKey = "${effectiveMode.name}:${satProvider.name}:${offlineMapFile?.absolutePath ?: "NONE"}:$mapRevision"
                if (desiredKey != appliedLayerKey) {
                    appliedLayerKey = desiredKey
                    mapView.isTilesScaledToDpi = true
                    when (effectiveMode) {
                        MapLayerMode.SATELLITE -> {
                            val src = if (satProvider == SatelliteProvider.ESRI) EsriSatelliteSource else GoogleSatelliteSource
                            mapView.setTileProvider(MapTileProviderBasic(context, src))
                            mapView.setTileSource(src)
                            mapView.setUseDataConnection(true)
                            mapView.minZoomLevel = 2.0
                            mapView.maxZoomLevel = satProvider.maxZoom.toDouble()
                            if (mapView.zoomLevelDouble > satProvider.maxZoom) {
                                mapView.controller.setZoom(satProvider.maxZoom.toDouble())
                            }
                        }

                        MapLayerMode.STREET -> {
                            mapView.setTileProvider(MapTileProviderBasic(context, TileSourceFactory.MAPNIK))
                            mapView.setTileSource(TileSourceFactory.MAPNIK)
                            mapView.setUseDataConnection(true)
                            mapView.minZoomLevel = 2.0
                            mapView.maxZoomLevel = 19.0
                        }

                        MapLayerMode.OFFLINE -> {
                            val mapFile = offlineMapFile
                            if (mapFile != null) {
                                runCatching {
                                    val info = inspectMbTiles(mapFile)
                                    val ext = if (info.format.equals("png", ignoreCase = true)) ".png" else ".jpg"
                                    val offlineSource = XYTileSource(
                                        "OfflineMBTiles_${mapFile.name}_$mapRevision",
                                        info.minZoom,
                                        info.maxZoom,
                                        256,
                                        ext,
                                        arrayOf("")
                                    )
                                    val provider = OfflineTileProvider(
                                        SimpleRegisterReceiver(context),
                                        arrayOf(mapFile)
                                    )
                                    mapView.setUseDataConnection(false)
                                    mapView.setTileProvider(provider)
                                    mapView.setTileSource(offlineSource)
                                    val allowMaxZoom = max(info.maxZoom + 2, 20).coerceAtMost(21).toDouble()
                                    mapView.minZoomLevel = min(info.minZoom, 13).toDouble()
                                    mapView.maxZoomLevel = allowMaxZoom

                                    val curZoom = mapView.zoomLevelDouble
                                    val targetZoom = curZoom.coerceIn(info.minZoom.toDouble(), allowMaxZoom)
                                    if (pendingRecenterToOffline || curZoom < info.minZoom || curZoom > info.maxZoom) {
                                        mapView.controller.setZoom(targetZoom)
                                    }
                                    if (pendingRecenterToOffline) {
                                        mapView.controller.setCenter(GeoPoint(info.centerLat, info.centerLon))
                                        pendingRecenterToOffline = false
                                    }
                                }.onFailure { err ->
                                    onStatus("Offline .mbtiles error: ${err.message}")
                                }
                            }
                        }
                    }
                }

                val tapOverlay = mapView.overlays.firstOrNull { it is MapEventsOverlay }
                mapView.overlays.clear()
                if (tapOverlay != null) mapView.overlays.add(tapOverlay)

                // Draw saved offline area footprint box so user always knows coverage bounds
                offlineCoverageBounds?.let { b ->
                    val boxLine = Polyline().apply {
                        setPoints(
                            listOf(
                                GeoPoint(b.latNorth, b.lonWest),
                                GeoPoint(b.latNorth, b.lonEast),
                                GeoPoint(b.latSouth, b.lonEast),
                                GeoPoint(b.latSouth, b.lonWest),
                                GeoPoint(b.latNorth, b.lonWest)
                            )
                        )
                        outlinePaint.color = AndroidColor.argb(170, 255, 213, 79)
                        outlinePaint.strokeWidth = 3.5f
                    }
                    mapView.overlays.add(boxLine)
                }

                if (waypoints.size >= 2) {
                    val route = Polyline().apply {
                        setPoints(waypoints.map { GeoPoint(it.lat, it.lon) })
                        outlinePaint.color = AndroidColor.CYAN
                        outlinePaint.strokeWidth = 6f
                    }
                    mapView.overlays.add(route)
                }

                waypoints.forEach { wp ->
                    val marker = Marker(mapView).apply {
                        position = GeoPoint(wp.lat, wp.lon)
                        title = "WP${wp.seq} • ${wp.action} • ${wp.alt_m}m"
                        setAnchor(Marker.ANCHOR_CENTER, Marker.ANCHOR_BOTTOM)
                        setOnMarkerClickListener { _, _ ->
                            waypointPendingDelete = wp
                            true
                        }
                    }
                    mapView.overlays.add(marker)
                }

                if (telemetry.fc.gps_fix >= 2 && (telemetry.fc.lat != 0.0 || telemetry.fc.lon != 0.0)) {
                    val plane = Marker(mapView).apply {
                        position = GeoPoint(telemetry.fc.lat, telemetry.fc.lon)
                        title = "MC-01 (${fmt(telemetry.fc.baro_alt, 1)}m)"
                        rotation = (-telemetry.fc.yaw).toFloat()
                        setAnchor(Marker.ANCHOR_CENTER, Marker.ANCHOR_CENTER)
                    }
                    mapView.overlays.add(plane)
                }
                mapView.invalidate()
            }
        )

        DisposableEffect(Unit) {
            onDispose {
                mapViewRef?.let { mv ->
                    val c = mv.mapCenter
                    onViewportSaved(GeoPoint(c.latitude, c.longitude), mv.zoomLevelDouble)
                    mv.onPause()
                    mv.onDetach()
                }
            }
        }

        // Top-Left Floating Layer Switcher (SAT / STREET / OFFLINE) + Save Radius Area
        Surface(
            color = Color(0xD9121212),
            shape = RoundedCornerShape(10.dp),
            modifier = Modifier
                .align(Alignment.TopStart)
                .padding(8.dp)
                .zIndex(5f)
        ) {
            Row(
                modifier = Modifier.padding(horizontal = 6.dp, vertical = 3.dp),
                verticalAlignment = Alignment.CenterVertically,
                horizontalArrangement = Arrangement.spacedBy(4.dp)
            ) {
                MapLayerMode.entries.forEach { mode ->
                    val enabled = mode != MapLayerMode.OFFLINE || offlineMapFile != null
                    FilterChip(
                        selected = mapLayerMode == mode,
                        enabled = enabled,
                        onClick = {
                            if (mode == MapLayerMode.OFFLINE && offlineMapFile != null) {
                                pendingRecenterToOffline = false
                            }
                            onSelectLayerMode(mode)
                            onStatus(
                                when (mode) {
                                    MapLayerMode.SATELLITE -> "Layer: ${satProvider.label}"
                                    MapLayerMode.STREET -> "Layer: Street map"
                                    MapLayerMode.OFFLINE -> "Layer: Offline .mbtiles (${offlineMapFile?.name ?: "none"})"
                                }
                            )
                        },
                        label = { Text(mode.label, fontSize = 10.sp) },
                        modifier = Modifier.height(26.dp)
                    )
                }
                FilledTonalButton(
                    onClick = { startOfflineAreaDownload(forceNewFile = false) },
                    enabled = !isDownloading && mapLayerMode != MapLayerMode.OFFLINE,
                    contentPadding = PaddingValues(horizontal = 8.dp, vertical = 0.dp),
                    modifier = Modifier.height(26.dp)
                ) {
                    Icon(Icons.Default.Download, contentDescription = "Save Offline", modifier = Modifier.size(13.dp))
                    Spacer(Modifier.width(3.dp))
                    Text(
                        if (isDownloading) downloadProgressText.ifEmpty { "..." }
                        else "Save ${saveRadius.label}",
                        fontSize = 10.sp,
                        maxLines = 1
                    )
                }
            }
        }

        // Bottom-Left Recenter FAB + Quick Undo when side panel is collapsed
        Row(
            modifier = Modifier
                .align(Alignment.BottomStart)
                .padding(10.dp)
                .zIndex(5f),
            horizontalArrangement = Arrangement.spacedBy(6.dp),
            verticalAlignment = Alignment.CenterVertically
        ) {
            SmallFloatingActionButton(
                onClick = {
                    val fc = telemetry.fc
                    if (fc.lat != 0.0 || fc.lon != 0.0) {
                        mapViewRef?.controller?.animateTo(GeoPoint(fc.lat, fc.lon))
                    } else if (offlineMapFile != null) {
                        val info = runCatching { inspectMbTiles(offlineMapFile) }.getOrNull()
                        if (info != null) {
                            mapViewRef?.controller?.animateTo(GeoPoint(info.centerLat, info.centerLon))
                            mapViewRef?.controller?.setZoom(info.minZoom.coerceAtLeast(14).toDouble())
                            onStatus("Centered on offline map (Z${info.minZoom}-${info.maxZoom})")
                        }
                    } else {
                        onStatus("No valid aircraft coordinates yet")
                    }
                }
            ) {
                Icon(Icons.Default.MyLocation, contentDescription = "Center on aircraft or offline map")
            }

            if (!isSidePanelOpen && waypoints.isNotEmpty()) {
                FilledTonalButton(
                    onClick = {
                        val removedSeq = waypoints.last().seq
                        onWaypointsChange(waypoints.dropLast(1))
                        onStatus("Undid WP$removedSeq")
                    },
                    contentPadding = PaddingValues(horizontal = 10.dp, vertical = 4.dp),
                    modifier = Modifier.height(34.dp)
                ) {
                    Icon(Icons.Default.Undo, contentDescription = "Undo", modifier = Modifier.size(15.dp))
                    Spacer(Modifier.width(4.dp))
                    Text("Undo WP", fontSize = 11.sp)
                }
            }
        }

        // Top-Right Floating Expand Button (shown when side panel is collapsed)
        if (!isSidePanelOpen) {
            Surface(
                color = Color(0xE61A202C),
                shape = RoundedCornerShape(10.dp),
                modifier = Modifier
                    .align(Alignment.TopEnd)
                    .padding(8.dp)
                    .zIndex(6f)
            ) {
                Row(
                    modifier = Modifier.padding(horizontal = 6.dp, vertical = 3.dp),
                    verticalAlignment = Alignment.CenterVertically,
                    horizontalArrangement = Arrangement.spacedBy(4.dp)
                ) {
                    FilledTonalButton(
                        onClick = {
                            panelSection = 0
                            isSidePanelOpen = true
                        },
                        contentPadding = PaddingValues(horizontal = 10.dp, vertical = 2.dp),
                        modifier = Modifier.height(28.dp)
                    ) {
                        Icon(Icons.Default.ChevronLeft, contentDescription = "Open Panel", modifier = Modifier.size(16.dp))
                        Text("WPs (${waypoints.size})", fontSize = 11.sp)
                    }
                    OutlinedButton(
                        onClick = {
                            panelSection = 1
                            isSidePanelOpen = true
                        },
                        contentPadding = PaddingValues(horizontal = 8.dp, vertical = 2.dp),
                        modifier = Modifier.height(28.dp)
                    ) {
                        Icon(Icons.Default.Tune, contentDescription = "Settings", modifier = Modifier.size(14.dp))
                        Spacer(Modifier.width(3.dp))
                        Text("Settings", fontSize = 11.sp)
                    }
                }
            }
        }

        // Expandable Right-Side Overlay Panel (Waypoints + Map/DEM/Pi Settings)
        AnimatedVisibility(
            visible = isSidePanelOpen,
            enter = slideInHorizontally(initialOffsetX = { it }) + fadeIn(),
            exit = slideOutHorizontally(targetOffsetX = { it }) + fadeOut(),
            modifier = Modifier
                .align(Alignment.CenterEnd)
                .fillMaxHeight()
                .width(330.dp)
                .zIndex(8f)
        ) {
            Surface(
                color = Color(0xF2181C24),
                tonalElevation = 8.dp,
                shadowElevation = 10.dp,
                modifier = Modifier.fillMaxSize()
            ) {
                Column(
                    modifier = Modifier
                        .fillMaxSize()
                        .padding(8.dp),
                    verticalArrangement = Arrangement.spacedBy(6.dp)
                ) {
                    Row(
                        modifier = Modifier.fillMaxWidth(),
                        verticalAlignment = Alignment.CenterVertically,
                        horizontalArrangement = Arrangement.spacedBy(4.dp)
                    ) {
                        FilterChip(
                            selected = panelSection == 0,
                            onClick = { panelSection = 0 },
                            label = { Text("Waypoints (${waypoints.size})", fontSize = 11.sp) },
                            modifier = Modifier.height(30.dp)
                        )
                        FilterChip(
                            selected = panelSection == 1,
                            onClick = { panelSection = 1 },
                            label = { Text("Settings / DEM", fontSize = 11.sp) },
                            modifier = Modifier.height(30.dp)
                        )
                        Spacer(Modifier.weight(1f))
                        IconButton(
                            onClick = { isSidePanelOpen = false },
                            modifier = Modifier.size(30.dp)
                        ) {
                            Icon(Icons.Default.ChevronRight, contentDescription = "Collapse Panel")
                        }
                    }

                    HorizontalDivider()

                    if (panelSection == 0) {
                        Row(
                            verticalAlignment = Alignment.CenterVertically,
                            horizontalArrangement = Arrangement.spacedBy(6.dp),
                            modifier = Modifier.fillMaxWidth()
                        ) {
                            Text("Tap:", fontSize = 11.sp)
                            FilterChip(
                                selected = nextAction == "NAV",
                                onClick = { nextAction = "NAV" },
                                label = { Text("NAV", fontSize = 11.sp) },
                                modifier = Modifier.height(28.dp)
                            )
                            FilterChip(
                                selected = nextAction == "STAGE2_HANDOFF",
                                onClick = { nextAction = "STAGE2_HANDOFF" },
                                label = { Text("S2 HANDOFF", fontSize = 11.sp) },
                                modifier = Modifier.height(28.dp)
                            )
                            Spacer(Modifier.weight(1f))
                            Text("${cruiseAltText.ifEmpty { "80" }}m", fontSize = 11.sp, fontWeight = FontWeight.Bold)
                        }

                        if (waypoints.isEmpty()) {
                            Box(
                                modifier = Modifier.weight(1f).fillMaxWidth(),
                                contentAlignment = Alignment.Center
                            ) {
                                Text(
                                    text = "Tap anywhere on the full-screen map to add waypoints.\nTap any marker or trash icon to remove.",
                                    style = MaterialTheme.typography.bodySmall,
                                    color = MaterialTheme.colorScheme.onSurfaceVariant
                                )
                            }
                        } else {
                            LazyColumn(
                                modifier = Modifier.weight(1f),
                                verticalArrangement = Arrangement.spacedBy(2.dp)
                            ) {
                                items(waypoints, key = { "${it.seq}-${it.lat}-${it.lon}" }) { wp ->
                                    Row(
                                        modifier = Modifier.fillMaxWidth(),
                                        verticalAlignment = Alignment.CenterVertically
                                    ) {
                                        Text(
                                            "WP${wp.seq}: ${fmt(wp.lat, 5)}, ${fmt(wp.lon, 5)} (${wp.alt_m}m • ${if (wp.action == "STAGE2_HANDOFF") "S2" else "NAV"})",
                                            style = MaterialTheme.typography.bodySmall,
                                            maxLines = 1,
                                            modifier = Modifier.weight(1f)
                                        )
                                        IconButton(
                                            onClick = { removeWaypointAt(wp.seq) },
                                            modifier = Modifier.size(28.dp)
                                        ) {
                                            Icon(
                                                Icons.Default.Delete,
                                                contentDescription = "Remove WP${wp.seq}",
                                                tint = Color(0xFFEF5350),
                                                modifier = Modifier.size(18.dp)
                                            )
                                        }
                                    }
                                }
                            }
                        }

                        Row(horizontalArrangement = Arrangement.spacedBy(4.dp), modifier = Modifier.fillMaxWidth()) {
                            OutlinedButton(
                                onClick = {
                                    if (waypoints.isNotEmpty()) {
                                        val removedSeq = waypoints.last().seq
                                        onWaypointsChange(waypoints.dropLast(1))
                                        onStatus("Undid WP$removedSeq")
                                    }
                                },
                                enabled = waypoints.isNotEmpty(),
                                contentPadding = PaddingValues(horizontal = 8.dp, vertical = 2.dp),
                                modifier = Modifier.height(34.dp)
                            ) {
                                Text("Undo", fontSize = 11.sp)
                            }
                            OutlinedButton(
                                onClick = {
                                    onWaypointsChange(emptyList())
                                    onStatus("Cleared all waypoints")
                                },
                                enabled = waypoints.isNotEmpty(),
                                contentPadding = PaddingValues(horizontal = 8.dp, vertical = 2.dp),
                                modifier = Modifier.height(34.dp)
                            ) {
                                Text("Clear", fontSize = 11.sp)
                            }
                            Button(
                                onClick = {
                                    val alt = cruiseAltText.toIntOrNull() ?: 80
                                    val payload = MissionPayload(
                                        map_file = mapFileName.trim(),
                                        dem_file = demFileName.trim(),
                                        sync_to_fc = syncToFc,
                                        cruise_alt_m = alt,
                                        waypoints = waypoints
                                    )
                                    apiClient.postMission(payload) { ok, body ->
                                        onStatus(if (ok) "Mission uploaded (${waypoints.size} WPs)" else "Upload error: $body")
                                    }
                                },
                                enabled = waypoints.isNotEmpty(),
                                contentPadding = PaddingValues(horizontal = 10.dp, vertical = 2.dp),
                                modifier = Modifier.weight(1f).height(34.dp)
                            ) {
                                Text("Send (${waypoints.size})", fontSize = 12.sp)
                            }
                        }
                    } else {
                        Column(
                            modifier = Modifier
                                .weight(1f)
                                .verticalScroll(rememberScrollState()),
                            verticalArrangement = Arrangement.spacedBy(6.dp)
                        ) {
                            Text("Offline Save Radius (around view + WPs)", style = MaterialTheme.typography.labelMedium, fontWeight = FontWeight.Bold)
                            Row(horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                                OfflineRadiusOption.entries.forEach { opt ->
                                    FilterChip(
                                        selected = saveRadius == opt,
                                        onClick = { saveRadius = opt },
                                        label = { Text(opt.label, fontSize = 11.sp) },
                                        modifier = Modifier.height(28.dp)
                                    )
                                }
                            }

                            Text("Satellite Source", style = MaterialTheme.typography.labelMedium, fontWeight = FontWeight.Bold)
                            Row(horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                                SatelliteProvider.entries.forEach { p ->
                                    FilterChip(
                                        selected = satProvider == p,
                                        onClick = {
                                            onSelectSatProvider(p)
                                            onStatus("Satellite provider: ${p.label}")
                                        },
                                        label = { Text(p.label, fontSize = 10.sp) },
                                        modifier = Modifier.height(28.dp)
                                    )
                                }
                            }

                            Row(verticalAlignment = Alignment.CenterVertically) {
                                Text("Merge adjacent areas into current map", fontSize = 11.sp, modifier = Modifier.weight(1f))
                                Switch(checked = mergeOfflineAreas, onCheckedChange = { mergeOfflineAreas = it })
                            }
                            Row(verticalAlignment = Alignment.CenterVertically) {
                                Text("Auto-download DEM with Save", fontSize = 11.sp, modifier = Modifier.weight(1f))
                                Switch(checked = includeDemOnSave, onCheckedChange = { includeDemOnSave = it })
                            }

                            Row(horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                                Button(
                                    onClick = { startOfflineAreaDownload(forceNewFile = false) },
                                    enabled = !isDownloading,
                                    modifier = Modifier.weight(1f).height(34.dp),
                                    contentPadding = PaddingValues(horizontal = 6.dp, vertical = 2.dp)
                                ) {
                                    Text(if (mergeOfflineAreas && offlineMapFile != null) "Add Area" else "Save Sat+DEM", fontSize = 11.sp, maxLines = 1)
                                }
                                OutlinedButton(
                                    onClick = { startOfflineAreaDownload(forceNewFile = true) },
                                    enabled = !isDownloading,
                                    modifier = Modifier.weight(1f).height(34.dp),
                                    contentPadding = PaddingValues(horizontal = 6.dp, vertical = 2.dp)
                                ) {
                                    Text("New Map File", fontSize = 11.sp, maxLines = 1)
                                }
                            }

                            Row(horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                                OutlinedButton(
                                    onClick = { startDemOnlyDownload() },
                                    enabled = !isDownloading,
                                    modifier = Modifier.weight(1f).height(34.dp),
                                    contentPadding = PaddingValues(horizontal = 6.dp, vertical = 2.dp)
                                ) {
                                    Text("Get DEM", fontSize = 11.sp, maxLines = 1)
                                }
                                OutlinedButton(
                                    onClick = { mbtilesPicker.launch(arrayOf("*/*")) },
                                    modifier = Modifier.weight(1f).height(34.dp),
                                    contentPadding = PaddingValues(horizontal = 6.dp, vertical = 2.dp)
                                ) {
                                    Text("Import Sat", fontSize = 11.sp, maxLines = 1)
                                }
                                OutlinedButton(
                                    onClick = { demPicker.launch(arrayOf("*/*")) },
                                    modifier = Modifier.weight(1f).height(34.dp),
                                    contentPadding = PaddingValues(horizontal = 6.dp, vertical = 2.dp)
                                ) {
                                    Text("Import DEM", fontSize = 11.sp, maxLines = 1)
                                }
                            }

                            HorizontalDivider()
                            Text("Transfer to Pi / Downloads", style = MaterialTheme.typography.labelMedium, fontWeight = FontWeight.Bold)

                            Row(horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                                Button(
                                    onClick = {
                                        val f = offlineMapFile ?: return@Button
                                        onStatus("Uploading ${f.name} to Orange Pi...")
                                        apiClient.uploadMapFile(f, "satellite") { ok, body ->
                                            onStatus(if (ok) "Map uploaded to Pi: ${f.name}" else "Map upload failed: $body")
                                        }
                                    },
                                    enabled = offlineMapFile != null,
                                    modifier = Modifier.weight(1f).height(34.dp),
                                    contentPadding = PaddingValues(horizontal = 6.dp, vertical = 2.dp)
                                ) {
                                    Text("Sat → Pi", fontSize = 11.sp, maxLines = 1)
                                }
                                Button(
                                    onClick = {
                                        val f = offlineDemFile ?: return@Button
                                        onStatus("Uploading ${f.name} to Orange Pi...")
                                        apiClient.uploadMapFile(f, "dem") { ok, body ->
                                            onStatus(if (ok) "DEM uploaded to Pi: ${f.name}" else "DEM upload failed: $body")
                                        }
                                    },
                                    enabled = offlineDemFile != null,
                                    modifier = Modifier.weight(1f).height(34.dp),
                                    contentPadding = PaddingValues(horizontal = 6.dp, vertical = 2.dp)
                                ) {
                                    Text("DEM → Pi", fontSize = 11.sp, maxLines = 1)
                                }
                            }

                            OutlinedButton(
                                onClick = {
                                    val exported = mutableListOf<String>()
                                    offlineMapFile?.let { f ->
                                        if (exportFileToDownloads(context, f)) exported.add(f.name)
                                    }
                                    offlineDemFile?.let { f ->
                                        if (exportFileToDownloads(context, f)) exported.add(f.name)
                                    }
                                    onStatus(
                                        if (exported.isNotEmpty()) "Exported to Download/MC01GCS: ${exported.joinToString()}"
                                        else "Save a Satellite or DEM area first"
                                    )
                                },
                                enabled = offlineMapFile != null || offlineDemFile != null,
                                modifier = Modifier.fillMaxWidth().height(34.dp),
                                contentPadding = PaddingValues(horizontal = 8.dp, vertical = 2.dp)
                            ) {
                                Icon(Icons.Default.SaveAlt, contentDescription = null, modifier = Modifier.size(15.dp))
                                Spacer(Modifier.width(4.dp))
                                Text("Export Sat & DEM to Downloads", fontSize = 11.sp)
                            }

                            HorizontalDivider()

                            OutlinedTextField(
                                value = cruiseAltText,
                                onValueChange = { cruiseAltText = it.filter(Char::isDigit) },
                                label = { Text("Waypoint Altitude (m AGL)") },
                                singleLine = true,
                                keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Number),
                                modifier = Modifier.fillMaxWidth()
                            )
                            OutlinedTextField(
                                value = mapFileName,
                                onValueChange = onMapFileNameChange,
                                label = { Text("Pi Map File (.mbtiles)") },
                                singleLine = true,
                                modifier = Modifier.fillMaxWidth()
                            )
                            OutlinedTextField(
                                value = demFileName,
                                onValueChange = onDemFileNameChange,
                                label = { Text("Pi DEM File (.mbtiles)") },
                                singleLine = true,
                                modifier = Modifier.fillMaxWidth()
                            )
                            Row(verticalAlignment = Alignment.CenterVertically) {
                                Text("Sync waypoints to CoreWing FC", fontSize = 12.sp, modifier = Modifier.weight(1f))
                                Switch(checked = syncToFc, onCheckedChange = { syncToFc = it })
                            }
                        }
                    }
                }
            }
        }
    }
}

@Composable
private fun TestsTab(
    apiClient: PiApiClient,
    armed: Boolean,
    onStatus: (String) -> Unit
) {
    var servoChannel by remember { mutableIntStateOf(2) }
    var servoPwm by remember { mutableFloatStateOf(1500f) }
    var servoDurationMs by remember { mutableFloatStateOf(1000f) }

    var propRemovedConfirmed by remember { mutableStateOf(false) }
    var motorThrottlePct by remember { mutableFloatStateOf(10f) }
    var motorDurationMs by remember { mutableFloatStateOf(1500f) }

    val channelMeta = listOf(
        Pair(2, "CH2 L-Elev"),
        Pair(3, "CH3 R-Elev"),
        Pair(4, "CH4 L-Flap"),
        Pair(5, "CH5 R-Flap")
    )

    Column(
        modifier = Modifier
            .fillMaxSize()
            .verticalScroll(rememberScrollState()),
        verticalArrangement = Arrangement.spacedBy(6.dp)
    ) {
        if (armed) {
            Surface(color = Color(0xFFB71C1C), modifier = Modifier.fillMaxWidth()) {
                Text(
                    text = "AIRCRAFT IS ARMED — Pre-flight servo and motor tests are locked.",
                    color = Color.White,
                    fontWeight = FontWeight.Bold,
                    fontSize = 12.sp,
                    modifier = Modifier.padding(8.dp)
                )
            }
        }

        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.spacedBy(8.dp)
        ) {
            Card(modifier = Modifier.weight(1f)) {
                Column(modifier = Modifier.padding(10.dp), verticalArrangement = Arrangement.spacedBy(2.dp)) {
                    Text("Servo Test (2 Elevons + 2 Future Flaps)", fontWeight = FontWeight.Bold, fontSize = 13.sp)
                    Row(horizontalArrangement = Arrangement.spacedBy(4.dp)) {
                        channelMeta.forEach { (ch, label) ->
                            FilterChip(
                                selected = servoChannel == ch,
                                onClick = { servoChannel = ch },
                                label = { Text(label, fontSize = 10.sp, maxLines = 1) },
                                modifier = Modifier.height(30.dp)
                            )
                        }
                    }

                    Text("PWM: ${servoPwm.roundToInt()} µs", style = MaterialTheme.typography.bodySmall)
                    Slider(
                        value = servoPwm,
                        onValueChange = { servoPwm = it },
                        valueRange = 1000f..2000f,
                        enabled = !armed,
                        modifier = Modifier.height(34.dp)
                    )

                    Text("Duration: ${servoDurationMs.roundToInt()} ms", style = MaterialTheme.typography.bodySmall)
                    Slider(
                        value = servoDurationMs,
                        onValueChange = { servoDurationMs = it },
                        valueRange = 300f..3000f,
                        enabled = !armed,
                        modifier = Modifier.height(34.dp)
                    )

                    Spacer(Modifier.height(4.dp))
                    Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                        Button(
                            onClick = {
                                apiClient.testServo(
                                    channel = servoChannel,
                                    pwm = servoPwm.roundToInt(),
                                    durationMs = servoDurationMs.roundToInt()
                                ) { ok, body ->
                                    onStatus(if (ok) "CH$servoChannel set to ${servoPwm.roundToInt()} µs" else "Servo error: $body")
                                }
                            },
                            enabled = !armed,
                            modifier = Modifier.weight(1f).height(36.dp),
                            contentPadding = PaddingValues(horizontal = 10.dp, vertical = 2.dp)
                        ) {
                            Text("Test CH$servoChannel", fontSize = 12.sp)
                        }
                        OutlinedButton(
                            onClick = {
                                servoPwm = 1500f
                                apiClient.centerServos { ok, body ->
                                    onStatus(if (ok) "Servos centered (1500 µs)" else "Center error: $body")
                                }
                            },
                            enabled = !armed,
                            modifier = Modifier.height(36.dp),
                            contentPadding = PaddingValues(horizontal = 10.dp, vertical = 2.dp)
                        ) {
                            Text("Center", fontSize = 12.sp)
                        }
                    }
                }
            }

            Card(modifier = Modifier.weight(1f)) {
                Column(modifier = Modifier.padding(10.dp), verticalArrangement = Arrangement.spacedBy(2.dp)) {
                    Text("Rear Motor Test (Capped ≤ 20%)", fontWeight = FontWeight.Bold, fontSize = 14.sp)
                    Row(verticalAlignment = Alignment.CenterVertically, modifier = Modifier.height(30.dp)) {
                        Checkbox(
                            checked = propRemovedConfirmed,
                            onCheckedChange = { propRemovedConfirmed = it },
                            enabled = !armed
                        )
                        Text(
                            "Propeller removed & tail secured",
                            style = MaterialTheme.typography.bodySmall,
                            color = Color(0xFFFFB74D)
                        )
                    }

                    Text("Throttle: ${motorThrottlePct.roundToInt()}%", style = MaterialTheme.typography.bodySmall)
                    Slider(
                        value = motorThrottlePct,
                        onValueChange = { motorThrottlePct = it },
                        valueRange = 0f..20f,
                        enabled = !armed,
                        modifier = Modifier.height(34.dp)
                    )

                    Text("Duration: ${motorDurationMs.roundToInt()} ms", style = MaterialTheme.typography.bodySmall)
                    Slider(
                        value = motorDurationMs,
                        onValueChange = { motorDurationMs = it },
                        valueRange = 200f..3000f,
                        enabled = !armed,
                        modifier = Modifier.height(34.dp)
                    )

                    Spacer(Modifier.height(4.dp))
                    Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                        Button(
                            onClick = {
                                apiClient.testMotor(
                                    throttlePct = motorThrottlePct.roundToInt(),
                                    durationMs = motorDurationMs.roundToInt()
                                ) { ok, body ->
                                    onStatus(if (ok) "Motor test sent (${motorThrottlePct.roundToInt()}%)" else "Motor error: $body")
                                }
                            },
                            enabled = !armed && propRemovedConfirmed,
                            modifier = Modifier.weight(1f).height(36.dp),
                            contentPadding = PaddingValues(horizontal = 10.dp, vertical = 2.dp)
                        ) {
                            Text("Run Motor", fontSize = 12.sp)
                        }
                        Button(
                            onClick = {
                                apiClient.stopTests { ok, body ->
                                    onStatus(if (ok) "Emergency stop sent" else "Stop error: $body")
                                }
                            },
                            colors = ButtonDefaults.buttonColors(containerColor = Color(0xFFC62828)),
                            modifier = Modifier.height(36.dp),
                            contentPadding = PaddingValues(horizontal = 12.dp, vertical = 2.dp)
                        ) {
                            Text("STOP", fontSize = 12.sp)
                        }
                    }
                }
            }
        }
    }
}

@Composable
private fun VisionStage2Tab(
    apiClient: PiApiClient,
    mainHandler: Handler,
    telemetry: TelemetryPacket,
    isTabVisible: Boolean,
    onStatus: (String) -> Unit
) {
    val context = LocalContext.current

    var selectedCam by remember { mutableStateOf("down") }
    var overlayEnabled by remember { mutableStateOf(true) }
    var streamEnabled by remember { mutableStateOf(true) }
    var webViewRef by remember { mutableStateOf<WebView?>(null) }
    var loadedStreamKey by remember { mutableStateOf("") }

    var pickedModelFile by remember { mutableStateOf<File?>(null) }
    var pickedLabelsFile by remember { mutableStateOf<File?>(null) }
    var uploadResult by remember { mutableStateOf("No upload yet") }

    var orbFeatures by remember { mutableStateOf("500") }
    var minInliers by remember { mutableStateOf("15") }
    var windowTiles by remember { mutableStateOf("3") }
    var confThreshold by remember { mutableFloatStateOf(0.45f) }
    var iouThreshold by remember { mutableFloatStateOf(0.50f) }
    var handoffRadius by remember { mutableStateOf("150") }
    var targetClassesText by remember { mutableStateOf("0, 2") }
    var lostTargetAction by remember { mutableStateOf("RESUME_STAGE1") }

    val modelPicker = rememberLauncherForActivityResult(ActivityResultContracts.OpenDocument()) { uri ->
        if (uri != null) {
            onStatus("Copying Stage 2 model...")
            copyUriToAppFileAsync(context, uri, "models", mainHandler) { file, err ->
                if (file != null) {
                    pickedModelFile = file
                    onStatus("Selected model: ${file.name}")
                } else {
                    onStatus("Model pick failed: $err")
                }
            }
        }
    }

    val labelsPicker = rememberLauncherForActivityResult(ActivityResultContracts.OpenDocument()) { uri ->
        if (uri != null) {
            copyUriToAppFileAsync(context, uri, "models", mainHandler) { file, err ->
                if (file != null) {
                    pickedLabelsFile = file
                    onStatus("Selected labels: ${file.name}")
                } else {
                    onStatus("Labels pick failed: $err")
                }
            }
        }
    }

    val activeStreamUrl = if (isTabVisible && streamEnabled && !telemetry.fc.armed) {
        apiClient.videoFeedUrl(selectedCam, overlayEnabled)
    } else {
        null
    }

    Row(modifier = Modifier.fillMaxSize(), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        Card(modifier = Modifier.weight(1.1f).fillMaxHeight()) {
            Column(modifier = Modifier.fillMaxSize().padding(8.dp), verticalArrangement = Arrangement.spacedBy(6.dp)) {
                Row(
                    verticalAlignment = Alignment.CenterVertically,
                    horizontalArrangement = Arrangement.spacedBy(6.dp)
                ) {
                    FilterChip(
                        selected = selectedCam == "down",
                        onClick = { selectedCam = "down" },
                        label = { Text("Down (S1)") }
                    )
                    FilterChip(
                        selected = selectedCam == "front",
                        onClick = { selectedCam = "front" },
                        label = { Text("Front (S2)") }
                    )
                    Spacer(Modifier.weight(1f))
                    Text("Overlay", fontSize = 11.sp)
                    Switch(checked = overlayEnabled, onCheckedChange = { overlayEnabled = it })
                    Text("Live", fontSize = 11.sp)
                    Switch(
                        checked = streamEnabled && !telemetry.fc.armed,
                        onCheckedChange = { streamEnabled = it },
                        enabled = !telemetry.fc.armed
                    )
                }

                Box(
                    modifier = Modifier
                        .weight(1f)
                        .fillMaxWidth()
                        .background(Color.Black),
                    contentAlignment = Alignment.Center
                ) {
                    AndroidView(
                        modifier = Modifier.fillMaxSize(),
                        factory = { ctx ->
                            WebView(ctx).apply {
                                settings.javaScriptEnabled = false
                                settings.loadWithOverviewMode = true
                                settings.useWideViewPort = true
                                setBackgroundColor(AndroidColor.BLACK)
                                webViewRef = this
                            }
                        },
                        update = { view ->
                            val targetKey = activeStreamUrl ?: "BLANK"
                            if (targetKey != loadedStreamKey) {
                                loadedStreamKey = targetKey
                                if (activeStreamUrl == null) {
                                    view.stopLoading()
                                    view.loadUrl("about:blank")
                                } else {
                                    val html = "<html><body style='margin:0;background:#000;display:flex;align-items:center;justify-content:center;height:100vh;'><img src='$activeStreamUrl' style='max-width:100%;max-height:100%;object-fit:contain;' /></body></html>"
                                    view.loadDataWithBaseURL(apiClient.baseUrl(), html, "text/html", "utf-8", null)
                                }
                            }
                        }
                    )

                    if (telemetry.fc.armed) {
                        Text(
                            "Preview auto-disabled while ARMED",
                            color = Color.White,
                            fontWeight = FontWeight.Bold
                        )
                    } else if (!streamEnabled) {
                        Text("Preview paused", color = Color.LightGray)
                    }
                }
            }
        }

        DisposableEffect(Unit) {
            onDispose {
                webViewRef?.stopLoading()
                webViewRef?.loadUrl("about:blank")
                webViewRef?.destroy()
            }
        }

        Card(modifier = Modifier.weight(1f).fillMaxHeight()) {
            Column(
                modifier = Modifier
                    .fillMaxSize()
                    .verticalScroll(rememberScrollState())
                    .padding(10.dp),
                verticalArrangement = Arrangement.spacedBy(6.dp)
            ) {
                Text("Stage 2 Model Upload", fontWeight = FontWeight.Bold, fontSize = 14.sp)
                Text(
                    "Active on Pi: ${telemetry.pi.active_model.ifEmpty { "None" }}",
                    style = MaterialTheme.typography.bodySmall
                )
                Row(horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                    OutlinedButton(
                        onClick = { modelPicker.launch(arrayOf("*/*")) },
                        modifier = Modifier.weight(1f),
                        contentPadding = PaddingValues(horizontal = 6.dp, vertical = 4.dp)
                    ) {
                        Text(pickedModelFile?.name ?: "Pick Model", fontSize = 11.sp, maxLines = 1)
                    }
                    OutlinedButton(
                        onClick = { labelsPicker.launch(arrayOf("text/*", "*/*")) },
                        modifier = Modifier.weight(1f),
                        contentPadding = PaddingValues(horizontal = 6.dp, vertical = 4.dp)
                    ) {
                        Text(pickedLabelsFile?.name ?: "Pick labels.txt", fontSize = 11.sp, maxLines = 1)
                    }
                }
                Button(
                    onClick = {
                        val model = pickedModelFile ?: return@Button
                        onStatus("Uploading & validating ${model.name}...")
                        apiClient.uploadStage2Model(model, pickedLabelsFile) { ok, body ->
                            mainHandler.post { uploadResult = body }
                            onStatus(if (ok) "Model validated & active" else "Validation failed: $body")
                        }
                    },
                    enabled = pickedModelFile != null,
                    modifier = Modifier.fillMaxWidth()
                ) {
                    Text("Upload & Dry-Run Model")
                }
                Text(uploadResult, style = MaterialTheme.typography.bodySmall, color = MaterialTheme.colorScheme.onSurfaceVariant)

                HorizontalDivider(modifier = Modifier.padding(vertical = 2.dp))

                Text("Stage 1 Params (Down Cam)", fontWeight = FontWeight.Bold, fontSize = 14.sp)
                Row(horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                    OutlinedTextField(
                        value = orbFeatures,
                        onValueChange = { orbFeatures = it.filter(Char::isDigit) },
                        label = { Text("ORB") },
                        singleLine = true,
                        keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Number),
                        modifier = Modifier.weight(1f)
                    )
                    OutlinedTextField(
                        value = minInliers,
                        onValueChange = { minInliers = it.filter(Char::isDigit) },
                        label = { Text("Inliers") },
                        singleLine = true,
                        keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Number),
                        modifier = Modifier.weight(1f)
                    )
                    OutlinedTextField(
                        value = windowTiles,
                        onValueChange = { windowTiles = it.filter(Char::isDigit) },
                        label = { Text("Tiles") },
                        singleLine = true,
                        keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Number),
                        modifier = Modifier.weight(1f)
                    )
                }

                Text("Stage 2 Params (Front Cam)", fontWeight = FontWeight.Bold, fontSize = 14.sp)
                Text("Conf Threshold: ${fmt(confThreshold.toDouble(), 2)}", style = MaterialTheme.typography.bodySmall)
                Slider(value = confThreshold, onValueChange = { confThreshold = it }, valueRange = 0.1f..0.95f)

                Text("NMS IoU Threshold: ${fmt(iouThreshold.toDouble(), 2)}", style = MaterialTheme.typography.bodySmall)
                Slider(value = iouThreshold, onValueChange = { iouThreshold = it }, valueRange = 0.1f..0.95f)

                Row(horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                    OutlinedTextField(
                        value = handoffRadius,
                        onValueChange = { handoffRadius = it.filter(Char::isDigit) },
                        label = { Text("Handoff (m)") },
                        singleLine = true,
                        keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Number),
                        modifier = Modifier.weight(1f)
                    )
                    OutlinedTextField(
                        value = targetClassesText,
                        onValueChange = { targetClassesText = it },
                        label = { Text("Class IDs") },
                        singleLine = true,
                        modifier = Modifier.weight(1f)
                    )
                }

                Row(horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                    listOf("RESUME_STAGE1", "LOITER", "RTL").forEach { action ->
                        FilterChip(
                            selected = lostTargetAction == action,
                            onClick = { lostTargetAction = action },
                            label = { Text(action.removePrefix("RESUME_"), fontSize = 10.sp) }
                        )
                    }
                }

                Button(
                    onClick = {
                        val classes = targetClassesText
                            .split(",")
                            .mapNotNull { it.trim().toIntOrNull() }
                            .ifEmpty { listOf(0) }
                        val cfg = VisionConfig(
                            stage1 = Stage1Config(
                                orb_features = orbFeatures.toIntOrNull() ?: 500,
                                min_inliers = minInliers.toIntOrNull() ?: 15,
                                search_window_tiles = windowTiles.toIntOrNull() ?: 3
                            ),
                            stage2 = Stage2Config(
                                conf_threshold = confThreshold.toDouble(),
                                iou_threshold = iouThreshold.toDouble(),
                                target_classes = classes,
                                handoff_radius_m = handoffRadius.toIntOrNull() ?: 150,
                                lost_target_action = lostTargetAction
                            )
                        )
                        apiClient.updateVisionConfig(cfg) { ok, body ->
                            onStatus(if (ok) "Vision config applied" else "Config error: $body")
                        }
                    },
                    modifier = Modifier.fillMaxWidth()
                ) {
                    Text("Apply Vision Config")
                }
            }
        }
    }
}

private fun inspectMbTiles(file: File): MbTilesInfo {
    val db = SQLiteDatabase.openDatabase(file.absolutePath, null, SQLiteDatabase.OPEN_READONLY)
    return db.use {
        var tileCount = 0
        var minZoom = 14
        var maxZoom = 18
        it.rawQuery("SELECT COUNT(*), MIN(zoom_level), MAX(zoom_level) FROM tiles", null).use { c ->
            if (c.moveToFirst()) {
                tileCount = c.getInt(0)
                minZoom = c.getInt(1)
                maxZoom = c.getInt(2)
            }
        }
        if (tileCount <= 0) {
            throw IllegalStateException("MBTiles archive contains 0 tiles")
        }

        val meta = mutableMapOf<String, String>()
        runCatching {
            it.rawQuery("SELECT name, value FROM metadata", null).use { c ->
                while (c.moveToNext()) {
                    meta[c.getString(0).lowercase(Locale.US)] = c.getString(1)
                }
            }
        }

        val format = meta["format"] ?: "jpg"
        var centerLat: Double? = null
        var centerLon: Double? = null
        var parsedBounds: BoundingBox? = null

        meta["bounds"]?.split(",")?.mapNotNull { s -> s.trim().toDoubleOrNull() }?.let { b ->
            if (b.size == 4) {
                parsedBounds = BoundingBox(b[3], b[2], b[1], b[0])
                centerLon = (b[0] + b[2]) / 2.0
                centerLat = (b[1] + b[3]) / 2.0
            }
        }

        meta["center"]?.split(",")?.mapNotNull { s -> s.trim().toDoubleOrNull() }?.let { parts ->
            if (parts.size >= 2) {
                centerLon = parts[0]
                centerLat = parts[1]
            }
        }

        if (centerLat == null || centerLon == null) {
            it.rawQuery(
                "SELECT AVG(tile_column), AVG(tile_row) FROM tiles WHERE zoom_level = ?",
                arrayOf(minZoom.toString())
            ).use { c ->
                if (c.moveToFirst()) {
                    val avgCol = c.getDouble(0) + 0.5
                    val avgRowTms = c.getDouble(1) + 0.5
                    val n = (1 shl minZoom).toDouble()
                    val yXyz = n - avgRowTms
                    centerLon = (avgCol / n) * 360.0 - 180.0
                    centerLat = Math.toDegrees(atan(sinh(PI * (1.0 - 2.0 * yXyz / n))))
                }
            }
        }

        MbTilesInfo(
            minZoom = minZoom,
            maxZoom = maxZoom,
            centerLat = centerLat ?: 33.8938,
            centerLon = centerLon ?: 35.5018,
            tileCount = tileCount,
            format = format,
            bounds = parsedBounds
        )
    }
}

internal fun queryTerrariumElevationMeters(demFile: File, lat: Double, lon: Double): Double? {
    val db = SQLiteDatabase.openDatabase(demFile.absolutePath, null, SQLiteDatabase.OPEN_READONLY)
    return db.use { sqlite ->
        var z = -1
        sqlite.rawQuery("SELECT MAX(zoom_level) FROM tiles", null).use { c ->
            if (c.moveToFirst() && !c.isNull(0)) {
                z = c.getInt(0)
            }
        }
        if (z < 0) return@use null

        val xFloat = lonToTileXFloat(lon, z)
        val yFloat = latToTileYFloat(lat, z)

        val tileX = floor(xFloat).toInt().coerceIn(0, (1 shl z) - 1)
        val tileYxyz = floor(yFloat).toInt().coerceIn(0, (1 shl z) - 1)
        val tileYtms = (1 shl z) - 1 - tileYxyz

        var blob: ByteArray? = null
        sqlite.rawQuery(
            "SELECT tile_data FROM tiles WHERE zoom_level = ? AND tile_column = ? AND tile_row = ?",
            arrayOf(z.toString(), tileX.toString(), tileYtms.toString())
        ).use { c ->
            if (c.moveToFirst()) blob = c.getBlob(0)
        }
        val bytes = blob ?: return@use null

        val opts = BitmapFactory.Options().apply {
            inScaled = false
            inPreferredConfig = Bitmap.Config.ARGB_8888
        }
        val bmp = BitmapFactory.decodeByteArray(bytes, 0, bytes.size, opts) ?: return@use null
        try {
            val px = ((xFloat - tileX) * bmp.width).toInt().coerceIn(0, bmp.width - 1)
            val py = ((yFloat - tileYxyz) * bmp.height).toInt().coerceIn(0, bmp.height - 1)
            val pixel = bmp.getPixel(px, py)
            val r = AndroidColor.red(pixel)
            val g = AndroidColor.green(pixel)
            val b = AndroidColor.blue(pixel)
            (r * 256.0 + g + b / 256.0) - 32768.0
        } finally {
            bmp.recycle()
        }
    }
}

internal fun lonToTileXFloat(lon: Double, zoom: Int): Double {
    val n = (1 shl zoom).toDouble()
    return (lon + 180.0) / 360.0 * n
}

internal fun latToTileYFloat(lat: Double, zoom: Int): Double {
    val clamped = lat.coerceIn(-85.0511, 85.0511)
    val rad = Math.toRadians(clamped)
    val n = (1 shl zoom).toDouble()
    return (1.0 - ln(tan(rad) + 1.0 / cos(rad)) / PI) / 2.0 * n
}

private fun lonToTileX(lon: Double, zoom: Int): Int {
    val n = 1 shl zoom
    return floor(lonToTileXFloat(lon, zoom)).toInt().coerceIn(0, n - 1)
}

private fun latToTileY(lat: Double, zoom: Int): Int {
    val n = 1 shl zoom
    return floor(latToTileYFloat(lat, zoom)).toInt().coerceIn(0, n - 1)
}

private fun buildTileListForBounds(bounds: BoundingBox, zMin: Int, zMax: Int): List<Triple<Int, Int, Int>> {
    val list = mutableListOf<Triple<Int, Int, Int>>()
    for (z in zMin..zMax) {
        val x0 = lonToTileX(bounds.lonWest, z)
        val x1 = lonToTileX(bounds.lonEast, z)
        val y0 = latToTileY(bounds.latNorth, z)
        val y1 = latToTileY(bounds.latSouth, z)
        val minX = min(x0, x1)
        val maxX = max(x0, x1)
        val minY = min(y0, y1)
        val maxY = max(y0, y1)
        for (x in minX..maxX) {
            for (y in minY..maxY) {
                list.add(Triple(z, x, y))
            }
        }
    }
    return list
}

private fun upsertMetadata(sqlite: SQLiteDatabase, entries: Map<String, String>) {
    entries.forEach { (k, v) ->
        sqlite.delete("metadata", "name = ?", arrayOf(k))
        val cv = ContentValues().apply {
            put("name", k)
            put("value", v)
        }
        sqlite.insert("metadata", null, cv)
    }
}

private fun computeUnionBounds(existing: BoundingBox?, added: BoundingBox): BoundingBox {
    if (existing == null) return added
    return BoundingBox(
        max(existing.latNorth, added.latNorth),
        max(existing.lonEast, added.lonEast),
        min(existing.latSouth, added.latSouth),
        min(existing.lonWest, added.lonWest)
    )
}

private fun boundsAroundPoint(lat: Double, lon: Double, radiusKm: Double): BoundingBox {
    val dLat = radiusKm / 111.32
    val dLon = radiusKm / (111.32 * cos(Math.toRadians(lat)).coerceAtLeast(0.15))
    return BoundingBox(lat + dLat, lon + dLon, lat - dLat, lon - dLon)
}

private fun addTilesForBounds(
    dest: LinkedHashSet<Triple<Int, Int, Int>>,
    bounds: BoundingBox,
    zMin: Int,
    zMax: Int,
    maxAddLimit: Int = Int.MAX_VALUE
) {
    for (z in zMin..zMax) {
        val x0 = lonToTileX(bounds.lonWest, z)
        val x1 = lonToTileX(bounds.lonEast, z)
        val y0 = latToTileY(bounds.latNorth, z)
        val y1 = latToTileY(bounds.latSouth, z)
        val minX = min(x0, x1)
        val maxX = max(x0, x1)
        val minY = min(y0, y1)
        val maxY = max(y0, y1)
        val count = (maxX - minX + 1).toLong() * (maxY - minY + 1).toLong()
        if (count > maxAddLimit.toLong()) continue
        for (x in minX..maxX) {
            for (y in minY..maxY) {
                dest.add(Triple(z, x, y))
            }
        }
    }
}

private fun downloadSatelliteAreaToMbTilesAsync(
    context: Context,
    outerBounds: BoundingBox,
    viewBounds: BoundingBox,
    centerLat: Double,
    centerLon: Double,
    waypoints: List<Waypoint>,
    provider: SatelliteProvider,
    mergeIntoFile: File?,
    mainHandler: Handler,
    onProgress: (Int, Int) -> Unit,
    onComplete: (File?, MbTilesInfo?, String?) -> Unit
) {
    Thread {
        var createdNewFile: File? = null
        val pool = Executors.newFixedThreadPool(4)
        try {
            // Tiered zoom pyramid so outer radius never starves high-zoom detail:
            //   Z13-Z15: full outer radius (wide panning, zero blank edges)
            //   Z16-Z17: core flight zone (~1.4 km radius + 350 m around every waypoint)
            //   Z18:     high-detail core (~700 m radius + visible screen + 250 m around waypoints)
            //   Z19:     ultra-detail core (~320 m radius + 120 m around waypoints, Google Sat only)
            val tileSet = LinkedHashSet<Triple<Int, Int, Int>>()

            // Tier 1: Wide regional context (Z13-Z15)
            addTilesForBounds(tileSet, outerBounds, 13, 15, maxAddLimit = 500)

            // Tier 2: Core flight area (Z16-Z17)
            val midBounds = boundsAroundPoint(centerLat, centerLon, 1.4)
            addTilesForBounds(tileSet, midBounds, 16, 17, maxAddLimit = 450)
            addTilesForBounds(tileSet, viewBounds, 16, 17, maxAddLimit = 250)
            for (wp in waypoints) {
                addTilesForBounds(tileSet, boundsAroundPoint(wp.lat, wp.lon, 0.35), 16, 17, maxAddLimit = 80)
            }

            // Tier 3: High-detail Z18 (Google Sat only; Esri caps at Z17)
            if (provider == SatelliteProvider.GOOGLE) {
                val z18Bounds = boundsAroundPoint(centerLat, centerLon, 0.70)
                addTilesForBounds(tileSet, z18Bounds, 18, 18, maxAddLimit = 350)
                addTilesForBounds(tileSet, viewBounds, 18, 18, maxAddLimit = 220)
                for (wp in waypoints) {
                    addTilesForBounds(tileSet, boundsAroundPoint(wp.lat, wp.lon, 0.22), 18, 18, maxAddLimit = 64)
                }

                // Tier 4: Ultra-detail Z19 around launch/center & waypoints (budget-guarded)
                if (tileSet.size < 1050) {
                    val z19Bounds = boundsAroundPoint(centerLat, centerLon, 0.32)
                    addTilesForBounds(tileSet, z19Bounds, 19, 19, maxAddLimit = 240)
                    addTilesForBounds(tileSet, viewBounds, 19, 19, maxAddLimit = 180)
                    for (wp in waypoints) {
                        if (tileSet.size >= 1350) break
                        addTilesForBounds(tileSet, boundsAroundPoint(wp.lat, wp.lon, 0.12), 19, 19, maxAddLimit = 49)
                    }
                }
            }

            val tilesToFetch = tileSet.toList()
            if (tilesToFetch.isEmpty()) {
                throw IllegalStateException("No tiles selected for this region. Zoom closer and retry.")
            }

            val minZ = tilesToFetch.minOf { it.first }
            val maxZ = tilesToFetch.maxOf { it.first }

            val dir = File(context.filesDir, "maps").apply { mkdirs() }
            val merging = mergeIntoFile != null && mergeIntoFile.exists()
            val file = if (merging) {
                mergeIntoFile!!
            } else {
                val tag = if (provider == SatelliteProvider.GOOGLE) "gsat" else "esri"
                File(dir, "${tag}_z${minZ}_${maxZ}_${System.currentTimeMillis() / 1000}.mbtiles").also {
                    createdNewFile = it
                    if (it.exists()) it.delete()
                }
            }

            val prevInfo = if (merging) runCatching { inspectMbTiles(file) }.getOrNull() else null

            val http = OkHttpClient.Builder()
                .connectTimeout(10, TimeUnit.SECONDS)
                .readTimeout(15, TimeUnit.SECONDS)
                .build()

            val db = SQLiteDatabase.openOrCreateDatabase(file, null)
            val savedCount = AtomicInteger(0)
            val doneCount = AtomicInteger(0)
            val total = tilesToFetch.size
            val dbLock = Any()

            db.use { sqlite ->
                sqlite.execSQL("CREATE TABLE IF NOT EXISTS metadata (name TEXT, value TEXT)")
                sqlite.execSQL("CREATE TABLE IF NOT EXISTS tiles (zoom_level INTEGER, tile_column INTEGER, tile_row INTEGER, tile_data BLOB)")
                sqlite.execSQL("CREATE UNIQUE INDEX IF NOT EXISTS tile_index ON tiles (zoom_level, tile_column, tile_row)")

                val futures = tilesToFetch.mapIndexed { idx, (z, x, yXyz) ->
                    pool.submit {
                        val url = if (provider == SatelliteProvider.GOOGLE) {
                            "https://mt${idx % 4}.google.com/vt/lyrs=s&x=$x&y=$yXyz&z=$z"
                        } else {
                            "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/$z/$yXyz/$x"
                        }
                        val req = Request.Builder()
                            .url(url)
                            .header("User-Agent", "MC01GCS/0.7")
                            .build()
                        val bytes = runCatching {
                            http.newCall(req).execute().use { resp ->
                                if (resp.isSuccessful) resp.body?.bytes() else null
                            }
                        }.getOrNull()

                        if (bytes != null && bytes.isNotEmpty()) {
                            val yTms = (1 shl z) - 1 - yXyz
                            val cv = ContentValues().apply {
                                put("zoom_level", z)
                                put("tile_column", x)
                                put("tile_row", yTms)
                                put("tile_data", bytes)
                            }
                            synchronized(dbLock) {
                                sqlite.insertWithOnConflict("tiles", null, cv, SQLiteDatabase.CONFLICT_REPLACE)
                            }
                            savedCount.incrementAndGet()
                        }

                        val doneNow = doneCount.incrementAndGet()
                        if (doneNow % 12 == 0 || doneNow == total) {
                            mainHandler.post { onProgress(doneNow, total) }
                        }
                    }
                }
                futures.forEach { it.get() }

                val finalBounds = computeUnionBounds(prevInfo?.bounds, outerBounds)
                val finalCenterLat = (finalBounds.latNorth + finalBounds.latSouth) / 2.0
                val finalCenterLon = (finalBounds.lonWest + finalBounds.lonEast) / 2.0
                var actualMinZ = minZ
                var actualMaxZ = maxZ
                sqlite.rawQuery("SELECT MIN(zoom_level), MAX(zoom_level) FROM tiles", null).use { c ->
                    if (c.moveToFirst() && !c.isNull(0)) {
                        actualMinZ = c.getInt(0)
                        actualMaxZ = c.getInt(1)
                    }
                }
                upsertMetadata(
                    sqlite,
                    mapOf(
                        "name" to file.nameWithoutExtension,
                        "type" to "baselayer",
                        "version" to "1.1",
                        "format" to "jpg",
                        "bounds" to "${finalBounds.lonWest},${finalBounds.latSouth},${finalBounds.lonEast},${finalBounds.latNorth}",
                        "center" to "$finalCenterLon,$finalCenterLat,${min(actualMaxZ, 17)}",
                        "minzoom" to actualMinZ.toString(),
                        "maxzoom" to actualMaxZ.toString()
                    )
                )
            }

            if (savedCount.get() == 0 && !merging) {
                createdNewFile?.delete()
                throw IllegalStateException("No satellite tiles downloaded. Check internet connection first.")
            }

            val info = inspectMbTiles(file)
            mainHandler.post { onComplete(file, info, null) }
        } catch (e: Exception) {
            createdNewFile?.delete()
            mainHandler.post { onComplete(null, null, e.message ?: "Download failed") }
        } finally {
            pool.shutdownNow()
        }
    }.start()
}

private fun downloadTerrariumDemToMbTilesAsync(
    context: Context,
    bounds: BoundingBox,
    mergeIntoFile: File?,
    mainHandler: Handler,
    onProgress: (Int, Int) -> Unit,
    onComplete: (File?, MbTilesInfo?, String?) -> Unit
) {
    Thread {
        var createdNewFile: File? = null
        val pool = Executors.newFixedThreadPool(4)
        try {
            val minZ = 12
            var maxZ = 14
            var tilesToFetch = buildTileListForBounds(bounds, minZ, maxZ)
            while (tilesToFetch.size > 250 && maxZ > minZ) {
                maxZ -= 1
                tilesToFetch = buildTileListForBounds(bounds, minZ, maxZ)
            }
            if (tilesToFetch.size > 250) {
                throw IllegalStateException("DEM area too wide (${tilesToFetch.size} tiles). Pick a smaller radius.")
            }

            val dir = File(context.filesDir, "dems").apply { mkdirs() }
            val merging = mergeIntoFile != null && mergeIntoFile.exists()
            val file = if (merging) {
                mergeIntoFile!!
            } else {
                File(dir, "dem_terrarium_z${minZ}_${maxZ}_${System.currentTimeMillis() / 1000}.mbtiles").also {
                    createdNewFile = it
                    if (it.exists()) it.delete()
                }
            }

            val prevInfo = if (merging) runCatching { inspectMbTiles(file) }.getOrNull() else null

            val http = OkHttpClient.Builder()
                .connectTimeout(10, TimeUnit.SECONDS)
                .readTimeout(15, TimeUnit.SECONDS)
                .build()

            val db = SQLiteDatabase.openOrCreateDatabase(file, null)
            val savedCount = AtomicInteger(0)
            val doneCount = AtomicInteger(0)
            val total = tilesToFetch.size
            val dbLock = Any()

            db.use { sqlite ->
                sqlite.execSQL("CREATE TABLE IF NOT EXISTS metadata (name TEXT, value TEXT)")
                sqlite.execSQL("CREATE TABLE IF NOT EXISTS tiles (zoom_level INTEGER, tile_column INTEGER, tile_row INTEGER, tile_data BLOB)")
                sqlite.execSQL("CREATE UNIQUE INDEX IF NOT EXISTS tile_index ON tiles (zoom_level, tile_column, tile_row)")

                val futures = tilesToFetch.map { (z, x, yXyz) ->
                    pool.submit {
                        val url = "https://s3.amazonaws.com/elevation-tiles-prod/terrarium/$z/$x/$yXyz.png"
                        val req = Request.Builder()
                            .url(url)
                            .header("User-Agent", "MC01GCS/0.7")
                            .build()
                        val bytes = runCatching {
                            http.newCall(req).execute().use { resp ->
                                if (resp.isSuccessful) resp.body?.bytes() else null
                            }
                        }.getOrNull()

                        if (bytes != null && bytes.isNotEmpty()) {
                            val yTms = (1 shl z) - 1 - yXyz
                            val cv = ContentValues().apply {
                                put("zoom_level", z)
                                put("tile_column", x)
                                put("tile_row", yTms)
                                put("tile_data", bytes)
                            }
                            synchronized(dbLock) {
                                sqlite.insertWithOnConflict("tiles", null, cv, SQLiteDatabase.CONFLICT_REPLACE)
                            }
                            savedCount.incrementAndGet()
                        }

                        val doneNow = doneCount.incrementAndGet()
                        if (doneNow % 5 == 0 || doneNow == total) {
                            mainHandler.post { onProgress(doneNow, total) }
                        }
                    }
                }
                futures.forEach { it.get() }

                val finalBounds = computeUnionBounds(prevInfo?.bounds, bounds)
                val centerLat = (finalBounds.latNorth + finalBounds.latSouth) / 2.0
                val centerLon = (finalBounds.lonWest + finalBounds.lonEast) / 2.0
                upsertMetadata(
                    sqlite,
                    mapOf(
                        "name" to file.nameWithoutExtension,
                        "type" to "baselayer",
                        "version" to "1.1",
                        "format" to "png",
                        "encoding" to "terrarium",
                        "bounds" to "${finalBounds.lonWest},${finalBounds.latSouth},${finalBounds.lonEast},${finalBounds.latNorth}",
                        "center" to "$centerLon,$centerLat,$maxZ",
                        "minzoom" to minZ.toString(),
                        "maxzoom" to maxZ.toString()
                    )
                )
            }

            if (savedCount.get() == 0 && !merging) {
                createdNewFile?.delete()
                throw IllegalStateException("No DEM tiles downloaded. Check internet connection first.")
            }

            val info = inspectMbTiles(file)
            mainHandler.post { onComplete(file, info, null) }
        } catch (e: Exception) {
            createdNewFile?.delete()
            mainHandler.post { onComplete(null, null, e.message ?: "DEM download failed") }
        } finally {
            pool.shutdownNow()
        }
    }.start()
}

private fun exportFileToDownloads(context: Context, source: File): Boolean {
    return runCatching {
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.Q) {
            val values = ContentValues().apply {
                put(MediaStore.Downloads.DISPLAY_NAME, source.name)
                put(MediaStore.Downloads.MIME_TYPE, "application/octet-stream")
                put(MediaStore.Downloads.RELATIVE_PATH, Environment.DIRECTORY_DOWNLOADS + "/MC01GCS")
            }
            val resolver = context.contentResolver
            val uri = resolver.insert(MediaStore.Downloads.EXTERNAL_CONTENT_URI, values)
                ?: return false
            resolver.openOutputStream(uri)?.use { dst ->
                source.inputStream().use { src -> src.copyTo(dst) }
            } ?: return false
            true
        } else {
            val dir = context.getExternalFilesDir(Environment.DIRECTORY_DOWNLOADS) ?: return false
            dir.mkdirs()
            source.copyTo(File(dir, source.name), overwrite = true)
            true
        }
    }.getOrDefault(false)
}

private fun copyUriToAppFileAsync(
    context: Context,
    uri: Uri,
    subfolder: String,
    mainHandler: Handler,
    forceExtension: String? = null,
    onDone: (File?, String?) -> Unit
) {
    Thread {
        try {
            val rawName = context.contentResolver
                .query(uri, arrayOf(OpenableColumns.DISPLAY_NAME), null, null, null)
                ?.use { cursor ->
                    if (cursor.moveToFirst()) cursor.getString(0) else null
                } ?: "upload_${System.currentTimeMillis()}.bin"
            var safeName = rawName.replace(Regex("[^a-zA-Z0-9._-]"), "_")
            if (forceExtension != null && !safeName.endsWith(forceExtension, ignoreCase = true)) {
                safeName += forceExtension
            }
            val dir = File(context.filesDir, subfolder).apply { mkdirs() }
            val outFile = File(dir, safeName)
            val input = context.contentResolver.openInputStream(uri)
                ?: throw IllegalStateException("Cannot open selected file")
            input.use { src ->
                outFile.outputStream().use { dst -> src.copyTo(dst) }
            }
            mainHandler.post { onDone(outFile, null) }
        } catch (e: Exception) {
            mainHandler.post { onDone(null, e.message ?: "Copy failed") }
        }
    }.start()
}

internal fun fmt(value: Double, decimals: Int): String =
    String.format(Locale.US, "%.${decimals}f", value)
