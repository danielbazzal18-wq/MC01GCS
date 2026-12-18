@file:OptIn(ExperimentalMaterial3Api::class)

package com.mc01.gcs

import android.content.ContentValues
import android.content.Context
import android.database.sqlite.SQLiteDatabase
import android.graphics.Color as AndroidColor
import android.net.Uri
import android.os.Bundle
import android.os.Handler
import android.os.Looper
import android.provider.OpenableColumns
import android.webkit.WebView
import androidx.activity.ComponentActivity
import androidx.activity.compose.rememberLauncherForActivityResult
import androidx.activity.compose.setContent
import androidx.activity.result.contract.ActivityResultContracts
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
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.compose.ui.viewinterop.AndroidView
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
import java.util.concurrent.TimeUnit
import kotlin.math.*

private const val PREFS_NAME = "mc01_gcs_prefs"
private const val KEY_OFFLINE_MAP_PATH = "offline_map_path"
private const val KEY_MAP_LAYER = "map_layer"

private enum class MapLayerMode(val label: String) {
    SATELLITE("SAT"),
    STREET("STREET"),
    OFFLINE("OFFLINE")
}

private data class MbTilesInfo(
    val minZoom: Int,
    val maxZoom: Int,
    val centerLat: Double,
    val centerLon: Double,
    val tileCount: Int,
    val format: String
)

private val EsriSatelliteSource: OnlineTileSourceBase = object : OnlineTileSourceBase(
    "EsriWorldImagery",
    0,
    19,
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

        // Configure osmdroid storage inside app-private filesDir (no external storage permissions needed)
        val osmdroidBase = File(filesDir, "osmdroid").apply { mkdirs() }
        val osmdroidCache = File(osmdroidBase, "tiles").apply { mkdirs() }
        Configuration.getInstance().apply {
            load(applicationContext, getSharedPreferences("osmdroid", Context.MODE_PRIVATE))
            userAgentValue = "MC01GCS/0.3 ($packageName)"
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
    VISION("Vision / S2")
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
    var demFileName by remember { mutableStateOf("elevation_z13.mbtiles") }
    var offlineMapFile by remember { mutableStateOf<File?>(savedOfflineFile) }
    var mapLayerMode by remember { mutableStateOf(savedLayerMode) }
    var lastMapCenter by remember { mutableStateOf(GeoPoint(33.8938, 35.5018)) }
    var lastMapZoom by remember { mutableDoubleStateOf(15.0) }

    fun postStatus(msg: String) {
        mainHandler.post { statusMessage = msg }
    }

    fun selectLayerMode(mode: MapLayerMode) {
        mapLayerMode = mode
        prefs.edit().putString(KEY_MAP_LAYER, mode.name).apply()
    }

    fun activateOfflineFile(file: File) {
        offlineMapFile = file
        mapFileName = file.name
        mapLayerMode = MapLayerMode.OFFLINE
        prefs.edit()
            .putString(KEY_OFFLINE_MAP_PATH, file.absolutePath)
            .putString(KEY_MAP_LAYER, MapLayerMode.OFFLINE.name)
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
            }
        )

        TabRow(selectedTabIndex = selectedTab.ordinal) {
            GcsTab.entries.forEach { tab ->
                val icon = when (tab) {
                    GcsTab.HUD -> Icons.Default.Dashboard
                    GcsTab.MAP -> Icons.Default.Map
                    GcsTab.TESTS -> Icons.Default.Build
                    GcsTab.VISION -> Icons.Default.Videocam
                }
                Tab(
                    selected = selectedTab == tab,
                    onClick = { selectedTab = tab },
                    modifier = Modifier.height(38.dp)
                ) {
                    Row(
                        verticalAlignment = Alignment.CenterVertically,
                        horizontalArrangement = Arrangement.spacedBy(6.dp)
                    ) {
                        Icon(icon, contentDescription = tab.label, modifier = Modifier.size(16.dp))
                        Text(tab.label, fontSize = 13.sp, maxLines = 1)
                    }
                }
            }
        }

        Box(
            modifier = Modifier
                .weight(1f)
                .fillMaxWidth()
                .padding(6.dp)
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
                    mapLayerMode = mapLayerMode,
                    onSelectLayerMode = ::selectLayerMode,
                    onOfflineMapLoaded = ::activateOfflineFile,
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
            }
        }

        Surface(
            color = MaterialTheme.colorScheme.surfaceVariant,
            modifier = Modifier.fillMaxWidth()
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
    onStopAll: () -> Unit
) {
    val fc = telemetry.fc
    val pi = telemetry.pi
    Surface(color = MaterialTheme.colorScheme.surfaceVariant, modifier = Modifier.fillMaxWidth()) {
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
    mapLayerMode: MapLayerMode,
    onSelectLayerMode: (MapLayerMode) -> Unit,
    onOfflineMapLoaded: (File) -> Unit,
    initialCenter: GeoPoint,
    initialZoom: Double,
    onViewportSaved: (GeoPoint, Double) -> Unit,
    onStatus: (String) -> Unit
) {
    val context = LocalContext.current
    var cruiseAltText by remember { mutableStateOf("80") }
    var nextAction by remember { mutableStateOf("NAV") }
    var syncToFc by remember { mutableStateOf(true) }
    var mapViewRef by remember { mutableStateOf<MapView?>(null) }
    var appliedLayerKey by remember { mutableStateOf("") }
    var showMapSettings by remember { mutableStateOf(false) }
    var waypointPendingDelete by remember { mutableStateOf<Waypoint?>(null) }
    var isDownloadingOffline by remember { mutableStateOf(false) }
    var downloadProgressText by remember { mutableStateOf("") }
    var pendingRecenterToOffline by remember { mutableStateOf(false) }

    val latestWaypoints by rememberUpdatedState(waypoints)
    val latestCruiseAlt by rememberUpdatedState(cruiseAltText)
    val latestNextAction by rememberUpdatedState(nextAction)
    val latestOnWaypointsChange by rememberUpdatedState(onWaypointsChange)

    fun removeWaypointAt(seqToRemove: Int) {
        val updated = latestWaypoints
            .filterNot { it.seq == seqToRemove }
            .mapIndexed { idx, item -> item.copy(seq = idx) }
        latestOnWaypointsChange(updated)
        onStatus("Removed WP$seqToRemove (${updated.size} remaining)")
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

    fun startOfflineSatelliteDownload() {
        val mv = mapViewRef
        if (mv == null) {
            onStatus("Map is still loading")
            return
        }
        val bb = mv.boundingBox
        val curZoom = mv.zoomLevelDouble.roundToInt().coerceIn(12, 18)
        isDownloadingOffline = true
        downloadProgressText = "Preparing tiles..."
        onStatus("Downloading offline satellite map for visible area...")

        downloadSatelliteAreaToMbTilesAsync(
            context = context,
            bounds = bb,
            currentZoom = curZoom,
            mainHandler = mainHandler,
            onProgress = { done, total ->
                downloadProgressText = "$done / $total tiles"
                onStatus("Saving offline satellite: $done / $total tiles")
            },
            onComplete = { file, info, err ->
                isDownloadingOffline = false
                downloadProgressText = ""
                if (file != null && info != null) {
                    pendingRecenterToOffline = false
                    onOfflineMapLoaded(file)
                    onStatus("Saved offline satellite: ${file.name} (Z${info.minZoom}-${info.maxZoom}, ${info.tileCount} tiles)")
                } else {
                    onStatus("Offline download failed: ${err ?: "unknown error"}")
                }
            }
        )
    }

    // Confirm removal when user taps a waypoint marker directly on the map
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

    // Map / Offline Download / Files / Altitude settings dialog
    if (showMapSettings) {
        AlertDialog(
            onDismissRequest = { showMapSettings = false },
            title = { Text("Offline Map & Mission Settings") },
            text = {
                Column(
                    modifier = Modifier.verticalScroll(rememberScrollState()),
                    verticalArrangement = Arrangement.spacedBy(8.dp)
                ) {
                    Button(
                        onClick = {
                            showMapSettings = false
                            startOfflineSatelliteDownload()
                        },
                        enabled = !isDownloadingOffline,
                        modifier = Modifier.fillMaxWidth()
                    ) {
                        Icon(Icons.Default.Download, contentDescription = null, modifier = Modifier.size(18.dp))
                        Spacer(Modifier.width(6.dp))
                        Text("Save Current Satellite Area Offline (.mbtiles)")
                    }
                    OutlinedButton(
                        onClick = { mbtilesPicker.launch(arrayOf("*/*")) },
                        modifier = Modifier.fillMaxWidth()
                    ) {
                        Icon(Icons.Default.UploadFile, contentDescription = null, modifier = Modifier.size(18.dp))
                        Spacer(Modifier.width(6.dp))
                        Text("Import QGIS .mbtiles File")
                    }
                    OutlinedTextField(
                        value = cruiseAltText,
                        onValueChange = { cruiseAltText = it.filter(Char::isDigit) },
                        label = { Text("Default Waypoint Altitude (m)") },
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
                        Text("Sync waypoints to CoreWing FC", fontSize = 13.sp, modifier = Modifier.weight(1f))
                        Switch(checked = syncToFc, onCheckedChange = { syncToFc = it })
                    }
                }
            },
            confirmButton = {
                Button(onClick = { showMapSettings = false }) {
                    Text("Done")
                }
            }
        )
    }

    Row(modifier = Modifier.fillMaxSize(), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        // Map Panel
        Box(modifier = Modifier.weight(1.35f).fillMaxHeight()) {
            AndroidView(
                modifier = Modifier.fillMaxSize(),
                factory = { ctx ->
                    MapView(ctx).apply {
                        setTileSource(EsriSatelliteSource)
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
                                    onStatus("Added WP${updated.lastIndex} (${fmt(p.latitude, 5)}, ${fmt(p.longitude, 5)})")
                                }
                                return true
                            }

                            override fun longPressHelper(p: GeoPoint?): Boolean = false
                        })
                        overlays.add(tapOverlay)
                        onResume()
                        mapViewRef = this
                    }
                },
                update = { mapView ->
                    val effectiveMode = if (mapLayerMode == MapLayerMode.OFFLINE && offlineMapFile == null) {
                        MapLayerMode.SATELLITE
                    } else {
                        mapLayerMode
                    }
                    val desiredKey = "${effectiveMode.name}:${offlineMapFile?.absolutePath ?: "NONE"}"
                    if (desiredKey != appliedLayerKey) {
                        appliedLayerKey = desiredKey
                        when (effectiveMode) {
                            MapLayerMode.SATELLITE -> {
                                mapView.setTileProvider(MapTileProviderBasic(context, EsriSatelliteSource))
                                mapView.setTileSource(EsriSatelliteSource)
                                mapView.setUseDataConnection(true)
                                mapView.minZoomLevel = 2.0
                                mapView.maxZoomLevel = 19.0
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
                                            "OfflineMBTiles_${mapFile.name}",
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
                                        mapView.minZoomLevel = info.minZoom.toDouble()
                                        mapView.maxZoomLevel = info.maxZoom.toDouble()

                                        val curZoom = mapView.zoomLevelDouble
                                        val targetZoom = curZoom.coerceIn(info.minZoom.toDouble(), info.maxZoom.toDouble())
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

                    // Keep the first overlay (MapEventsOverlay), refresh markers & route polyline
                    val tapOverlay = mapView.overlays.firstOrNull { it is MapEventsOverlay }
                    mapView.overlays.clear()
                    if (tapOverlay != null) mapView.overlays.add(tapOverlay)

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

            // Floating Top-Left Layer Switcher (SAT / STREET / OFFLINE) + Quick Save Offline
            Surface(
                color = Color(0xCC121212),
                shape = RoundedCornerShape(10.dp),
                modifier = Modifier
                    .align(Alignment.TopStart)
                    .padding(6.dp)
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
                                        MapLayerMode.SATELLITE -> "Layer: Satellite (online + cached)"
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
                        onClick = { startOfflineSatelliteDownload() },
                        enabled = !isDownloadingOffline && mapLayerMode != MapLayerMode.OFFLINE,
                        contentPadding = PaddingValues(horizontal = 8.dp, vertical = 0.dp),
                        modifier = Modifier.height(26.dp)
                    ) {
                        Icon(Icons.Default.Download, contentDescription = "Save Offline", modifier = Modifier.size(13.dp))
                        Spacer(Modifier.width(3.dp))
                        Text(
                            if (isDownloadingOffline) downloadProgressText.ifEmpty { "..." } else "Save Area",
                            fontSize = 10.sp,
                            maxLines = 1
                        )
                    }
                }
            }

            SmallFloatingActionButton(
                onClick = {
                    val fc = telemetry.fc
                    if (fc.lat != 0.0 || fc.lon != 0.0) {
                        mapViewRef?.controller?.animateTo(GeoPoint(fc.lat, fc.lon))
                    } else if (offlineMapFile != null) {
                        val info = runCatching { inspectMbTiles(offlineMapFile) }.getOrNull()
                        if (info != null) {
                            mapViewRef?.controller?.animateTo(GeoPoint(info.centerLat, info.centerLon))
                            mapViewRef?.controller?.setZoom(info.minZoom.toDouble())
                            onStatus("Centered on offline map (${info.minZoom}-${info.maxZoom})")
                        }
                    } else {
                        onStatus("No valid aircraft coordinates yet")
                    }
                },
                modifier = Modifier
                    .align(Alignment.BottomEnd)
                    .padding(10.dp)
            ) {
                Icon(Icons.Default.MyLocation, contentDescription = "Center on aircraft or offline map")
            }
        }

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

        // Compact Waypoints & Mission Panel
        Card(modifier = Modifier.weight(1f).fillMaxHeight()) {
            Column(
                modifier = Modifier
                    .fillMaxSize()
                    .padding(8.dp),
                verticalArrangement = Arrangement.spacedBy(4.dp)
            ) {
                Row(
                    verticalAlignment = Alignment.CenterVertically,
                    horizontalArrangement = Arrangement.spacedBy(4.dp),
                    modifier = Modifier.fillMaxWidth()
                ) {
                    FilterChip(
                        selected = nextAction == "NAV",
                        onClick = { nextAction = "NAV" },
                        label = { Text("NAV", fontSize = 11.sp) },
                        modifier = Modifier.height(30.dp)
                    )
                    FilterChip(
                        selected = nextAction == "STAGE2_HANDOFF",
                        onClick = { nextAction = "STAGE2_HANDOFF" },
                        label = { Text("S2", fontSize = 11.sp) },
                        modifier = Modifier.height(30.dp)
                    )
                    Spacer(Modifier.weight(1f))
                    OutlinedButton(
                        onClick = { showMapSettings = true },
                        contentPadding = PaddingValues(horizontal = 8.dp, vertical = 2.dp),
                        modifier = Modifier.height(30.dp)
                    ) {
                        Icon(Icons.Default.Settings, contentDescription = "Map settings", modifier = Modifier.size(14.dp))
                        Spacer(Modifier.width(4.dp))
                        Text("${cruiseAltText.ifEmpty { "80" }}m / Files", fontSize = 11.sp, maxLines = 1)
                    }
                }

                Text(
                    text = "${mapLayerMode.label}: $mapFileName • FC Sync: ${if (syncToFc) "ON" else "OFF"}",
                    style = MaterialTheme.typography.labelSmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                    maxLines = 1
                )

                HorizontalDivider()

                if (waypoints.isEmpty()) {
                    Box(
                        modifier = Modifier.weight(1f).fillMaxWidth(),
                        contentAlignment = Alignment.Center
                    ) {
                        Text(
                            text = "Tap the map to add waypoints.\nTap any marker or trash icon to remove.",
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
                    Text("Servo Test (4 Channels)", fontWeight = FontWeight.Bold, fontSize = 14.sp)
                    Row(horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                        listOf(2, 3, 4, 5).forEach { ch ->
                            FilterChip(
                                selected = servoChannel == ch,
                                onClick = { servoChannel = ch },
                                label = { Text("CH$ch", fontSize = 11.sp) },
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
        var minZoom = 15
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

        meta["center"]?.split(",")?.mapNotNull { s -> s.trim().toDoubleOrNull() }?.let { parts ->
            if (parts.size >= 2) {
                centerLon = parts[0]
                centerLat = parts[1]
            }
        }

        if (centerLat == null || centerLon == null) {
            meta["bounds"]?.split(",")?.mapNotNull { s -> s.trim().toDoubleOrNull() }?.let { b ->
                if (b.size == 4) {
                    centerLon = (b[0] + b[2]) / 2.0
                    centerLat = (b[1] + b[3]) / 2.0
                }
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
            format = format
        )
    }
}

private fun lonToTileX(lon: Double, zoom: Int): Int {
    val n = 1 shl zoom
    return floor((lon + 180.0) / 360.0 * n).toInt().coerceIn(0, n - 1)
}

private fun latToTileY(lat: Double, zoom: Int): Int {
    val clamped = lat.coerceIn(-85.0511, 85.0511)
    val rad = Math.toRadians(clamped)
    val n = 1 shl zoom
    val y = (1.0 - ln(tan(rad) + 1.0 / cos(rad)) / PI) / 2.0 * n
    return floor(y).toInt().coerceIn(0, n - 1)
}

private fun downloadSatelliteAreaToMbTilesAsync(
    context: Context,
    bounds: BoundingBox,
    currentZoom: Int,
    mainHandler: Handler,
    onProgress: (Int, Int) -> Unit,
    onComplete: (File?, MbTilesInfo?, String?) -> Unit
) {
    Thread {
        var outFile: File? = null
        try {
            val minZ = (currentZoom - 1).coerceIn(12, 17)
            var maxZ = (currentZoom + 2).coerceIn(minZ, 18)

            fun buildTileList(zMin: Int, zMax: Int): List<Triple<Int, Int, Int>> {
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

            // Cap total tile count so downloads stay fast on mobile (~5-25 MB)
            var tilesToFetch = buildTileList(minZ, maxZ)
            while (tilesToFetch.size > 600 && maxZ > minZ) {
                maxZ -= 1
                tilesToFetch = buildTileList(minZ, maxZ)
            }
            if (tilesToFetch.size > 600) {
                throw IllegalStateException("Area too wide (${tilesToFetch.size} tiles). Zoom in closer and try again.")
            }

            val dir = File(context.filesDir, "maps").apply { mkdirs() }
            val file = File(dir, "sat_offline_z${minZ}_${maxZ}_${System.currentTimeMillis() / 1000}.mbtiles")
            outFile = file
            if (file.exists()) file.delete()

            val http = OkHttpClient.Builder()
                .connectTimeout(10, TimeUnit.SECONDS)
                .readTimeout(15, TimeUnit.SECONDS)
                .build()

            val db = SQLiteDatabase.openOrCreateDatabase(file, null)
            var savedCount = 0
            db.use { sqlite ->
                sqlite.execSQL("CREATE TABLE metadata (name TEXT, value TEXT)")
                sqlite.execSQL("CREATE TABLE tiles (zoom_level INTEGER, tile_column INTEGER, tile_row INTEGER, tile_data BLOB)")
                sqlite.execSQL("CREATE UNIQUE INDEX tile_index ON tiles (zoom_level, tile_column, tile_row)")

                val centerLat = (bounds.latNorth + bounds.latSouth) / 2.0
                val centerLon = (bounds.lonWest + bounds.lonEast) / 2.0
                val metaEntries = mapOf(
                    "name" to file.nameWithoutExtension,
                    "type" to "baselayer",
                    "version" to "1.1",
                    "format" to "jpg",
                    "bounds" to "${bounds.lonWest},${bounds.latSouth},${bounds.lonEast},${bounds.latNorth}",
                    "center" to "$centerLon,$centerLat,$currentZoom",
                    "minzoom" to minZ.toString(),
                    "maxzoom" to maxZ.toString()
                )
                metaEntries.forEach { (k, v) ->
                    val cv = ContentValues().apply {
                        put("name", k)
                        put("value", v)
                    }
                    sqlite.insert("metadata", null, cv)
                }

                val total = tilesToFetch.size
                tilesToFetch.forEachIndexed { idx, (z, x, yXyz) ->
                    val url = "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/$z/$yXyz/$x"
                    val req = Request.Builder()
                        .url(url)
                        .header("User-Agent", "MC01GCS/0.3")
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
                        sqlite.insertWithOnConflict("tiles", null, cv, SQLiteDatabase.CONFLICT_REPLACE)
                        savedCount += 1
                    }

                    if ((idx + 1) % 10 == 0 || idx + 1 == total) {
                        val doneNow = idx + 1
                        mainHandler.post { onProgress(doneNow, total) }
                    }
                }
            }

            if (savedCount == 0) {
                file.delete()
                throw IllegalStateException("No satellite tiles downloaded. Check internet connection first.")
            }

            val info = inspectMbTiles(file)
            mainHandler.post { onComplete(file, info, null) }
        } catch (e: Exception) {
            outFile?.delete()
            mainHandler.post { onComplete(null, null, e.message ?: "Download failed") }
        }
    }.start()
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

private fun fmt(value: Double, decimals: Int): String =
    String.format(Locale.US, "%.${decimals}f", value)
