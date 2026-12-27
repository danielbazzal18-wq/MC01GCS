package com.mc01.gcs.api

import android.os.Handler
import android.os.Looper
import com.google.gson.Gson
import okhttp3.*
import okhttp3.MediaType.Companion.toMediaType
import okhttp3.RequestBody.Companion.asRequestBody
import okhttp3.RequestBody.Companion.toRequestBody
import java.io.File
import java.io.IOException
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicBoolean
import java.util.concurrent.atomic.AtomicInteger

class ComputerApiClient(private var host: String = "192.168.4.1:8000") {

    private val gson = Gson()
    private val jsonType = "application/json; charset=utf-8".toMediaType()
    private val mainHandler = Handler(Looper.getMainLooper())
    private val client = OkHttpClient.Builder()
        .connectTimeout(6, TimeUnit.SECONDS)
        .readTimeout(60, TimeUnit.SECONDS)
        .writeTimeout(120, TimeUnit.SECONDS)
        .pingInterval(10, TimeUnit.SECONDS)
        .build()

    private var ws: WebSocket? = null
    private val wsGeneration = AtomicInteger(0)
    private val manuallyClosed = AtomicBoolean(false)
    private var autoReconnectEnabled = true
    private var reconnectRunnable: Runnable? = null

    fun currentHost(): String = host
    fun baseUrl(): String = "http://$host"

    fun hostWithoutPort(): String {
        val clean = host.trim().removePrefix("http://").removePrefix("https://").removePrefix("ws://").trimEnd('/')
        val slashIdx = clean.indexOf('/')
        val authority = if (slashIdx >= 0) clean.substring(0, slashIdx) else clean
        val colonIdx = authority.lastIndexOf(':')
        return if (colonIdx > 0) authority.substring(0, colonIdx) else authority
    }

    fun videoFeedUrl(
        cam: String,
        overlay: Boolean = true,
        quality: String = "ground",
        allowArmed: Boolean = false
    ): String = "${baseUrl()}/video_feed?cam=$cam&overlay=$overlay&quality=$quality&allow_armed=$allowArmed"

    fun webRtcPlayerUrl(cam: String, webrtcPort: Int = 8889): String =
        "http://${hostWithoutPort()}:$webrtcPort/$cam"

    fun setAutoReconnect(enabled: Boolean) {
        autoReconnectEnabled = enabled
        if (!enabled) {
            cancelScheduledReconnect()
        }
    }

    fun connectTelemetry(
        autoReconnect: Boolean = true,
        onPacket: (TelemetryPacket) -> Unit,
        onStateChange: (LinkState) -> Unit
    ) {
        autoReconnectEnabled = autoReconnect
        manuallyClosed.set(false)
        cancelScheduledReconnect()
        openWebSocketInternal(isRetry = false, onPacket = onPacket, onStateChange = onStateChange)
    }

    private fun openWebSocketInternal(
        isRetry: Boolean,
        onPacket: (TelemetryPacket) -> Unit,
        onStateChange: (LinkState) -> Unit
    ) {
        val gen = wsGeneration.incrementAndGet()
        ws?.cancel()
        onStateChange(if (isRetry) LinkState.RECONNECTING else LinkState.CONNECTING)

        val request = Request.Builder().url("ws://$host/ws/telemetry").build()
        ws = client.newWebSocket(request, object : WebSocketListener() {
            override fun onOpen(webSocket: WebSocket, response: Response) {
                if (gen != wsGeneration.get()) return
                onStateChange(LinkState.CONNECTED)
            }

            override fun onMessage(webSocket: WebSocket, text: String) {
                if (gen != wsGeneration.get()) return
                runCatching { gson.fromJson(text, TelemetryPacket::class.java) }
                    .onSuccess(onPacket)
            }

            override fun onClosed(webSocket: WebSocket, code: Int, reason: String) {
                if (gen != wsGeneration.get()) return
                handleDisconnect(onPacket, onStateChange)
            }

            override fun onFailure(webSocket: WebSocket, t: Throwable, response: Response?) {
                if (gen != wsGeneration.get()) return
                handleDisconnect(onPacket, onStateChange)
            }
        })
    }

    private fun handleDisconnect(
        onPacket: (TelemetryPacket) -> Unit,
        onStateChange: (LinkState) -> Unit
    ) {
        if (!manuallyClosed.get() && autoReconnectEnabled) {
            onStateChange(LinkState.RECONNECTING)
            cancelScheduledReconnect()
            val task = Runnable {
                if (!manuallyClosed.get() && autoReconnectEnabled) {
                    openWebSocketInternal(isRetry = true, onPacket = onPacket, onStateChange = onStateChange)
                }
            }
            reconnectRunnable = task
            mainHandler.postDelayed(task, 2500L)
        } else {
            onStateChange(LinkState.DISCONNECTED)
        }
    }

    private fun cancelScheduledReconnect() {
        reconnectRunnable?.let { mainHandler.removeCallbacks(it) }
        reconnectRunnable = null
    }

    fun disconnectTelemetry() {
        manuallyClosed.set(true)
        wsGeneration.incrementAndGet()
        cancelScheduledReconnect()
        ws?.close(1000, "Disconnected")
        ws?.cancel()
        ws = null
    }

    fun postMission(mission: MissionPayload, onResult: (Boolean, String) -> Unit) {
        postJson("/mission", mission, onResult)
    }

    fun postWeatherAdjustments(payload: WeatherAdjustmentPayload, onResult: (Boolean, String) -> Unit) {
        postJson("/weather/adjust", payload, onResult)
    }

    fun uploadMapFile(file: File, mapType: String, onResult: (Boolean, String) -> Unit) {
        val body = MultipartBody.Builder().setType(MultipartBody.FORM)
            .addFormDataPart("type", mapType)
            .addFormDataPart(
                "file",
                file.name,
                file.asRequestBody("application/octet-stream".toMediaType())
            )
            .build()
        val req = Request.Builder().url("${baseUrl()}/maps/upload").post(body).build()
        enqueue(req, onResult)
    }

    fun testServo(channel: Int, pwm: Int, durationMs: Int = 1000, onResult: (Boolean, String) -> Unit) {
        postJson("/test/servo", mapOf("channel" to channel, "pwm" to pwm, "duration_ms" to durationMs), onResult)
    }

    fun sendSimServos(channels: Map<Int, Int>, durationMs: Int = 400, onResult: (Boolean, String) -> Unit) {
        val stringKeyed = channels.mapKeys { it.key.toString() }
        postJson("/test/servos", mapOf("channels" to stringKeyed, "duration_ms" to durationMs), onResult)
    }

    fun centerServos(onResult: (Boolean, String) -> Unit) {
        postJson("/test/servo/center", emptyMap<String, Any>(), onResult)
    }

    fun testMotor(
        throttlePct: Int,
        durationMs: Int = 2000,
        motorIndex: Int = 0,
        onResult: (Boolean, String) -> Unit
    ) {
        val safeThrottle = throttlePct.coerceIn(0, 20)
        val safeDuration = durationMs.coerceIn(200, 3000)
        postJson(
            "/test/motor",
            mapOf(
                "throttle_pct" to safeThrottle,
                "duration_ms" to safeDuration,
                "motor_index" to motorIndex.coerceIn(0, 4)
            ),
            onResult
        )
    }

    fun stopTests(onResult: (Boolean, String) -> Unit) {
        postJson("/test/stop", emptyMap<String, Any>(), onResult)
    }

    fun updateVisionConfig(config: VisionConfig, onResult: (Boolean, String) -> Unit) {
        val body = gson.toJson(config).toRequestBody(jsonType)
        val req = Request.Builder().url("${baseUrl()}/vision/config").patch(body).build()
        enqueue(req, onResult)
    }

    fun uploadStage2Model(modelFile: File, labelsFile: File?, onResult: (Boolean, String) -> Unit) {
        val builder = MultipartBody.Builder().setType(MultipartBody.FORM)
            .addFormDataPart(
                "model",
                modelFile.name,
                modelFile.asRequestBody("application/octet-stream".toMediaType())
            )
        if (labelsFile != null) {
            builder.addFormDataPart(
                "labels",
                labelsFile.name,
                labelsFile.asRequestBody("text/plain".toMediaType())
            )
        }
        val req = Request.Builder().url("${baseUrl()}/stage2/model").post(builder.build()).build()
        enqueue(req, onResult)
    }

    fun getHealth(onResult: (Boolean, String) -> Unit) {
        val req = Request.Builder().url("${baseUrl()}/health").get().build()
        enqueue(req, onResult)
    }

    fun postBatteryConfig(profileJson: String, onResult: (Boolean, String) -> Unit) {
        val body = profileJson.toRequestBody(jsonType)
        val req = Request.Builder().url("${baseUrl()}/battery/config").post(body).build()
        enqueue(req, onResult)
    }

    fun postCopilotMissionSync(
        stage1Wps: List<Map<String, Any>>,
        s2Wp: Map<String, Any>?,
        loiterPts: List<Map<String, Any>>,
        loiterJumpRepeats: Int = 3,
        fallbackMode: String = "NAV_LAND",
        onResult: (Boolean, String) -> Unit
    ) {
        val payload = linkedMapOf<String, Any?>(
            "stage1_wps" to stage1Wps,
            "s2_wp" to s2Wp,
            "loiter_pts" to loiterPts,
            "loiter_jump_repeats" to loiterJumpRepeats,
            "fallback_mode" to fallbackMode
        )
        postJson("/copilot/sync_mission", payload, onResult)
    }

    private fun postJson(path: String, payload: Any, onResult: (Boolean, String) -> Unit) {
        val body = gson.toJson(payload).toRequestBody(jsonType)
        val req = Request.Builder().url("${baseUrl()}$path").post(body).build()
        enqueue(req, onResult)
    }

    private fun enqueue(req: Request, onResult: (Boolean, String) -> Unit) {
        client.newCall(req).enqueue(object : Callback {
            override fun onFailure(call: Call, e: IOException) {
                onResult(false, e.message ?: "Network error")
            }

            override fun onResponse(call: Call, response: Response) {
                response.use {
                    onResult(it.isSuccessful, it.body?.string() ?: "HTTP ${it.code}")
                }
            }
        })
    }
}
