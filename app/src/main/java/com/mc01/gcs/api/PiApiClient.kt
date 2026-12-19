package com.mc01.gcs.api

import com.google.gson.Gson
import okhttp3.*
import okhttp3.MediaType.Companion.toMediaType
import okhttp3.RequestBody.Companion.asRequestBody
import okhttp3.RequestBody.Companion.toRequestBody
import java.io.File
import java.io.IOException
import java.util.concurrent.TimeUnit

class PiApiClient(private var host: String = "192.168.4.1:8000") {

    private val gson = Gson()
    private val jsonType = "application/json; charset=utf-8".toMediaType()
    private val client = OkHttpClient.Builder()
        .connectTimeout(5, TimeUnit.SECONDS)
        .readTimeout(60, TimeUnit.SECONDS)
        .writeTimeout(120, TimeUnit.SECONDS)
        .build()

    private var ws: WebSocket? = null

    fun baseUrl() = "http://$host"
    fun videoFeedUrl(cam: String, overlay: Boolean = true) =
        "${baseUrl()}/video_feed?cam=$cam&overlay=$overlay"

    fun connectTelemetry(
        onPacket: (TelemetryPacket) -> Unit,
        onStateChange: (Boolean) -> Unit
    ) {
        ws?.cancel()
        val request = Request.Builder().url("ws://$host/ws/telemetry").build()
        ws = client.newWebSocket(request, object : WebSocketListener() {
            override fun onOpen(webSocket: WebSocket, response: Response) {
                onStateChange(true)
            }

            override fun onMessage(webSocket: WebSocket, text: String) {
                runCatching { gson.fromJson(text, TelemetryPacket::class.java) }
                    .onSuccess(onPacket)
            }

            override fun onClosed(webSocket: WebSocket, code: Int, reason: String) {
                onStateChange(false)
            }

            override fun onFailure(webSocket: WebSocket, t: Throwable, response: Response?) {
                onStateChange(false)
            }
        })
    }

    fun disconnectTelemetry() {
        ws?.close(1000, "App closed")
        ws = null
    }

    fun postMission(mission: MissionPayload, onResult: (Boolean, String) -> Unit) {
        postJson("/mission", mission, onResult)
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

    fun testMotor(throttlePct: Int, durationMs: Int = 2000, onResult: (Boolean, String) -> Unit) {
        val safeThrottle = throttlePct.coerceIn(0, 20)
        val safeDuration = durationMs.coerceIn(200, 3000)
        postJson("/test/motor", mapOf("throttle_pct" to safeThrottle, "duration_ms" to safeDuration), onResult)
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
