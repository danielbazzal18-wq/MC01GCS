package com.mc01.gcs

import android.graphics.BitmapFactory
import android.os.Handler
import androidx.compose.foundation.Image
import androidx.compose.foundation.background
import androidx.compose.foundation.layout.*
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.runtime.*
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.ImageBitmap
import androidx.compose.ui.graphics.asImageBitmap
import androidx.compose.ui.layout.ContentScale
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import okhttp3.Call
import okhttp3.OkHttpClient
import okhttp3.Request
import java.io.BufferedInputStream
import java.io.ByteArrayOutputStream
import java.io.EOFException
import java.io.InputStream
import java.util.Locale
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicBoolean

@Composable
internal fun MjpegStreamView(
    streamUrl: String,
    mainHandler: Handler,
    modifier: Modifier = Modifier
) {
    var currentFrame by remember(streamUrl) { mutableStateOf<ImageBitmap?>(null) }
    var streamStatus by remember(streamUrl) { mutableStateOf("Connecting to camera...") }
    var streamFps by remember(streamUrl) { mutableDoubleStateOf(0.0) }

    DisposableEffect(streamUrl) {
        val stopped = AtomicBoolean(false)
        var activeCall: Call? = null

        val http = OkHttpClient.Builder()
            .connectTimeout(5, TimeUnit.SECONDS)
            .readTimeout(15, TimeUnit.SECONDS)
            .retryOnConnectionFailure(true)
            .build()

        val worker = Thread {
            while (!stopped.get()) {
                try {
                    val req = Request.Builder()
                        .url(streamUrl)
                        .header("Cache-Control", "no-cache")
                        .header("Accept", "multipart/x-mixed-replace, image/jpeg, */*")
                        .build()

                    val call = http.newCall(req)
                    activeCall = call
                    call.execute().use { resp ->
                        if (!resp.isSuccessful) {
                            val errText = runCatching { resp.body?.string()?.take(90) }.getOrNull() ?: ""
                            mainHandler.post {
                                streamStatus = "HTTP ${resp.code}: ${errText.ifBlank { "Stream unavailable" }}"
                            }
                            return@use
                        }
                        val bodyStream = resp.body?.byteStream() ?: return@use
                        val bis = BufferedInputStream(bodyStream, 32 * 1024)
                        var fpsFrames = 0
                        var fpsWindowStart = System.currentTimeMillis()

                        while (!stopped.get()) {
                            val jpegBytes = readNextMjpegFrame(bis) ?: break
                            val bmp = BitmapFactory.decodeByteArray(jpegBytes, 0, jpegBytes.size)
                            if (bmp != null) {
                                val img = bmp.asImageBitmap()
                                fpsFrames += 1
                                val now = System.currentTimeMillis()
                                val elapsed = now - fpsWindowStart
                                val fpsNow = if (elapsed >= 1000L) {
                                    val calc = (fpsFrames * 1000.0) / elapsed.toDouble()
                                    fpsFrames = 0
                                    fpsWindowStart = now
                                    calc
                                } else {
                                    -1.0
                                }
                                mainHandler.post {
                                    if (!stopped.get()) {
                                        currentFrame = img
                                        streamStatus = ""
                                        if (fpsNow >= 0.0) {
                                            streamFps = fpsNow
                                        }
                                    }
                                }
                            }
                        }
                    }
                } catch (e: Exception) {
                    if (!stopped.get()) {
                        mainHandler.post {
                            streamStatus = "Reconnecting... (${e.message?.take(48) ?: "stream interrupted"})"
                        }
                    }
                }

                if (!stopped.get()) {
                    try {
                        Thread.sleep(1500L)
                    } catch (_: InterruptedException) {
                        break
                    }
                }
            }
        }.apply {
            name = "gs-mjpeg-reader"
            isDaemon = true
            start()
        }

        onDispose {
            stopped.set(true)
            runCatching { activeCall?.cancel() }
            worker.interrupt()
        }
    }

    Box(
        modifier = modifier
            .fillMaxSize()
            .background(Color.Black),
        contentAlignment = Alignment.Center
    ) {
        val frame = currentFrame
        if (frame != null) {
            Image(
                bitmap = frame,
                contentDescription = "Live camera feed",
                contentScale = ContentScale.Fit,
                modifier = Modifier.fillMaxSize()
            )
            if (streamFps > 0.1) {
                Surface(
                    color = Color(0x99061626),
                    shape = RoundedCornerShape(6.dp),
                    modifier = Modifier
                        .align(Alignment.TopStart)
                        .padding(6.dp)
                ) {
                    Text(
                        text = "LIVE ${String.format(Locale.US, "%.1f", streamFps)} FPS",
                        color = Color(0xFF80DEEA),
                        fontSize = 10.sp,
                        fontWeight = FontWeight.Bold,
                        modifier = Modifier.padding(horizontal = 6.dp, vertical = 2.dp)
                    )
                }
            }
        } else {
            Text(
                text = streamStatus.ifEmpty { "Waiting for first frame..." },
                color = Color(0xFFB0BEC5),
                fontSize = 12.sp
            )
        }
    }
}

private fun readHeaderLine(input: InputStream): String? {
    val sb = StringBuilder(64)
    while (true) {
        val b = input.read()
        if (b == -1) {
            return if (sb.isEmpty()) null else sb.toString()
        }
        if (b == '\n'.code) {
            if (sb.isNotEmpty() && sb[sb.length - 1] == '\r') {
                sb.deleteCharAt(sb.length - 1)
            }
            return sb.toString()
        }
        sb.append(b.toChar())
        if (sb.length > 1024) return sb.toString()
    }
}

private fun readExactBytes(input: InputStream, count: Int): ByteArray {
    val buf = ByteArray(count)
    var offset = 0
    while (offset < count) {
        val n = input.read(buf, offset, count - offset)
        if (n <= 0) throw EOFException("Unexpected EOF while reading MJPEG frame")
        offset += n
    }
    return buf
}

private fun readNextMjpegFrame(input: BufferedInputStream): ByteArray? {
    // Parse multipart part headers until blank line
    var contentLength = -1
    var sawHeader = false
    while (true) {
        val line = readHeaderLine(input) ?: return null
        val trimmed = line.trim()
        if (trimmed.isEmpty()) {
            if (sawHeader) break
            continue
        }
        sawHeader = true
        val lower = trimmed.lowercase(Locale.US)
        if (lower.startsWith("content-length:")) {
            contentLength = trimmed.substringAfter(":").trim().toIntOrNull() ?: -1
        }
    }

    if (contentLength in 100..5_000_000) {
        return readExactBytes(input, contentLength)
    }

    // Fallback: scan JPEG SOI (0xFF 0xD8) to EOI (0xFF 0xD9) if server omits Content-Length
    val out = ByteArrayOutputStream(32 * 1024)
    var prev = -1
    var capturing = false
    while (true) {
        val cur = input.read()
        if (cur == -1) return null
        if (!capturing) {
            if (prev == 0xFF && cur == 0xD8) {
                out.write(0xFF)
                out.write(0xD8)
                capturing = true
            }
        } else {
            out.write(cur)
            if (prev == 0xFF && cur == 0xD9) {
                return out.toByteArray()
            }
            if (out.size() > 5_000_000) return null
        }
        prev = cur
    }
}
