package com.mc01.gcs

import androidx.compose.animation.core.LinearEasing
import androidx.compose.animation.core.RepeatMode
import androidx.compose.animation.core.animateFloat
import androidx.compose.animation.core.infiniteRepeatable
import androidx.compose.animation.core.rememberInfiniteTransition
import androidx.compose.animation.core.tween
import androidx.compose.foundation.BorderStroke
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.material3.CardDefaults
import androidx.compose.material3.darkColorScheme
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.graphics.Brush
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.unit.dp
import com.mc01.gcs.api.FlightWeather
import kotlin.math.sin

internal val SkyGlassColorScheme = darkColorScheme(
    primary = Color(0xFF4FC3F7),
    onPrimary = Color(0xFF041C2C),
    primaryContainer = Color(0xFF154360),
    onPrimaryContainer = Color(0xFFD6F3FF),
    secondary = Color(0xFF80DEEA),
    onSecondary = Color(0xFF052026),
    secondaryContainer = Color(0xCC16334D),
    onSecondaryContainer = Color(0xFFE0F7FA),
    background = Color.Transparent,
    onBackground = Color(0xFFF0F6FC),
    surface = Color(0xB80C1B2E),
    onSurface = Color(0xFFF0F6FC),
    surfaceVariant = Color(0xC811263F),
    onSurfaceVariant = Color(0xFFB8D4EB),
    outline = Color(0x6681D4FA),
    outlineVariant = Color(0x3881D4FA)
)

internal val GlassCardBorder = BorderStroke(1.dp, Color(0x4281D4FA))

@Composable
internal fun glassCardColors() = CardDefaults.cardColors(
    containerColor = Color(0xBA0B1A2D),
    contentColor = Color(0xFFF0F6FC)
)

@Composable
internal fun AnimatedSkyBackdrop(
    weather: FlightWeather,
    enabled: Boolean = true,
    modifier: Modifier = Modifier
) {
    val speedFactor = (weather.windSpeedKmh / 20.0).coerceIn(0.45, 2.4).toFloat()
    val cycleMs = (42000f / speedFactor).toInt().coerceIn(14000, 65000)

    val transition = rememberInfiniteTransition(label = "sky_clouds")
    val driftPhase by transition.animateFloat(
        initialValue = 0f,
        targetValue = 1f,
        animationSpec = infiniteRepeatable(
            animation = tween(durationMillis = cycleMs, easing = LinearEasing),
            repeatMode = RepeatMode.Restart
        ),
        label = "cloud_drift"
    )
    val slowPhase by transition.animateFloat(
        initialValue = 0f,
        targetValue = 1f,
        animationSpec = infiniteRepeatable(
            animation = tween(durationMillis = (cycleMs * 1.75f).toInt(), easing = LinearEasing),
            repeatMode = RepeatMode.Restart
        ),
        label = "cloud_slow"
    )

    val isStormy = weather.weatherCode >= 61 || weather.windGustKmh >= 42.0
    val isOvercast = weather.cloudCoverPct >= 75 || weather.weatherCode in 45..60
    val skyColors = when {
        !enabled -> listOf(
            Color(0xFF0A111A),
            Color(0xFF101925),
            Color(0xFF0C141F)
        )
        isStormy -> listOf(
            Color(0xFF0A1422),
            Color(0xFF1B3048),
            Color(0xFF304B66),
            Color(0xFF1D3044)
        )
        isOvercast -> listOf(
            Color(0xFF0C1E36),
            Color(0xFF1F4267),
            Color(0xFF3E6589),
            Color(0xFF243E59)
        )
        else -> listOf(
            Color(0xFF082040),
            Color(0xFF174B82),
            Color(0xFF357BB8),
            Color(0xFF1A3C60)
        )
    }

    val cloudDensity = (weather.cloudCoverPct / 100f).coerceIn(0.22f, 1.0f)
    val cloudTint = if (isStormy) Color(0xFFA7BCCF) else Color(0xFFF0F8FF)
    val dirSign = if (weather.windFromDeg in 0.0..180.0) -1f else 1f

    Canvas(modifier = modifier.fillMaxSize()) {
        val w = size.width
        val h = size.height

        drawRect(
            brush = Brush.verticalGradient(colors = skyColors),
            size = size
        )

        if (!enabled) return@Canvas

        // Soft upper-right atmospheric sun glow
        val glowCenter = Offset(w * 0.78f, h * 0.16f)
        drawCircle(
            brush = Brush.radialGradient(
                colors = listOf(
                    Color(if (isStormy) 0x1A90CAF9 else 0x38C4EEFF),
                    Color.Transparent
                ),
                center = glowCenter,
                radius = w * 0.44f
            ),
            radius = w * 0.44f,
            center = glowCenter
        )

        fun drawCloudCluster(
            baseFracX: Float,
            fracY: Float,
            scale: Float,
            phase: Float,
            alphaScale: Float
        ) {
            val span = w * 1.40f
            val raw = (baseFracX + dirSign * phase) % 1f
            val norm = if (raw < 0f) raw + 1f else raw
            val cx = -w * 0.20f + norm * span
            val bobY = sin((norm * 6.283f + baseFracX * 5f).toDouble()).toFloat() * 4f
            val cy = h * fracY + bobY
            val baseR = (h * 0.12f) * scale
            val alpha = (0.16f + 0.20f * cloudDensity) * alphaScale

            val puffs = arrayOf(
                Triple(-1.05f, 0.20f, 0.72f),
                Triple(-0.45f, -0.14f, 0.96f),
                Triple(0.22f, -0.05f, 1.06f),
                Triple(0.88f, 0.16f, 0.78f),
                Triple(0.05f, 0.26f, 0.85f)
            )
            for ((dx, dy, rMul) in puffs) {
                val r = baseR * rMul
                val center = Offset(cx + dx * baseR, cy + dy * baseR)
                drawCircle(
                    brush = Brush.radialGradient(
                        colors = listOf(
                            cloudTint.copy(alpha = alpha),
                            cloudTint.copy(alpha = alpha * 0.45f),
                            Color.Transparent
                        ),
                        center = center,
                        radius = r
                    ),
                    radius = r,
                    center = center
                )
            }
        }

        // Far high-altitude clouds
        drawCloudCluster(0.10f, 0.20f, 0.85f, slowPhase, 0.65f)
        drawCloudCluster(0.48f, 0.15f, 0.95f, slowPhase, 0.60f)
        drawCloudCluster(0.84f, 0.26f, 0.75f, slowPhase, 0.55f)

        // Mid-altitude clouds
        drawCloudCluster(0.05f, 0.48f, 1.25f, driftPhase, 0.95f)
        drawCloudCluster(0.38f, 0.62f, 1.15f, driftPhase, 0.85f)
        drawCloudCluster(0.72f, 0.42f, 1.35f, driftPhase, 1.00f)

        // Extra low cloud banks when overcast
        if (weather.cloudCoverPct >= 45) {
            drawCloudCluster(0.22f, 0.78f, 1.40f, driftPhase, 0.75f)
            drawCloudCluster(0.64f, 0.84f, 1.30f, slowPhase, 0.70f)
        }
    }
}
