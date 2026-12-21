package com.mc01.gcs

import android.os.Handler
import com.google.gson.JsonParser
import com.mc01.gcs.api.FlightWeather
import com.mc01.gcs.api.FrameType
import com.mc01.gcs.api.Waypoint
import com.mc01.gcs.api.WeatherAdjustmentPayload
import okhttp3.OkHttpClient
import okhttp3.Request
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import java.util.concurrent.TimeUnit
import kotlin.math.*

internal data class LegWindComponents(
    val headwindKmh: Double,   // positive = headwind, negative = tailwind
    val crosswindKmh: Double,  // positive = wind from RIGHT (crab right / +deg)
    val crabAngleDeg: Double
)

internal fun compassDir(deg: Double): String {
    val dirs = arrayOf("N", "NNE", "NE", "ENE", "E", "ESE", "SE", "SSE", "S", "SSW", "SW", "WSW", "W", "WNW", "NW", "NNW")
    val norm = ((deg % 360.0) + 360.0) % 360.0
    val idx = ((norm + 11.25) / 22.5).toInt() % 16
    return dirs[idx]
}

internal fun weatherCodeSummary(code: Int): String = when (code) {
    0 -> "Clear Sky"
    1 -> "Mostly Clear"
    2 -> "Partly Cloudy"
    3 -> "Overcast"
    45, 48 -> "Fog / Mist"
    51, 53, 55 -> "Light Drizzle"
    61, 63, 65 -> "Rain"
    71, 73, 75 -> "Snow"
    80, 81, 82 -> "Rain Showers"
    95, 96, 99 -> "Thunderstorm"
    else -> "Variable Sky"
}

internal fun classifyTurbulence(windSpeedKmh: Double, windGustKmh: Double): String {
    val spread = (windGustKmh - windSpeedKmh).coerceAtLeast(0.0)
    return when {
        windGustKmh >= 48.0 || spread >= 22.0 -> "SEVERE"
        windGustKmh >= 34.0 || spread >= 13.0 -> "MODERATE"
        windGustKmh >= 18.0 || spread >= 6.0 -> "LIGHT"
        else -> "CALM"
    }
}

internal fun computeLegWindComponents(
    trackHeadingDeg: Double,
    weather: FlightWeather,
    airspeedMs: Double
): LegWindComponents {
    val relRad = Math.toRadians(weather.windFromDeg - trackHeadingDeg)
    val headKmh = weather.windSpeedKmh * cos(relRad)
    val crossKmh = weather.windSpeedKmh * sin(relRad)
    val crossMs = crossKmh / 3.6
    val ratio = (crossMs / airspeedMs.coerceAtLeast(6.0)).coerceIn(-0.65, 0.65)
    val crabDeg = Math.toDegrees(asin(ratio))
    return LegWindComponents(
        headwindKmh = headKmh,
        crosswindKmh = crossKmh,
        crabAngleDeg = crabDeg
    )
}

internal fun dominantTrackHeadingDeg(waypoints: List<Waypoint>): Double {
    if (waypoints.size < 2) return 270.0
    var sumX = 0.0
    var sumY = 0.0
    for (i in 0 until waypoints.lastIndex) {
        val a = waypoints[i]
        val b = waypoints[i + 1]
        val dLat = (b.lat - a.lat) * 111320.0
        val dLon = (b.lon - a.lon) * 111320.0 * cos(Math.toRadians(a.lat)).coerceAtLeast(0.15)
        sumX += dLon
        sumY += dLat
    }
    if (hypot(sumX, sumY) < 1.0) {
        val a = waypoints[0]
        val b = waypoints[1]
        val dLat = (b.lat - a.lat) * 111320.0
        val dLon = (b.lon - a.lon) * 111320.0 * cos(Math.toRadians(a.lat)).coerceAtLeast(0.15)
        return ((Math.toDegrees(atan2(dLon, dLat)) % 360.0) + 360.0) % 360.0
    }
    return ((Math.toDegrees(atan2(sumX, sumY)) % 360.0) + 360.0) % 360.0
}

internal fun computeWeatherAdjustments(
    weather: FlightWeather,
    waypoints: List<Waypoint>,
    frameType: FrameType,
    enabled: Boolean
): WeatherAdjustmentPayload {
    val trackHdg = dominantTrackHeadingDeg(waypoints)
    val turb = classifyTurbulence(weather.windSpeedKmh, weather.windGustKmh)

    // ISA standard: 15 C, 1013.25 hPa
    val pressureAltDeltaM = (1013.25 - weather.pressureHpa) * 8.3
    val tempDeltaM = (weather.tempC - 15.0) * 36.6
    val densityAltDeltaM = (pressureAltDeltaM + tempDeltaM).roundToInt()

    val gustSpreadMs = ((weather.windGustKmh - weather.windSpeedKmh).coerceAtLeast(0.0)) / 3.6
    val gustMarginMs = if (frameType.isMultirotor) {
        (gustSpreadMs * 0.35).coerceIn(0.0, 4.0)
    } else {
        (gustSpreadMs * 0.55 + (weather.windSpeedKmh / 3.6) * 0.12).coerceIn(0.0, 6.5)
    }
    val targetAirspeed = (frameType.baseCruiseMs + gustMarginMs).coerceIn(
        frameType.baseCruiseMs,
        if (frameType.isMultirotor) 18.0 else 28.0
    )

    val legComp = computeLegWindComponents(trackHdg, weather, targetAirspeed)

    val daComp = (densityAltDeltaM.coerceAtLeast(0) / 280.0) * 1.2
    val headComp = (legComp.headwindKmh.coerceAtLeast(0.0) / 10.0) * 1.5
    val motorCompPct = (daComp + headComp).coerceIn(0.0, 18.0)

    val gainMode = when (turb) {
        "SEVERE" -> "STABILIZE_MAX"
        "MODERATE" -> "DYNAMIC_HIGH"
        "LIGHT" -> if (weather.windSpeedKmh >= 20.0) "DYNAMIC_HIGH" else "NORMAL"
        else -> "NORMAL"
    }

    val safeLimit = frameType.maxSafeGustKmh
    val isPrecipitationRisk = weather.weatherCode >= 61
    val hazard = when {
        weather.windGustKmh >= safeLimit || weather.weatherCode >= 95 -> "EXTREME"
        weather.windGustKmh >= safeLimit * 0.80 || abs(legComp.crosswindKmh) >= safeLimit * 0.60 || isPrecipitationRisk -> "HIGH"
        weather.windGustKmh >= safeLimit * 0.52 || abs(legComp.crosswindKmh) >= safeLimit * 0.35 -> "MODERATE"
        else -> "LOW"
    }

    val failsafeAction = if (weather.windGustKmh >= safeLimit || weather.weatherCode >= 95) {
        "ABORT_OR_RTL"
    } else {
        "NORMAL"
    }

    return WeatherAdjustmentPayload(
        enabled = enabled,
        wind_speed_kmh = (weather.windSpeedKmh * 10.0).roundToInt() / 10.0,
        wind_gust_kmh = (weather.windGustKmh * 10.0).roundToInt() / 10.0,
        wind_from_deg = weather.windFromDeg.roundToInt().toDouble(),
        temp_c = (weather.tempC * 10.0).roundToInt() / 10.0,
        pressure_hpa = (weather.pressureHpa * 10.0).roundToInt() / 10.0,
        density_alt_delta_m = densityAltDeltaM,
        turbulence = turb,
        hazard_index = hazard,
        track_heading_deg = trackHdg.roundToInt().toDouble(),
        crosswind_kmh = (legComp.crosswindKmh * 10.0).roundToInt() / 10.0,
        headwind_kmh = (legComp.headwindKmh * 10.0).roundToInt() / 10.0,
        recommended_crab_deg = (legComp.crabAngleDeg * 10.0).roundToInt() / 10.0,
        target_airspeed_ms = (targetAirspeed * 10.0).roundToInt() / 10.0,
        gust_margin_ms = (gustMarginMs * 10.0).roundToInt() / 10.0,
        autopilot_gain_mode = gainMode,
        motor_power_comp_pct = (motorCompPct * 10.0).roundToInt() / 10.0,
        gust_failsafe_limit_kmh = safeLimit,
        failsafe_action = failsafeAction
    )
}

internal fun fetchFlightTrackWeatherAsync(
    lat: Double,
    lon: Double,
    mainHandler: Handler,
    onDone: (FlightWeather?, String?) -> Unit
) {
    Thread {
        try {
            val latStr = String.format(Locale.US, "%.5f", lat)
            val lonStr = String.format(Locale.US, "%.5f", lon)
            val url = "https://api.open-meteo.com/v1/forecast" +
                "?latitude=$latStr&longitude=$lonStr" +
                "&current=temperature_2m,surface_pressure,cloud_cover,weather_code,wind_speed_10m,wind_direction_10m,wind_gusts_10m" +
                "&hourly=wind_speed_80m,wind_direction_80m" +
                "&forecast_days=1&wind_speed_unit=kmh"

            val http = OkHttpClient.Builder()
                .connectTimeout(10, TimeUnit.SECONDS)
                .readTimeout(12, TimeUnit.SECONDS)
                .build()
            val req = Request.Builder()
                .url(url)
                .header("User-Agent", "GS/0.9")
                .build()

            val body = http.newCall(req).execute().use { resp ->
                if (!resp.isSuccessful) throw IllegalStateException("HTTP ${resp.code}")
                resp.body?.string() ?: throw IllegalStateException("Empty weather response")
            }

            val root = JsonParser.parseString(body).asJsonObject
            val cur = root.getAsJsonObject("current")
                ?: throw IllegalStateException("Missing current weather block")

            val tempC = cur.get("temperature_2m")?.asDouble ?: 18.0
            val pressure = cur.get("surface_pressure")?.asDouble ?: 1013.25
            val cloudCover = cur.get("cloud_cover")?.asInt ?: 35
            val code = cur.get("weather_code")?.asInt ?: 1
            val wind10 = cur.get("wind_speed_10m")?.asDouble ?: 12.0
            val dir10 = cur.get("wind_direction_10m")?.asDouble ?: 270.0
            val gusts10 = cur.get("wind_gusts_10m")?.asDouble ?: (wind10 * 1.35)

            // Prefer 80m altitude wind (typical cruise AGL) if available
            var windAlt = wind10 * 1.15
            var dirAlt = dir10
            runCatching {
                val hourly = root.getAsJsonObject("hourly")
                val wsArr = hourly?.getAsJsonArray("wind_speed_80m")
                val wdArr = hourly?.getAsJsonArray("wind_direction_80m")
                if (wsArr != null && wsArr.size() > 0 && !wsArr[0].isJsonNull) {
                    windAlt = wsArr[0].asDouble
                }
                if (wdArr != null && wdArr.size() > 0 && !wdArr[0].isJsonNull) {
                    dirAlt = wdArr[0].asDouble
                }
            }

            val effectiveGust = max(gusts10, windAlt * 1.25)
            val turb = classifyTurbulence(windAlt, effectiveGust)
            val stamp = SimpleDateFormat("HH:mm", Locale.US).format(Date())

            val parsed = FlightWeather(
                windSpeedKmh = windAlt,
                windGustKmh = effectiveGust,
                windFromDeg = dirAlt,
                tempC = tempC,
                pressureHpa = pressure,
                cloudCoverPct = cloudCover.coerceIn(0, 100),
                weatherCode = code,
                turbulenceLevel = turb,
                source = "Open-Meteo 80m",
                fetchedAt = stamp
            )
            mainHandler.post { onDone(parsed, null) }
        } catch (e: Exception) {
            mainHandler.post { onDone(null, e.message ?: "Weather fetch failed") }
        }
    }.start()
}
