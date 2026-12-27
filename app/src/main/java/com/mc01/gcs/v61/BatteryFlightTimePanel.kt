@file:OptIn(ExperimentalMaterial3Api::class)

package com.mc01.gcs.v61

import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.*
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.*
import androidx.compose.runtime.*
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import java.util.Locale

private val PanelBg = Color(0xCC0E1826)
private val AccentGreen = Color(0xFF00E676)
private val AccentCyan = Color(0xFF00E5FF)
private val AccentAmber = Color(0xFFFFCA28)
private val AccentRed = Color(0xFFFF5252)

@Composable
fun Sim3DBatteryHudCard(
    simState: SimBatteryState,
    profile: BatteryProfile,
    preflight: PreflightEndurance? = null,
    onConfigureBattery: () -> Unit,
    modifier: Modifier = Modifier
) {
    val barColor = when {
        simState.lowBattRtl -> AccentRed
        simState.socPct < 35.0 -> AccentAmber
        else -> AccentGreen
    }
    val frac = (simState.socPct / 100.0).toFloat().coerceIn(0f, 1f)

    Column(
        modifier = modifier
            .background(PanelBg, RoundedCornerShape(10.dp))
            .border(1.dp, if (simState.lowBattRtl) AccentRed else Color(0x4400E5FF), RoundedCornerShape(10.dp))
            .clickable { onConfigureBattery() }
            .padding(9.dp),
        verticalArrangement = Arrangement.spacedBy(4.dp)
    ) {
        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.SpaceBetween,
            verticalAlignment = Alignment.CenterVertically
        ) {
            Text(
                text = if (simState.lowBattRtl) "SIM BATT • LOW RTL!" else "3D SIM ENDURANCE",
                color = barColor,
                fontSize = 11.sp,
                fontWeight = FontWeight.Bold
            )
            Text(
                text = "${profile.capacityMah.toInt()}mAh ${profile.cells}S ${profile.chemistry.name}",
                color = Color(0xFFB0BEC5),
                fontSize = 10.sp
            )
        }

        Box(
            modifier = Modifier
                .fillMaxWidth()
                .height(6.dp)
                .clip(RoundedCornerShape(3.dp))
                .background(Color(0x33FFFFFF))
        ) {
            Box(
                modifier = Modifier
                    .fillMaxWidth(frac)
                    .fillMaxHeight()
                    .background(barColor)
            )
        }

        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.SpaceBetween
        ) {
            Text("REM ${simState.estRemainingMin}m", color = Color.White, fontSize = 11.sp, fontWeight = FontWeight.SemiBold)
            Text("${simState.estRangeKm} km", color = AccentCyan, fontSize = 11.sp, fontWeight = FontWeight.SemiBold)
            Text("${simState.socPct.toInt()}%", color = barColor, fontSize = 11.sp, fontWeight = FontWeight.Bold)
        }

        val cutTag = if (simState.motorCut) " • MOTOR CUT" else ""
        Text(
            text = "${simState.vbat}V | ${simState.amps}A (${simState.powerW}W) | Used ${simState.mahUsed.toInt()}mAh$cutTag",
            color = Color(0xFFCFD8DC),
            fontSize = 10.sp
        )

        if (preflight != null && preflight.missionEstMin > 0.0) {
            val mColor = when (preflight.verdict) {
                "INSUFFICIENT_BATTERY" -> AccentRed
                "TIGHT_MARGIN" -> AccentAmber
                else -> AccentGreen
            }
            Text(
                text = "Mission ${preflight.missionEstMin}m / ${preflight.estTotalFlightMin}m (Margin ${preflight.missionMarginMin}m • ${preflight.verdict})",
                color = mColor,
                fontSize = 10.sp,
                fontWeight = FontWeight.Medium
            )
        }
    }
}

@Composable
fun Sim3DCopilotAndBatteryHud(
    copilotState: CopilotSimState,
    simBattery: SimBatteryState,
    profile: BatteryProfile,
    preflight: PreflightEndurance? = null,
    onTogglePiAlive: () -> Unit,
    onToggleGpsSpoof: () -> Unit,
    onToggleVisionValid: () -> Unit,
    onConfigureBattery: () -> Unit,
    modifier: Modifier = Modifier
) {
    Column(
        modifier = modifier,
        verticalArrangement = Arrangement.spacedBy(6.dp)
    ) {
        val ekfColor = when (copilotState.ekfSource) {
            EkfSourceSet.SRC2_VISION -> AccentGreen
            EkfSourceSet.SRC1_GPS -> AccentCyan
            EkfSourceSet.SRC3_HOLD -> AccentAmber
        }

        Column(
            modifier = Modifier
                .fillMaxWidth()
                .background(PanelBg, RoundedCornerShape(10.dp))
                .border(
                    1.dp,
                    if (copilotState.watchdogTripped) AccentRed else ekfColor.copy(alpha = 0.55f),
                    RoundedCornerShape(10.dp)
                )
                .padding(9.dp),
            verticalArrangement = Arrangement.spacedBy(4.dp)
        ) {
            Row(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.SpaceBetween
            ) {
                Text(
                    text = "FC ${copilotState.fcMode.name} • ${copilotState.stage.name}",
                    color = Color.White,
                    fontSize = 11.sp,
                    fontWeight = FontWeight.Bold
                )
                Text(
                    text = "SEQ ${copilotState.missionSeq} • LEAD ${copilotState.turnLeadDistM}m",
                    color = AccentCyan,
                    fontSize = 10.sp
                )
            }
            Text(
                text = "${copilotState.ekfSource.label} (${copilotState.ekfReason})",
                color = ekfColor,
                fontSize = 10.sp,
                fontWeight = FontWeight.SemiBold
            )
            Text(
                text = "RC-less / Pitot-less (TRIM 58% • MAX BANK 45° • ${copilotState.unifiedItemCount} FC items)",
                color = Color(0xFFB0BEC5),
                fontSize = 9.sp
            )
            Text(
                text = copilotState.lastEvent,
                color = if (copilotState.watchdogTripped) AccentRed else Color(0xFFE1F5FE),
                fontSize = 10.sp
            )
            Row(horizontalArrangement = Arrangement.spacedBy(4.dp), modifier = Modifier.fillMaxWidth()) {
                FilterChip(
                    selected = !copilotState.piAlive,
                    onClick = onTogglePiAlive,
                    label = { Text(if (copilotState.piAlive) "Kill Pi" else "Boot Pi", fontSize = 9.sp, maxLines = 1) },
                    modifier = Modifier.height(28.dp)
                )
                FilterChip(
                    selected = copilotState.gpsSpoofSuspected,
                    onClick = onToggleGpsSpoof,
                    label = { Text("Spoof GPS", fontSize = 9.sp, maxLines = 1) },
                    modifier = Modifier.height(28.dp)
                )
                FilterChip(
                    selected = !copilotState.visionValid,
                    onClick = onToggleVisionValid,
                    label = { Text("Drop Cam", fontSize = 9.sp, maxLines = 1) },
                    modifier = Modifier.height(28.dp)
                )
            }
        }

        Sim3DBatteryHudCard(
            simState = simBattery,
            profile = profile,
            preflight = preflight,
            onConfigureBattery = onConfigureBattery,
            modifier = Modifier.fillMaxWidth()
        )
    }
}

@Composable
fun BatteryConfigDialog(
    initial: BatteryProfile,
    onDismiss: () -> Unit,
    onSave: (BatteryProfile) -> Unit
) {
    var capText by remember { mutableStateOf(initial.capacityMah.toInt().toString()) }
    var cells by remember { mutableStateOf(initial.cells) }
    var chem by remember { mutableStateOf(initial.chemistry) }
    var cruiseAmpText by remember { mutableStateOf(initial.cruiseCurrentA.toString()) }
    var reservePctText by remember { mutableStateOf(((1.0 - initial.usableFraction) * 100.0).toInt().toString()) }

    val previewCap = capText.toDoubleOrNull()?.coerceIn(500.0, 50000.0) ?: initial.capacityMah
    val previewAmps = cruiseAmpText.toDoubleOrNull()?.coerceIn(2.0, 80.0) ?: initial.cruiseCurrentA
    val previewRes = (reservePctText.toDoubleOrNull() ?: 20.0).coerceIn(5.0, 50.0)
    val previewProf = initial.copy(
        capacityMah = previewCap,
        cells = cells,
        chemistry = chem,
        cruiseCurrentA = previewAmps,
        usableFraction = 1.0 - (previewRes / 100.0)
    )
    val previewMin = ((previewProf.usableWh() / previewProf.cruiseWatts()) * 60.0)
    val previewKm = (previewMin * 60.0 * previewProf.cruiseSpeedMs) / 1000.0

    AlertDialog(
        onDismissRequest = onDismiss,
        title = { Text("Battery Capacity & Flight-Time Setup", fontSize = 16.sp, fontWeight = FontWeight.Bold) },
        text = {
            Column(verticalArrangement = Arrangement.spacedBy(8.dp)) {
                Text(
                    text = "Est. Endurance: ${String.format(Locale.US, "%.1f", previewMin)} min • Range: ${String.format(Locale.US, "%.1f", previewKm)} km (${String.format(Locale.US, "%.1f", previewProf.usableWh())} Wh usable)",
                    color = AccentGreen,
                    fontSize = 12.sp,
                    fontWeight = FontWeight.SemiBold
                )
                OutlinedTextField(
                    value = capText,
                    onValueChange = { capText = it.filter { ch -> ch.isDigit() } },
                    label = { Text("Battery Capacity (mAh)") },
                    singleLine = true,
                    modifier = Modifier.fillMaxWidth()
                )
                Row(horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                    listOf(3, 4, 6).forEach { s ->
                        FilterChip(selected = cells == s, onClick = { cells = s }, label = { Text("${s}S", fontSize = 11.sp) })
                    }
                }
                Row(horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                    BatteryChemistry.entries.forEach { c ->
                        FilterChip(selected = chem == c, onClick = { chem = c }, label = { Text(c.name, fontSize = 11.sp) })
                    }
                }
                Row(horizontalArrangement = Arrangement.spacedBy(8.dp), modifier = Modifier.fillMaxWidth()) {
                    OutlinedTextField(
                        value = cruiseAmpText,
                        onValueChange = { cruiseAmpText = it.filter { ch -> ch.isDigit() || ch == '.' } },
                        label = { Text("Cruise Draw (A)") },
                        singleLine = true,
                        modifier = Modifier.weight(1f)
                    )
                    OutlinedTextField(
                        value = reservePctText,
                        onValueChange = { reservePctText = it.filter { ch -> ch.isDigit() } },
                        label = { Text("Reserve (%)") },
                        singleLine = true,
                        modifier = Modifier.weight(1f)
                    )
                }
            }
        },
        confirmButton = {
            Button(onClick = { onSave(previewProf) }) {
                Text("Save & Sync to Pi")
            }
        },
        dismissButton = {
            TextButton(onClick = onDismiss) { Text("Cancel") }
        }
    )
}
