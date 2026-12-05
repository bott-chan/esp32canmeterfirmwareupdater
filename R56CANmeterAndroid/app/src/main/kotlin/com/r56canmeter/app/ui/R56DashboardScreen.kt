package com.r56canmeter.app.ui

import androidx.compose.animation.animateColorAsState
import androidx.compose.foundation.BorderStroke
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
import androidx.compose.foundation.horizontalScroll
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.ExperimentalLayoutApi
import androidx.compose.foundation.layout.FlowRow
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.safeDrawingPadding
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.lazy.LazyColumn
import androidx.compose.foundation.lazy.items
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.HorizontalDivider
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.geometry.CornerRadius
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.geometry.Size
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.r56canmeter.app.alert.AlertHistoryEntry
import com.r56canmeter.app.decoder.AlertSeverity
import com.r56canmeter.app.decoder.N14AlertCode
import com.r56canmeter.app.decoder.PcvDiagState
import com.r56canmeter.app.decoder.R56CanDecoder
import com.r56canmeter.app.decoder.R56MeterState
import com.r56canmeter.app.decoder.ThermostatState
import com.r56canmeter.app.network.DemoFaultType
import com.r56canmeter.app.network.PeerWifiState
import com.r56canmeter.app.protocol.R56UdpPacket
import com.r56canmeter.app.telemetry.OverlaySizeMode
import com.r56canmeter.app.telemetry.OverlayThemeMode
import kotlinx.coroutines.delay
import java.util.Locale
import kotlin.math.abs

private val BgDark = Color(0xFF0A0D12)
private val CardBg = Color(0xFF151B24)
private val CardBorder = Color(0xFF253041)
private val AccentCyan = Color(0xFF00E5FF)
private val AccentGreen = Color(0xFF00E676)
private val AccentAmber = Color(0xFFFFB300)
private val AccentRed = Color(0xFFFF3D57)
private val TextPrimary = Color(0xFFF3F6FA)
private val TextMuted = Color(0xFF8B99AE)

@Composable
fun R56DashboardScreen(
    uiState: R56UiState,
    onSelectTab: (DashboardTab) -> Unit,
    onToggleDemo: () -> Unit,
    onSelectDemoFault: (DemoFaultType) -> Unit,
    onToggleVoice: () -> Unit,
    onResetPeaks: () -> Unit,
    onTogglePeerWifi: () -> Unit,
    onRequestNotificationPermission: () -> Unit,
    onRequestLocalNetworkPermission: () -> Unit,
    onOpenAppSettings: () -> Unit,
    onTestNotification: () -> Unit,
    onClearHistory: () -> Unit,
    onToggleOverlay: () -> Unit,
    onLaunchMapsWithHud: () -> Unit,
    onRequestOverlayPermission: () -> Unit,
    onSelectOverlayTheme: (OverlayThemeMode) -> Unit,
    onSelectOverlaySize: (OverlaySizeMode) -> Unit,
    onSelectOverlayOpacity: (Int) -> Unit,
) {
    val meter = uiState.meter

    Column(
        modifier = Modifier
            .fillMaxSize()
            .background(BgDark)
            .safeDrawingPadding()
            .padding(horizontal = 12.dp, vertical = 8.dp),
    ) {
        TopStatusBar(
            uiState = uiState,
            onToggleDemo = onToggleDemo,
            onToggleVoice = onToggleVoice,
            onResetPeaks = onResetPeaks,
            onToggleOverlay = onToggleOverlay,
            onTogglePeerWifi = onTogglePeerWifi,
        )

        Spacer(modifier = Modifier.height(8.dp))

        ActiveAlertBanner(meter = meter, socketError = uiState.socketError)

        TabSelectorRow(
            selectedTab = uiState.selectedTab,
            alertCount = meter.activeSensorErrors.size +
                (if (meter.n14AlertCode != N14AlertCode.NONE) 1 else 0),
            onSelectTab = onSelectTab,
        )

        Spacer(modifier = Modifier.height(8.dp))

        Box(modifier = Modifier.weight(1f).fillMaxWidth()) {
            when (uiState.selectedTab) {
                DashboardTab.METER -> MeterTab(
                    uiState = uiState,
                    onToggleOverlay = onToggleOverlay,
                    onLaunchMapsWithHud = onLaunchMapsWithHud,
                    onRequestOverlayPermission = onRequestOverlayPermission,
                    onRequestLocalNetworkPermission = onRequestLocalNetworkPermission,
                    onOpenAppSettings = onOpenAppSettings,
                    onTogglePeerWifi = onTogglePeerWifi,
                )
                DashboardTab.N14_DIAG -> N14DiagTab(meter = meter)
                DashboardTab.ALERTS -> AlertsTab(
                    uiState = uiState,
                    onSelectDemoFault = onSelectDemoFault,
                    onToggleVoice = onToggleVoice,
                    onRequestNotificationPermission = onRequestNotificationPermission,
                    onTestNotification = onTestNotification,
                    onClearHistory = onClearHistory,
                    onToggleOverlay = onToggleOverlay,
                    onLaunchMapsWithHud = onLaunchMapsWithHud,
                    onRequestOverlayPermission = onRequestOverlayPermission,
                    onSelectOverlayTheme = onSelectOverlayTheme,
                    onSelectOverlaySize = onSelectOverlaySize,
                    onSelectOverlayOpacity = onSelectOverlayOpacity,
                )
            }
        }
    }
}

@Composable
private fun TopStatusBar(
    uiState: R56UiState,
    onToggleDemo: () -> Unit,
    onToggleVoice: () -> Unit,
    onResetPeaks: () -> Unit,
    onToggleOverlay: () -> Unit,
    onTogglePeerWifi: () -> Unit,
) {
    val meter = uiState.meter
    val (connText, connColor) = when {
        uiState.demoMode -> "DEMO ${String.format(Locale.US, "%.0fHz", meter.rxFps)}" to AccentAmber
        meter.canConnected -> "LIVE ${String.format(Locale.US, "%.0fHz", meter.rxFps)}" to AccentGreen
        uiState.bridgeAckAlive -> "LINK OK (CAN待機)" to AccentCyan
        else -> "WAIT :${R56UdpPacket.UDP_PORT}" to TextMuted
    }
    val healthColor = when {
        meter.n14HealthScore >= 85 -> AccentGreen
        meter.n14HealthScore >= 60 -> AccentAmber
        else -> AccentRed
    }

    Row(
        modifier = Modifier
            .fillMaxWidth()
            .horizontalScroll(rememberScrollState()),
        verticalAlignment = Alignment.CenterVertically,
        horizontalArrangement = Arrangement.spacedBy(8.dp),
    ) {
        Text(
            text = "R56 COOPER S",
            color = TextPrimary,
            fontSize = 15.sp,
            fontWeight = FontWeight.Bold,
            fontFamily = FontFamily.Monospace,
        )
        StatusPill(text = connText, color = connColor)
        StatusPill(text = "HLTH ${meter.n14HealthScore}%", color = healthColor)
        ActionPill(
            text = when (uiState.peerWifiState) {
                PeerWifiState.CONNECTED -> "4G維持接続"
                PeerWifiState.CONNECTING -> "P4接続中..."
                PeerWifiState.IDLE, PeerWifiState.UNAVAILABLE -> "P4接続(4G)"
            },
            active = uiState.peerWifiState == PeerWifiState.CONNECTED || uiState.peerWifiState == PeerWifiState.CONNECTING,
            activeColor = if (uiState.peerWifiState == PeerWifiState.CONNECTED) AccentGreen else AccentAmber,
            onClick = onTogglePeerWifi,
        )
        ActionPill(
            text = if (uiState.overlayRunning) "HUD稼働中" else "マップHUD",
            active = uiState.overlayRunning,
            activeColor = AccentCyan,
            onClick = onToggleOverlay,
        )
        ActionPill(
            text = if (uiState.voiceEnabled) "音声 ON" else "音声 OFF",
            active = uiState.voiceEnabled,
            activeColor = AccentCyan,
            onClick = onToggleVoice,
        )
        ActionPill(
            text = if (uiState.demoMode) "DEMO ON" else "DEMO",
            active = uiState.demoMode,
            activeColor = AccentAmber,
            onClick = onToggleDemo,
        )
        ActionPill(
            text = "PEAK RST",
            active = false,
            activeColor = AccentCyan,
            onClick = onResetPeaks,
        )
    }
}

@Composable
private fun ActiveAlertBanner(meter: R56MeterState, socketError: String?) {
    val n14Alert = meter.n14AlertCode
    val topSensorErr = meter.activeSensorErrors.firstOrNull()
    if (n14Alert == N14AlertCode.NONE && topSensorErr == null && socketError == null) return

    var flashOn by remember { mutableStateOf(true) }
    LaunchedEffect(n14Alert, topSensorErr) {
        while (true) {
            flashOn = !flashOn
            delay(350L)
        }
    }

    val isCritical = n14Alert.severity == AlertSeverity.CRITICAL ||
        topSensorErr?.severity == AlertSeverity.CRITICAL
    val baseColor = if (isCritical) AccentRed else AccentAmber
    val bgColor by animateColorAsState(
        targetValue = if (flashOn) baseColor.copy(alpha = 0.28f) else baseColor.copy(alpha = 0.12f),
        label = "alertFlash",
    )

    val title = when {
        n14Alert != N14AlertCode.NONE -> "⚠ [N14] ${n14Alert.title}"
        topSensorErr != null -> "⚠ [SENSOR] ${topSensorErr.title}"
        else -> "⚠ SOCKET: $socketError"
    }
    val detail = when {
        n14Alert != N14AlertCode.NONE -> n14Alert.message
        topSensorErr != null -> topSensorErr.message
        else -> "Wi-Fi ${R56UdpPacket.WIFI_AP_SSID} 接続を確認してください"
    }

    Surface(
        modifier = Modifier
            .fillMaxWidth()
            .padding(bottom = 8.dp),
        color = bgColor,
        shape = RoundedCornerShape(10.dp),
        border = BorderStroke(1.5.dp, baseColor),
    ) {
        Column(modifier = Modifier.padding(horizontal = 12.dp, vertical = 8.dp)) {
            Text(
                text = title,
                color = baseColor,
                fontWeight = FontWeight.Bold,
                fontSize = 14.sp,
            )
            Text(
                text = detail,
                color = TextPrimary,
                fontSize = 12.sp,
                maxLines = 2,
                overflow = TextOverflow.Ellipsis,
            )
        }
    }
}

@Composable
private fun TabSelectorRow(
    selectedTab: DashboardTab,
    alertCount: Int,
    onSelectTab: (DashboardTab) -> Unit,
) {
    Row(
        modifier = Modifier.fillMaxWidth(),
        horizontalArrangement = Arrangement.spacedBy(8.dp),
    ) {
        DashboardTab.entries.forEach { tab ->
            val selected = tab == selectedTab
            val label = if (tab == DashboardTab.ALERTS && alertCount > 0) {
                "${tab.label} ($alertCount)"
            } else {
                tab.label
            }
            val borderCol = if (selected) AccentCyan else CardBorder
            val bgCol = if (selected) AccentCyan.copy(alpha = 0.16f) else CardBg
            Box(
                modifier = Modifier
                    .weight(1f)
                    .clip(RoundedCornerShape(8.dp))
                    .background(bgCol)
                    .border(1.dp, borderCol, RoundedCornerShape(8.dp))
                    .clickable { onSelectTab(tab) }
                    .padding(vertical = 8.dp),
                contentAlignment = Alignment.Center,
            ) {
                Text(
                    text = label,
                    color = if (selected) AccentCyan else TextMuted,
                    fontSize = 13.sp,
                    fontWeight = FontWeight.Bold,
                    fontFamily = FontFamily.Monospace,
                )
            }
        }
    }
}

@Composable
private fun MeterTab(
    uiState: R56UiState,
    onToggleOverlay: () -> Unit,
    onLaunchMapsWithHud: () -> Unit,
    onRequestOverlayPermission: () -> Unit,
    onRequestLocalNetworkPermission: () -> Unit,
    onOpenAppSettings: () -> Unit,
    onTogglePeerWifi: () -> Unit,
) {
    val meter = uiState.meter
    Column(
        modifier = Modifier
            .fillMaxSize()
            .verticalScroll(rememberScrollState()),
        verticalArrangement = Arrangement.spacedBy(10.dp),
    ) {
        if (!meter.canConnected && !uiState.demoMode) {
            WifiLinkDiagnosticsCard(
                uiState = uiState,
                onRequestLocalNetworkPermission = onRequestLocalNetworkPermission,
                onOpenAppSettings = onOpenAppSettings,
                onTogglePeerWifi = onTogglePeerWifi,
            )
        }
        // RPM Bar + Shift Lights
        Surface(
            color = CardBg,
            shape = RoundedCornerShape(12.dp),
            border = BorderStroke(1.dp, CardBorder),
            modifier = Modifier.fillMaxWidth(),
        ) {
            Column(modifier = Modifier.padding(12.dp)) {
                RpmShiftBar(rpm = meter.rpm)
                Spacer(modifier = Modifier.height(10.dp))
                Row(
                    modifier = Modifier.fillMaxWidth(),
                    verticalAlignment = Alignment.CenterVertically,
                    horizontalArrangement = Arrangement.SpaceBetween,
                ) {
                    Box(
                        modifier = Modifier
                            .width(72.dp)
                            .height(72.dp)
                            .clip(RoundedCornerShape(12.dp))
                            .background(Color(0xFF0E131B))
                            .border(
                                1.5.dp,
                                if (meter.gearChar == 'R') AccentRed else AccentCyan,
                                RoundedCornerShape(12.dp),
                            ),
                        contentAlignment = Alignment.Center,
                    ) {
                        Column(horizontalAlignment = Alignment.CenterHorizontally) {
                            Text("GEAR", color = TextMuted, fontSize = 10.sp)
                            Text(
                                text = meter.gearChar.toString(),
                                color = if (meter.gearChar == 'R') AccentRed else AccentCyan,
                                fontSize = 34.sp,
                                fontWeight = FontWeight.ExtraBold,
                                fontFamily = FontFamily.Monospace,
                            )
                        }
                    }

                    Column(horizontalAlignment = Alignment.CenterHorizontally) {
                        Text(
                            text = String.format(Locale.US, "%.0f", meter.speedKmh),
                            color = TextPrimary,
                            fontSize = 46.sp,
                            fontWeight = FontWeight.ExtraBold,
                            fontFamily = FontFamily.Monospace,
                        )
                        Text("km/h", color = TextMuted, fontSize = 12.sp)
                    }

                    Column(horizontalAlignment = Alignment.End) {
                        val rpmColor = when {
                            meter.rpm >= R56CanDecoder.SHIFT_RPM_RED_FLASH -> AccentRed
                            meter.rpm >= R56CanDecoder.SHIFT_RPM_YELLOW -> AccentAmber
                            else -> AccentGreen
                        }
                        Text(
                            text = String.format(Locale.US, "%.0f", meter.rpm),
                            color = rpmColor,
                            fontSize = 32.sp,
                            fontWeight = FontWeight.Bold,
                            fontFamily = FontFamily.Monospace,
                        )
                        Text(
                            text = "RPM (PK ${String.format(Locale.US, "%.0f", meter.peakRpm)})",
                            color = TextMuted,
                            fontSize = 11.sp,
                            fontFamily = FontFamily.Monospace,
                        )
                    }
                }
            }
        }

        // Primary 6 Telemetry Cards
        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.spacedBy(8.dp),
        ) {
            MetricCard(
                modifier = Modifier.weight(1f),
                title = "BOOST",
                value = String.format(Locale.US, "%+.2f", meter.boostBar),
                unit = "bar",
                sub = "PK ${String.format(Locale.US, "%+.2f", meter.peakBoostBar)}",
                color = when {
                    meter.boostBar >= R56CanDecoder.WARN_BOOST_CRIT_BAR -> AccentRed
                    meter.boostBar >= R56CanDecoder.WARN_BOOST_WARN_BAR -> AccentAmber
                    else -> AccentCyan
                },
            )
            MetricCard(
                modifier = Modifier.weight(1f),
                title = "WATER",
                value = String.format(Locale.US, "%.0f", meter.coolantC),
                unit = "°C",
                sub = "PK ${String.format(Locale.US, "%.0f", meter.peakCoolantC)}°C",
                color = when {
                    meter.coolantC >= R56CanDecoder.WARN_COOLANT_CRIT_C -> AccentRed
                    meter.coolantC >= R56CanDecoder.WARN_COOLANT_WARN_C -> AccentAmber
                    meter.thermostatState == ThermostatState.STUCK_OPEN -> AccentCyan
                    else -> AccentGreen
                },
            )
            MetricCard(
                modifier = Modifier.weight(1f),
                title = "OIL",
                value = String.format(Locale.US, "%.0f", meter.oilC),
                unit = "°C",
                sub = if (meter.hasDirectOilTemp) "DIRECT" else "EST",
                color = when {
                    meter.oilC >= R56CanDecoder.WARN_OIL_CRIT_C -> AccentRed
                    meter.oilC >= R56CanDecoder.WARN_OIL_WARN_C -> AccentAmber
                    else -> AccentGreen
                },
            )
        }

        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.spacedBy(8.dp),
        ) {
            MetricCard(
                modifier = Modifier.weight(1f),
                title = "HPFP RAIL",
                value = String.format(Locale.US, "%.1f", meter.railPressMpa),
                unit = "MPa",
                sub = "TGT ${String.format(Locale.US, "%.1f", meter.targetRailMpa)}",
                color = when {
                    meter.hpfpHealthPct < 78f -> AccentRed
                    meter.hpfpHealthPct < 90f -> AccentAmber
                    else -> AccentCyan
                },
            )
            MetricCard(
                modifier = Modifier.weight(1f),
                title = "IAT",
                value = String.format(Locale.US, "%.0f", meter.iatC),
                unit = "°C",
                sub = "IGN ${String.format(Locale.US, "%.1f°", meter.ignTimingDeg)}",
                color = if (meter.iatC >= R56CanDecoder.WARN_IAT_WARN_C) AccentAmber else TextPrimary,
            )
            MetricCard(
                modifier = Modifier.weight(1f),
                title = "BATTERY",
                value = String.format(Locale.US, "%.1f", meter.batteryV),
                unit = "V",
                sub = "TRQ ${String.format(Locale.US, "%.0fNm", meter.engineTorqueNm)}",
                color = if (meter.batteryV < 12.2f || meter.batteryV > 15.1f) AccentRed else AccentGreen,
            )
        }

        // Throttle, Brake & G-Force bar card
        Surface(
            color = CardBg,
            shape = RoundedCornerShape(12.dp),
            border = BorderStroke(1.dp, CardBorder),
            modifier = Modifier.fillMaxWidth(),
        ) {
            Column(
                modifier = Modifier.padding(12.dp),
                verticalArrangement = Arrangement.spacedBy(8.dp),
            ) {
                LinearGaugeRow(
                    label = "THROTTLE",
                    valueText = String.format(Locale.US, "%.0f%%", meter.throttlePct),
                    fraction = (meter.throttlePct / 100f).coerceIn(0f, 1f),
                    color = AccentGreen,
                )
                LinearGaugeRow(
                    label = "BRAKE",
                    valueText = String.format(Locale.US, "%.0f%%", meter.brakePct),
                    fraction = (meter.brakePct / 100f).coerceIn(0f, 1f),
                    color = AccentRed,
                )
                Row(
                    modifier = Modifier.fillMaxWidth(),
                    horizontalArrangement = Arrangement.SpaceBetween,
                ) {
                    Text(
                        text = String.format(Locale.US, "LAT %+.2fG / LON %+.2fG", meter.latG, meter.lonG),
                        color = TextMuted,
                        fontSize = 12.sp,
                        fontFamily = FontFamily.Monospace,
                    )
                    Text(
                        text = String.format(Locale.US, "STEER %+.0f°", meter.steeringDeg),
                        color = TextMuted,
                        fontSize = 12.sp,
                        fontFamily = FontFamily.Monospace,
                    )
                }
            }
        }

        // Quick Google Maps HUD launch bar
        Surface(
            color = CardBg,
            shape = RoundedCornerShape(12.dp),
            border = BorderStroke(1.dp, if (uiState.overlayRunning) AccentCyan else CardBorder),
            modifier = Modifier.fillMaxWidth(),
        ) {
            Column(
                modifier = Modifier.padding(12.dp),
                verticalArrangement = Arrangement.spacedBy(8.dp),
            ) {
                Row(
                    modifier = Modifier.fillMaxWidth(),
                    horizontalArrangement = Arrangement.SpaceBetween,
                    verticalAlignment = Alignment.CenterVertically,
                ) {
                    Text(
                        text = "Googleマップ重ね表示 (HUD)",
                        color = AccentCyan,
                        fontSize = 13.sp,
                        fontWeight = FontWeight.Bold,
                    )
                    StatusPill(
                        text = if (uiState.overlayRunning) "表示中" else "停止中",
                        color = if (uiState.overlayRunning) AccentGreen else TextMuted,
                    )
                }
                Row(
                    modifier = Modifier.fillMaxWidth(),
                    horizontalArrangement = Arrangement.spacedBy(8.dp),
                ) {
                    if (!uiState.hasOverlayPermission) {
                        Button(
                            onClick = onRequestOverlayPermission,
                            colors = ButtonDefaults.buttonColors(containerColor = AccentAmber),
                            modifier = Modifier.weight(1f),
                        ) {
                            Text("画面重ね表示を許可", color = Color.Black, fontSize = 12.sp, fontWeight = FontWeight.Bold)
                        }
                    } else {
                        OutlinedButton(
                            onClick = onToggleOverlay,
                            border = BorderStroke(1.dp, if (uiState.overlayRunning) AccentRed else AccentCyan),
                            modifier = Modifier.weight(1f),
                        ) {
                            Text(
                                text = if (uiState.overlayRunning) "HUDを閉じる" else "HUDだけ表示",
                                color = if (uiState.overlayRunning) AccentRed else AccentCyan,
                                fontSize = 12.sp,
                                fontWeight = FontWeight.Bold,
                            )
                        }
                    }
                    Button(
                        onClick = onLaunchMapsWithHud,
                        colors = ButtonDefaults.buttonColors(containerColor = AccentCyan),
                        modifier = Modifier.weight(1.2f),
                    ) {
                        Text("HUD起動 → Googleマップ", color = Color.Black, fontSize = 12.sp, fontWeight = FontWeight.Bold)
                    }
                }
                val peerActive = uiState.peerWifiState == PeerWifiState.CONNECTED ||
                    uiState.peerWifiState == PeerWifiState.CONNECTING
                OutlinedButton(
                    onClick = onTogglePeerWifi,
                    border = BorderStroke(1.dp, if (peerActive) AccentGreen else AccentAmber),
                    modifier = Modifier.fillMaxWidth(),
                ) {
                    Text(
                        text = when (uiState.peerWifiState) {
                            PeerWifiState.CONNECTED -> "P4 ローカル接続中 (4G/5Gネット維持) — タップで解除"
                            PeerWifiState.CONNECTING -> "R56_CAN_P4 へ接続要求中... — タップでキャンセル"
                            PeerWifiState.IDLE, PeerWifiState.UNAVAILABLE -> "P4 Wi-Fi 接続 (4G/5G ネット維持)"
                        },
                        color = if (peerActive) AccentGreen else AccentAmber,
                        fontSize = 11.sp,
                        fontWeight = FontWeight.Bold,
                    )
                }
            }
        }
    }
}

@Composable
private fun WifiLinkDiagnosticsCard(
    uiState: R56UiState,
    onRequestLocalNetworkPermission: () -> Unit,
    onOpenAppSettings: () -> Unit,
    onTogglePeerWifi: () -> Unit,
) {
    val diag = uiState.linkDiag
    val wifiIp = diag.localWifiIp
    val onR56Subnet = wifiIp?.startsWith("192.168.4.") == true
    val bridgeText = if (uiState.bridgeAckAlive && diag.bridgeAckSource != null) {
        "${diag.bridgeAckSource} 応答あり"
    } else {
        "応答待ち (${R56UdpPacket.ATOMS3_IP} / ${R56UdpPacket.P4_AP_IP})"
    }
    val isEperm = diag.lastSendError?.contains("EPERM", ignoreCase = true) == true
    val guidance = when {
        !uiState.hasLocalNetworkPermission ->
            "Android 17 の「ローカルネットワーク権限」が未許可のため通信がブロックされています。下のボタンから許可してください。"
        isEperm ->
            "EPERM エラーが継続しています。アプリ権限の「付近のデバイス」許可、または VPN（AdGuard等）のバイパス/OFF を確認してください。"
        wifiIp == null || !onR56Subnet ->
            "下の「P4 Wi-Fi 接続 (4G維持)」で接続すると、Googleマップの4G/5G通信を切らずにP4と接続できます（端末の標準Wi-Fi設定に R56_CAN_P4 が保存されている場合は一度「削除」してください）。"
        uiState.bridgeAckAlive && !diag.bridgeCanActive ->
            "Wi-Fi 接続 OK！実車 CAN 信号待ちです（机上テスト時は ATOMS3 本体のボタンを1回押してください）"
        uiState.bridgeAckAlive ->
            "ブリッジ接続 OK！データ受信待機中..."
        else ->
            "ATOMS3 Lite (${R56UdpPacket.ATOMS3_IP}) / P4 (${R56UdpPacket.P4_AP_IP}) へ接続要求を送信中..."
    }
    val borderColor = when {
        !uiState.hasLocalNetworkPermission || isEperm -> AccentRed
        uiState.bridgeAckAlive -> AccentCyan
        onR56Subnet -> AccentAmber
        else -> CardBorder
    }

    Surface(
        color = CardBg,
        shape = RoundedCornerShape(12.dp),
        border = BorderStroke(1.dp, borderColor),
        modifier = Modifier.fillMaxWidth(),
    ) {
        Column(
            modifier = Modifier.padding(12.dp),
            verticalArrangement = Arrangement.spacedBy(4.dp),
        ) {
            Text("Wi-Fi 接続診断", color = borderColor, fontSize = 12.sp, fontWeight = FontWeight.Bold)
            DiagKeyValue("スマホ Wi-Fi IP", wifiIp ?: "未接続", if (onR56Subnet) AccentGreen else AccentAmber)
            DiagKeyValue(
                "4G維持ローカル接続",
                uiState.peerWifiState.label,
                if (uiState.peerWifiState == PeerWifiState.CONNECTED) AccentGreen else TextMuted,
            )
            DiagKeyValue("ブリッジ応答", bridgeText, if (uiState.bridgeAckAlive) AccentGreen else TextMuted)
            DiagKeyValue("接続要求送信", "${diag.helloSentCount} 回", TextMuted)
            if (diag.lastSendError != null) {
                Text("送信エラー: ${diag.lastSendError}", color = AccentRed, fontSize = 11.sp)
            }
            Text(guidance, color = TextPrimary, fontSize = 11.sp)
            Spacer(modifier = Modifier.height(4.dp))
            Button(
                onClick = onTogglePeerWifi,
                colors = ButtonDefaults.buttonColors(
                    containerColor = if (uiState.peerWifiState == PeerWifiState.CONNECTED) CardBorder else AccentCyan,
                ),
                modifier = Modifier.fillMaxWidth(),
            ) {
                Text(
                    text = when (uiState.peerWifiState) {
                        PeerWifiState.CONNECTED -> "P4 ローカル接続を解除"
                        PeerWifiState.CONNECTING -> "R56_CAN_P4 接続キャンセル"
                        PeerWifiState.IDLE, PeerWifiState.UNAVAILABLE -> "P4 Wi-Fi 接続 (4G/5G 維持)"
                    },
                    color = if (uiState.peerWifiState == PeerWifiState.CONNECTED) TextPrimary else Color.Black,
                    fontSize = 12.sp,
                    fontWeight = FontWeight.Bold,
                )
            }
            if (!uiState.hasLocalNetworkPermission || isEperm) {
                Spacer(modifier = Modifier.height(2.dp))
                Row(
                    modifier = Modifier.fillMaxWidth(),
                    horizontalArrangement = Arrangement.spacedBy(8.dp),
                ) {
                    if (!uiState.hasLocalNetworkPermission) {
                        Button(
                            onClick = onRequestLocalNetworkPermission,
                            colors = ButtonDefaults.buttonColors(containerColor = AccentAmber),
                            modifier = Modifier.weight(1f),
                        ) {
                            Text("ローカルネットワーク権限を許可", color = Color.Black, fontSize = 11.sp, fontWeight = FontWeight.Bold)
                        }
                    }
                    OutlinedButton(
                        onClick = onOpenAppSettings,
                        border = BorderStroke(1.dp, AccentCyan),
                        modifier = Modifier.weight(1f),
                    ) {
                        Text("アプリ設定を開く", color = AccentCyan, fontSize = 11.sp, fontWeight = FontWeight.Bold)
                    }
                }
            }
        }
    }
}

@Composable
private fun RpmShiftBar(rpm: Float) {
    val maxRpm = R56CanDecoder.MAX_RPM.toFloat()
    val frac = (rpm / maxRpm).coerceIn(0f, 1f)
    Canvas(
        modifier = Modifier
            .fillMaxWidth()
            .height(22.dp),
    ) {
        val segCount = 28
        val gap = 4.dp.toPx()
        val segW = (size.width - gap * (segCount - 1)) / segCount
        val activeSegs = (frac * segCount).toInt()
        for (i in 0 until segCount) {
            val segRpm = ((i + 1).toFloat() / segCount) * maxRpm
            val activeColor = when {
                segRpm >= R56CanDecoder.SHIFT_RPM_RED_FLASH -> AccentRed
                segRpm >= R56CanDecoder.SHIFT_RPM_YELLOW -> AccentAmber
                segRpm >= R56CanDecoder.SHIFT_RPM_GREEN -> AccentGreen
                else -> AccentCyan
            }
            val color = if (i < activeSegs) activeColor else Color(0xFF1E2633)
            drawRoundRect(
                color = color,
                topLeft = Offset(i * (segW + gap), 0f),
                size = Size(segW, size.height),
                cornerRadius = CornerRadius(3.dp.toPx(), 3.dp.toPx()),
            )
        }
    }
}

@Composable
private fun N14DiagTab(meter: R56MeterState) {
    Column(
        modifier = Modifier
            .fillMaxSize()
            .verticalScroll(rememberScrollState()),
        verticalArrangement = Arrangement.spacedBy(10.dp),
    ) {
        Surface(
            color = CardBg,
            shape = RoundedCornerShape(12.dp),
            border = BorderStroke(1.dp, CardBorder),
            modifier = Modifier.fillMaxWidth(),
        ) {
            Column(
                modifier = Modifier.padding(12.dp),
                verticalArrangement = Arrangement.spacedBy(8.dp),
            ) {
                Text("BUS & SENSOR STATUS", color = TextMuted, fontSize = 12.sp, fontWeight = FontWeight.Bold)
                Row(
                    modifier = Modifier.fillMaxWidth(),
                    horizontalArrangement = Arrangement.spacedBy(6.dp),
                ) {
                    BusStatusChip(modifier = Modifier.weight(1f), label = "CAN/UDP", online = meter.canConnected)
                    BusStatusChip(modifier = Modifier.weight(1f), label = "DME", online = meter.dmeOnline)
                    BusStatusChip(modifier = Modifier.weight(1f), label = "DSC", online = meter.dscOnline)
                    BusStatusChip(modifier = Modifier.weight(1f), label = "OBD", online = meter.obdOnline)
                }
                Text(
                    text = "RX Frames: ${meter.totalRxFrames} | UDP Pkts: ${meter.rxPacketsTotal}",
                    color = TextMuted,
                    fontSize = 11.sp,
                    fontFamily = FontFamily.Monospace,
                )
            }
        }

        Surface(
            color = CardBg,
            shape = RoundedCornerShape(12.dp),
            border = BorderStroke(1.dp, CardBorder),
            modifier = Modifier.fillMaxWidth(),
        ) {
            Column(
                modifier = Modifier.padding(12.dp),
                verticalArrangement = Arrangement.spacedBy(8.dp),
            ) {
                Row(
                    modifier = Modifier.fillMaxWidth(),
                    horizontalArrangement = Arrangement.SpaceBetween,
                    verticalAlignment = Alignment.CenterVertically,
                ) {
                    Text("N14B16A ENGINE GUARD", color = AccentCyan, fontSize = 13.sp, fontWeight = FontWeight.Bold)
                    StatusPill(
                        text = "SCORE ${meter.n14HealthScore}%",
                        color = when {
                            meter.n14HealthScore >= 85 -> AccentGreen
                            meter.n14HealthScore >= 60 -> AccentAmber
                            else -> AccentRed
                        },
                    )
                }
                LinearGaugeRow(
                    label = "HPFP EFFICIENCY",
                    valueText = String.format(
                        Locale.US,
                        "%.0f%% (%.1f / %.1f MPa)",
                        meter.hpfpHealthPct,
                        meter.railPressMpa,
                        meter.targetRailMpa,
                    ),
                    fraction = (meter.hpfpHealthPct / 100f).coerceIn(0f, 1f),
                    color = if (meter.hpfpHealthPct < 78f) AccentRed else AccentCyan,
                )
                DiagKeyValue(
                    "STFT / LTFT / SUM",
                    String.format(
                        Locale.US,
                        "%+.1f%% / %+.1f%% / %+.1f%%",
                        meter.stftPct,
                        meter.ltftPct,
                        meter.fuelTrimSumPct,
                    ),
                    if (abs(meter.fuelTrimSumPct) >= 12f) AccentAmber else TextPrimary,
                )
                DiagKeyValue(
                    "PCV / VAC LEAK",
                    "${meter.pcvDiagState.label} (Δ ${String.format(Locale.US, "%+.1f%%", meter.vacLeakDeltaPct)}, Jitter ${String.format(Locale.US, "%.0f", meter.idleRpmJitter)})",
                    when (meter.pcvDiagState) {
                        PcvDiagState.VAC_LEAK_SUSPECT -> AccentRed
                        PcvDiagState.WATCH -> AccentAmber
                        PcvDiagState.SEALED_OK -> AccentGreen
                        PcvDiagState.WAIT_OBD -> TextMuted
                    },
                )
                DiagKeyValue(
                    "KNOCK RETARD / BOOST DEV",
                    String.format(
                        Locale.US,
                        "%.1f° / %+.2f bar",
                        meter.knockRetardDeg,
                        meter.boostDevBar,
                    ),
                    if (meter.knockRetardDeg >= 3f || meter.boostDevBar <= -0.38f) AccentRed else TextPrimary,
                )
                DiagKeyValue(
                    "THERMOSTAT",
                    "${meter.thermostatState.label} (${String.format(Locale.US, "%.0f°C", meter.coolantC)})",
                    when (meter.thermostatState) {
                        ThermostatState.OVERHEAT -> AccentRed
                        ThermostatState.STUCK_OPEN -> AccentAmber
                        ThermostatState.NOMINAL -> AccentGreen
                        ThermostatState.WARMUP -> AccentCyan
                    },
                )
            }
        }

        Surface(
            color = CardBg,
            shape = RoundedCornerShape(12.dp),
            border = BorderStroke(1.dp, CardBorder),
            modifier = Modifier.fillMaxWidth(),
        ) {
            Column(
                modifier = Modifier.padding(12.dp),
                verticalArrangement = Arrangement.spacedBy(6.dp),
            ) {
                DiagKeyValue(
                    "4-WHEEL SPEED SPREAD",
                    String.format(Locale.US, "%.2f km/h", meter.wheelSpreadKmh),
                    if (meter.wheelSpreadKmh >= 2.2f) AccentRed else AccentGreen,
                )
                Text(
                    text = String.format(
                        Locale.US,
                        "FL %.1f | FR %.1f | RL %.1f | RR %.1f km/h",
                        meter.wheelFlKmh,
                        meter.wheelFrKmh,
                        meter.wheelRlKmh,
                        meter.wheelRrKmh,
                    ),
                    color = TextMuted,
                    fontSize = 12.sp,
                    fontFamily = FontFamily.Monospace,
                )
            }
        }

        val ff = meter.freezeFrame
        Surface(
            color = CardBg,
            shape = RoundedCornerShape(12.dp),
            border = BorderStroke(1.dp, if (ff != null) AccentRed else CardBorder),
            modifier = Modifier.fillMaxWidth(),
        ) {
            Column(
                modifier = Modifier.padding(12.dp),
                verticalArrangement = Arrangement.spacedBy(4.dp),
            ) {
                Text(
                    text = if (ff != null) "FREEZE-FRAME: ${ff.alertCode.title}" else "FREEZE-FRAME: NO FAULT CAPTURED",
                    color = if (ff != null) AccentRed else TextMuted,
                    fontSize = 12.sp,
                    fontWeight = FontWeight.Bold,
                )
                if (ff != null) {
                    Text(
                        text = String.format(
                            Locale.US,
                            "RPM %.0f | Boost %+.2fbar | Rail %.1fMPa | Trim %+.1f%% | Ign %.1f° | W %.0f°C / O %.0f°C",
                            ff.rpm,
                            ff.boostBar,
                            ff.railMpa,
                            ff.trimPct,
                            ff.ignDeg,
                            ff.coolantC,
                            ff.oilC,
                        ),
                        color = TextPrimary,
                        fontSize = 12.sp,
                        fontFamily = FontFamily.Monospace,
                    )
                }
            }
        }
    }
}

@OptIn(ExperimentalLayoutApi::class)
@Composable
private fun AlertsTab(
    uiState: R56UiState,
    onSelectDemoFault: (DemoFaultType) -> Unit,
    onToggleVoice: () -> Unit,
    onRequestNotificationPermission: () -> Unit,
    onTestNotification: () -> Unit,
    onClearHistory: () -> Unit,
    onToggleOverlay: () -> Unit,
    onLaunchMapsWithHud: () -> Unit,
    onRequestOverlayPermission: () -> Unit,
    onSelectOverlayTheme: (OverlayThemeMode) -> Unit,
    onSelectOverlaySize: (OverlaySizeMode) -> Unit,
    onSelectOverlayOpacity: (Int) -> Unit,
) {
    val overlayCfg = uiState.overlayConfig
    LazyColumn(
        modifier = Modifier.fillMaxSize(),
        verticalArrangement = Arrangement.spacedBy(10.dp),
    ) {
        // Google Maps Floating HUD Settings Card
        item {
            Surface(
                color = CardBg,
                shape = RoundedCornerShape(12.dp),
                border = BorderStroke(1.dp, if (uiState.overlayRunning) AccentCyan else CardBorder),
                modifier = Modifier.fillMaxWidth(),
            ) {
                Column(
                    modifier = Modifier.padding(12.dp),
                    verticalArrangement = Arrangement.spacedBy(8.dp),
                ) {
                    Row(
                        modifier = Modifier.fillMaxWidth(),
                        horizontalArrangement = Arrangement.SpaceBetween,
                        verticalAlignment = Alignment.CenterVertically,
                    ) {
                        Text(
                            text = "Googleマップ フローティング HUD",
                            color = AccentCyan,
                            fontSize = 13.sp,
                            fontWeight = FontWeight.Bold,
                        )
                        StatusPill(
                            text = if (uiState.overlayRunning) "HUD 稼働中" else "停止中",
                            color = if (uiState.overlayRunning) AccentGreen else TextMuted,
                        )
                    }

                    Text(
                        text = "HUD本体をドラッグで移動、タップでサイズ切替（標準→ミニ→最小）ができます。異常時は警告バーが自動で展開します。",
                        color = TextMuted,
                        fontSize = 11.sp,
                    )

                    Row(
                        modifier = Modifier.fillMaxWidth(),
                        horizontalArrangement = Arrangement.spacedBy(8.dp),
                    ) {
                        if (!uiState.hasOverlayPermission) {
                            Button(
                                onClick = onRequestOverlayPermission,
                                colors = ButtonDefaults.buttonColors(containerColor = AccentAmber),
                                modifier = Modifier.weight(1f),
                            ) {
                                Text("重ね表示を許可", color = Color.Black, fontSize = 12.sp, fontWeight = FontWeight.Bold)
                            }
                        } else {
                            OutlinedButton(
                                onClick = onToggleOverlay,
                                border = BorderStroke(1.dp, if (uiState.overlayRunning) AccentRed else AccentCyan),
                                modifier = Modifier.weight(1f),
                            ) {
                                Text(
                                    text = if (uiState.overlayRunning) "HUD停止" else "HUD起動",
                                    color = if (uiState.overlayRunning) AccentRed else AccentCyan,
                                    fontSize = 12.sp,
                                    fontWeight = FontWeight.Bold,
                                )
                            }
                        }
                        Button(
                            onClick = onLaunchMapsWithHud,
                            colors = ButtonDefaults.buttonColors(containerColor = AccentCyan),
                            modifier = Modifier.weight(1.3f),
                        ) {
                            Text("HUD起動 → Googleマップ", color = Color.Black, fontSize = 12.sp, fontWeight = FontWeight.Bold)
                        }
                    }

                    HorizontalDivider(color = CardBorder)

                    Text("マップ配色テーマ", color = TextMuted, fontSize = 11.sp)
                    FlowRow(
                        horizontalArrangement = Arrangement.spacedBy(6.dp),
                        verticalArrangement = Arrangement.spacedBy(6.dp),
                    ) {
                        OverlayThemeMode.entries.forEach { mode ->
                            ActionPill(
                                text = mode.label,
                                active = overlayCfg.themeMode == mode,
                                activeColor = AccentCyan,
                                onClick = { onSelectOverlayTheme(mode) },
                            )
                        }
                    }

                    Text("サイズ・透過率", color = TextMuted, fontSize = 11.sp)
                    FlowRow(
                        horizontalArrangement = Arrangement.spacedBy(6.dp),
                        verticalArrangement = Arrangement.spacedBy(6.dp),
                    ) {
                        OverlaySizeMode.entries.forEach { size ->
                            ActionPill(
                                text = size.label,
                                active = overlayCfg.sizeMode == size,
                                activeColor = AccentGreen,
                                onClick = { onSelectOverlaySize(size) },
                            )
                        }
                        listOf(75, 90, 100).forEach { pct ->
                            ActionPill(
                                text = "${pct}%",
                                active = overlayCfg.opacityPct == pct,
                                activeColor = AccentAmber,
                                onClick = { onSelectOverlayOpacity(pct) },
                            )
                        }
                    }
                }
            }
        }

        // Notification & Voice Controls
        item {
            Surface(
                color = CardBg,
                shape = RoundedCornerShape(12.dp),
                border = BorderStroke(1.dp, CardBorder),
                modifier = Modifier.fillMaxWidth(),
            ) {
                Column(
                    modifier = Modifier.padding(12.dp),
                    verticalArrangement = Arrangement.spacedBy(8.dp),
                ) {
                    Text("通知・音声アラート設定", color = AccentCyan, fontSize = 13.sp, fontWeight = FontWeight.Bold)
                    Row(
                        modifier = Modifier.fillMaxWidth(),
                        horizontalArrangement = Arrangement.spacedBy(8.dp),
                    ) {
                        if (!uiState.hasNotificationPermission) {
                            Button(
                                onClick = onRequestNotificationPermission,
                                colors = ButtonDefaults.buttonColors(containerColor = AccentAmber),
                                modifier = Modifier.weight(1f),
                            ) {
                                Text("通知権限を許可", color = Color.Black, fontSize = 12.sp, fontWeight = FontWeight.Bold)
                            }
                        }
                        OutlinedButton(
                            onClick = onToggleVoice,
                            border = BorderStroke(1.dp, if (uiState.voiceEnabled) AccentCyan else CardBorder),
                            modifier = Modifier.weight(1f),
                        ) {
                            Text(
                                text = if (uiState.voiceEnabled) "TTS音声: ON" else "TTS音声: OFF",
                                color = if (uiState.voiceEnabled) AccentCyan else TextMuted,
                                fontSize = 12.sp,
                            )
                        }
                        Button(
                            onClick = onTestNotification,
                            colors = ButtonDefaults.buttonColors(containerColor = AccentCyan),
                            modifier = Modifier.weight(1f),
                        ) {
                            Text("テスト通知", color = Color.Black, fontSize = 12.sp, fontWeight = FontWeight.Bold)
                        }
                    }

                    HorizontalDivider(color = CardBorder)

                    Text(
                        text = "擬似異常テスト (タップでDEMO有効化・N14異常は5秒継続で確定通知)",
                        color = TextMuted,
                        fontSize = 11.sp,
                    )
                    FlowRow(
                        horizontalArrangement = Arrangement.spacedBy(6.dp),
                        verticalArrangement = Arrangement.spacedBy(6.dp),
                    ) {
                        DemoFaultType.entries.forEach { fault ->
                            val selected = uiState.demoMode && uiState.demoFault == fault
                            ActionPill(
                                text = fault.label,
                                active = selected,
                                activeColor = if (fault == DemoFaultType.NONE) AccentGreen else AccentRed,
                                onClick = { onSelectDemoFault(fault) },
                            )
                        }
                    }
                }
            }
        }

        // Alert History Header
        item {
            Row(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.SpaceBetween,
                verticalAlignment = Alignment.CenterVertically,
            ) {
                Text(
                    text = "アラート履歴 (${uiState.alertHistory.size})",
                    color = TextPrimary,
                    fontSize = 13.sp,
                    fontWeight = FontWeight.Bold,
                )
                if (uiState.alertHistory.isNotEmpty()) {
                    Text(
                        text = "履歴クリア",
                        color = AccentCyan,
                        fontSize = 12.sp,
                        modifier = Modifier.clickable { onClearHistory() },
                    )
                }
            }
        }

        if (uiState.alertHistory.isEmpty()) {
            item {
                Surface(
                    color = CardBg,
                    shape = RoundedCornerShape(12.dp),
                    border = BorderStroke(1.dp, CardBorder),
                    modifier = Modifier.fillMaxWidth(),
                ) {
                    Text(
                        text = "異常やセンサーエラーはまだ検知されていません。",
                        color = TextMuted,
                        fontSize = 12.sp,
                        modifier = Modifier.padding(16.dp),
                    )
                }
            }
        } else {
            items(uiState.alertHistory, key = { it.id }) { entry ->
                AlertHistoryCard(entry = entry)
            }
        }
    }
}

@Composable
private fun AlertHistoryCard(entry: AlertHistoryEntry) {
    val color = if (entry.severity == AlertSeverity.CRITICAL) AccentRed else AccentAmber
    Surface(
        color = CardBg,
        shape = RoundedCornerShape(10.dp),
        border = BorderStroke(1.dp, color.copy(alpha = 0.6f)),
        modifier = Modifier.fillMaxWidth(),
    ) {
        Column(modifier = Modifier.padding(10.dp)) {
            Row(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.SpaceBetween,
            ) {
                Text(entry.title, color = color, fontWeight = FontWeight.Bold, fontSize = 13.sp)
                Text(entry.timeLabel, color = TextMuted, fontSize = 11.sp, fontFamily = FontFamily.Monospace)
            }
            Text(entry.detail, color = TextPrimary, fontSize = 12.sp)
            Text(
                text = entry.metricsSummary,
                color = TextMuted,
                fontSize = 11.sp,
                fontFamily = FontFamily.Monospace,
            )
        }
    }
}

@Composable
private fun MetricCard(
    modifier: Modifier = Modifier,
    title: String,
    value: String,
    unit: String,
    sub: String,
    color: Color,
) {
    Surface(
        modifier = modifier,
        color = CardBg,
        shape = RoundedCornerShape(12.dp),
        border = BorderStroke(1.dp, CardBorder),
    ) {
        Column(modifier = Modifier.padding(10.dp)) {
            Text(title, color = TextMuted, fontSize = 11.sp, fontWeight = FontWeight.Bold)
            Spacer(modifier = Modifier.height(2.dp))
            Row(verticalAlignment = Alignment.Bottom) {
                Text(
                    text = value,
                    color = color,
                    fontSize = 22.sp,
                    fontWeight = FontWeight.Bold,
                    fontFamily = FontFamily.Monospace,
                )
                Spacer(modifier = Modifier.width(3.dp))
                Text(unit, color = TextMuted, fontSize = 11.sp, modifier = Modifier.padding(bottom = 3.dp))
            }
            Text(sub, color = TextMuted, fontSize = 10.sp, fontFamily = FontFamily.Monospace)
        }
    }
}

@Composable
private fun LinearGaugeRow(
    label: String,
    valueText: String,
    fraction: Float,
    color: Color,
) {
    Column(verticalArrangement = Arrangement.spacedBy(4.dp)) {
        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.SpaceBetween,
        ) {
            Text(label, color = TextMuted, fontSize = 11.sp, fontWeight = FontWeight.Bold)
            Text(valueText, color = TextPrimary, fontSize = 11.sp, fontFamily = FontFamily.Monospace)
        }
        Box(
            modifier = Modifier
                .fillMaxWidth()
                .height(8.dp)
                .clip(RoundedCornerShape(4.dp))
                .background(Color(0xFF1E2633)),
        ) {
            Box(
                modifier = Modifier
                    .fillMaxWidth(fraction.coerceIn(0f, 1f))
                    .height(8.dp)
                    .clip(RoundedCornerShape(4.dp))
                    .background(color),
            )
        }
    }
}

@Composable
private fun DiagKeyValue(label: String, value: String, valueColor: Color) {
    Row(
        modifier = Modifier.fillMaxWidth(),
        horizontalArrangement = Arrangement.SpaceBetween,
    ) {
        Text(label, color = TextMuted, fontSize = 11.sp, fontWeight = FontWeight.Bold)
        Text(value, color = valueColor, fontSize = 12.sp, fontFamily = FontFamily.Monospace)
    }
}

@Composable
private fun BusStatusChip(modifier: Modifier = Modifier, label: String, online: Boolean) {
    val color = if (online) AccentGreen else TextMuted
    Box(
        modifier = modifier
            .clip(RoundedCornerShape(6.dp))
            .background(color.copy(alpha = 0.14f))
            .border(1.dp, color.copy(alpha = 0.6f), RoundedCornerShape(6.dp))
            .padding(vertical = 5.dp),
        contentAlignment = Alignment.Center,
    ) {
        Text(
            text = if (online) "$label OK" else "$label --",
            color = color,
            fontSize = 11.sp,
            fontWeight = FontWeight.Bold,
            fontFamily = FontFamily.Monospace,
        )
    }
}

@Composable
private fun StatusPill(text: String, color: Color) {
    Box(
        modifier = Modifier
            .clip(RoundedCornerShape(6.dp))
            .background(color.copy(alpha = 0.14f))
            .border(1.dp, color.copy(alpha = 0.6f), RoundedCornerShape(6.dp))
            .padding(horizontal = 8.dp, vertical = 4.dp),
    ) {
        Text(
            text = text,
            color = color,
            fontSize = 11.sp,
            fontWeight = FontWeight.Bold,
            fontFamily = FontFamily.Monospace,
        )
    }
}

@Composable
private fun ActionPill(
    text: String,
    active: Boolean,
    activeColor: Color,
    onClick: () -> Unit,
) {
    val color = if (active) activeColor else TextMuted
    Box(
        modifier = Modifier
            .clip(RoundedCornerShape(6.dp))
            .background(if (active) activeColor.copy(alpha = 0.2f) else CardBg)
            .border(1.dp, if (active) activeColor else CardBorder, RoundedCornerShape(6.dp))
            .clickable { onClick() }
            .padding(horizontal = 9.dp, vertical = 5.dp),
    ) {
        Text(
            text = text,
            color = color,
            fontSize = 11.sp,
            fontWeight = FontWeight.Bold,
            fontFamily = FontFamily.Monospace,
        )
    }
}
