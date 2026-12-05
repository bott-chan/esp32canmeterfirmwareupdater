package com.r56canmeter.app.telemetry

import android.Manifest
import android.content.Context
import android.content.pm.PackageManager
import android.os.Build
import android.os.SystemClock
import androidx.core.content.ContextCompat
import com.r56canmeter.app.alert.AlertHistoryEntry
import com.r56canmeter.app.alert.AlertNotifier
import com.r56canmeter.app.decoder.AlertSeverity
import com.r56canmeter.app.decoder.N14AlertCode
import com.r56canmeter.app.decoder.R56CanDecoder
import com.r56canmeter.app.decoder.R56MeterState
import com.r56canmeter.app.network.DemoFaultType
import com.r56canmeter.app.network.PeerWifiState
import com.r56canmeter.app.network.R56LinkDiagnostics
import com.r56canmeter.app.network.R56UdpReceiver
import com.r56canmeter.app.network.R56WifiConnector
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.update
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch

enum class OverlayThemeMode(val label: String) {
    AUTO("自動"),
    LIGHT("昼マップ"),
    DARK("夜マップ");

    fun next(): OverlayThemeMode {
        val all = entries
        return all[(ordinal + 1) % all.size]
    }
}

enum class OverlaySizeMode(val label: String) {
    COMPACT("標準"),
    MINI("ミニ"),
    BADGE("最小");

    fun next(): OverlaySizeMode {
        val all = entries
        return all[(ordinal + 1) % all.size]
    }
}

data class OverlayConfig(
    val themeMode: OverlayThemeMode = OverlayThemeMode.AUTO,
    val sizeMode: OverlaySizeMode = OverlaySizeMode.COMPACT,
    val opacityPct: Int = 90,
    val posX: Int = -1,
    val posY: Int = -1,
)

data class OverlayAlertBanner(
    val title: String,
    val detail: String,
    val severity: AlertSeverity,
)

object OverlayAlertFormatter {
    fun formatBanner(meter: R56MeterState): OverlayAlertBanner? {
        val n14 = meter.n14AlertCode
        val sensorErr = meter.activeSensorErrors.firstOrNull()
        return when {
            n14 != N14AlertCode.NONE -> OverlayAlertBanner(
                title = "⚠ ${n14.title}",
                detail = n14.message,
                severity = n14.severity,
            )
            sensorErr != null -> OverlayAlertBanner(
                title = "⚠ ${sensorErr.title}",
                detail = sensorErr.message,
                severity = sensorErr.severity,
            )
            else -> null
        }
    }
}

object OverlayPositionClamper {
    fun clamp(
        x: Int,
        y: Int,
        viewWidth: Int,
        viewHeight: Int,
        screenWidth: Int,
        screenHeight: Int,
        marginPx: Int,
    ): Pair<Int, Int> {
        val maxX = (screenWidth - viewWidth - marginPx).coerceAtLeast(marginPx)
        val maxY = (screenHeight - viewHeight - marginPx).coerceAtLeast(marginPx)
        return x.coerceIn(marginPx, maxX) to y.coerceIn(marginPx, maxY)
    }
}

data class R56TelemetrySnapshot(
    val meter: R56MeterState = R56MeterState(),
    val demoMode: Boolean = false,
    val demoFault: DemoFaultType = DemoFaultType.NONE,
    val voiceEnabled: Boolean = true,
    val hasNotificationPermission: Boolean = true,
    val hasLocalNetworkPermission: Boolean = true,
    val socketError: String? = null,
    val linkDiag: R56LinkDiagnostics = R56LinkDiagnostics(),
    val bridgeAckAlive: Boolean = false,
    val peerWifiState: PeerWifiState = PeerWifiState.IDLE,
    val alertHistory: List<AlertHistoryEntry> = emptyList(),
    val overlayRunning: Boolean = false,
    val overlayConfig: OverlayConfig = OverlayConfig(),
)

/**
 * Application-scoped telemetry hub shared between `MainActivity` (`R56ViewModel`)
 * and `R56OverlayService` so only one UDP socket runs and alerts continue seamlessly
 * while Google Maps is in the foreground.
 */
class R56TelemetryManager private constructor(context: Context) {

    companion object {
        private const val PREFS_NAME = "r56_overlay_prefs"
        private const val KEY_THEME = "theme_mode"
        private const val KEY_SIZE = "size_mode"
        private const val KEY_OPACITY = "opacity_pct"
        private const val KEY_POS_X = "pos_x"
        private const val KEY_POS_Y = "pos_y"

        @Volatile
        private var instance: R56TelemetryManager? = null

        fun getInstance(context: Context): R56TelemetryManager {
            return instance ?: synchronized(this) {
                instance ?: R56TelemetryManager(context.applicationContext).also { instance = it }
            }
        }
    }

    private val appContext = context.applicationContext
    private val prefs = appContext.getSharedPreferences(PREFS_NAME, Context.MODE_PRIVATE)
    private val scope = CoroutineScope(SupervisorJob() + Dispatchers.Main.immediate)

    private val decoder = R56CanDecoder(startInSimMode = false)
    private val notifier = AlertNotifier(appContext)
    private val wifiConnector = R56WifiConnector(appContext)
    private val receiver = R56UdpReceiver(appContext, decoder) { wifiConnector.activeNetwork }

    @Volatile
    private var currentFault: DemoFaultType = DemoFaultType.NONE

    private val _snapshot = MutableStateFlow(
        R56TelemetrySnapshot(
            hasNotificationPermission = notifier.hasNotificationPermission(),
            hasLocalNetworkPermission = checkLocalNetworkPermission(),
            overlayConfig = loadOverlayConfig(),
        ),
    )
    val snapshot: StateFlow<R56TelemetrySnapshot> = _snapshot.asStateFlow()

    init {
        receiver.startUdp(scope)

        scope.launch {
            while (isActive) {
                val nowMs = SystemClock.elapsedRealtime()
                val meterSnapshot = decoder.tick(nowMs)
                notifier.onAlertsUpdated(
                    n14Mask = meterSnapshot.n14ConfirmedMask,
                    sensorErrors = meterSnapshot.activeSensorErrors,
                    state = meterSnapshot,
                    nowMs = nowMs,
                )
                val diag = receiver.linkDiag
                _snapshot.update { prev ->
                    prev.copy(
                        meter = meterSnapshot,
                        socketError = receiver.lastError,
                        linkDiag = diag,
                        bridgeAckAlive = diag.isAckAlive(nowMs),
                        hasNotificationPermission = notifier.hasNotificationPermission(),
                        hasLocalNetworkPermission = checkLocalNetworkPermission(),
                    )
                }
                delay(40L)
            }
        }

        scope.launch {
            notifier.history.collect { entries ->
                _snapshot.update { it.copy(alertHistory = entries) }
            }
        }

        scope.launch {
            wifiConnector.state.collect { peerState ->
                _snapshot.update { it.copy(peerWifiState = peerState) }
            }
        }
    }

    fun togglePeerWifi() = wifiConnector.toggle()

    fun connectPeerWifi() = wifiConnector.connect()

    fun disconnectPeerWifi() = wifiConnector.disconnect()

    fun toggleDemoMode() {
        val next = !_snapshot.value.demoMode
        if (next) {
            currentFault = DemoFaultType.NONE
            receiver.startDemo(scope) { currentFault }
            _snapshot.update { it.copy(demoMode = true, demoFault = DemoFaultType.NONE) }
        } else {
            currentFault = DemoFaultType.NONE
            receiver.startUdp(scope)
            _snapshot.update { it.copy(demoMode = false, demoFault = DemoFaultType.NONE) }
        }
    }

    fun selectDemoFault(fault: DemoFaultType) {
        currentFault = fault
        if (!_snapshot.value.demoMode) {
            receiver.startDemo(scope) { currentFault }
        }
        _snapshot.update { it.copy(demoMode = true, demoFault = fault) }
    }

    fun toggleVoice() {
        val next = !_snapshot.value.voiceEnabled
        notifier.voiceEnabled = next
        _snapshot.update { it.copy(voiceEnabled = next) }
    }

    fun resetPeaks() {
        decoder.resetPeaks()
    }

    fun triggerTestNotification() {
        notifier.triggerTestNotification(_snapshot.value.meter)
    }

    fun clearAlertHistory() {
        notifier.clearHistory()
    }

    fun checkLocalNetworkPermission(): Boolean {
        return if (Build.VERSION.SDK_INT >= 37) {
            ContextCompat.checkSelfPermission(
                appContext,
                Manifest.permission.ACCESS_LOCAL_NETWORK,
            ) == PackageManager.PERMISSION_GRANTED
        } else {
            true
        }
    }

    fun refreshPermissionStatus() {
        val prevLocal = _snapshot.value.hasLocalNetworkPermission
        val nowLocal = checkLocalNetworkPermission()
        _snapshot.update {
            it.copy(
                hasNotificationPermission = notifier.hasNotificationPermission(),
                hasLocalNetworkPermission = nowLocal,
            )
        }
        if (!prevLocal && nowLocal && !_snapshot.value.demoMode) {
            receiver.startUdp(scope)
        }
    }

    fun setOverlayRunning(running: Boolean) {
        _snapshot.update { it.copy(overlayRunning = running) }
    }

    fun setOverlayTheme(mode: OverlayThemeMode) {
        updateOverlayConfig { it.copy(themeMode = mode) }
    }

    fun cycleOverlayTheme() {
        updateOverlayConfig { it.copy(themeMode = it.themeMode.next()) }
    }

    fun setOverlaySize(mode: OverlaySizeMode) {
        updateOverlayConfig { it.copy(sizeMode = mode) }
    }

    fun cycleOverlaySize() {
        updateOverlayConfig { it.copy(sizeMode = it.sizeMode.next()) }
    }

    fun setOverlayOpacity(opacityPct: Int) {
        val clamped = opacityPct.coerceIn(50, 100)
        updateOverlayConfig { it.copy(opacityPct = clamped) }
    }

    fun setOverlayPosition(x: Int, y: Int) {
        updateOverlayConfig { it.copy(posX = x, posY = y) }
    }

    private fun updateOverlayConfig(transform: (OverlayConfig) -> OverlayConfig) {
        val next = transform(_snapshot.value.overlayConfig)
        saveOverlayConfig(next)
        _snapshot.update { it.copy(overlayConfig = next) }
    }

    private fun loadOverlayConfig(): OverlayConfig {
        val themeName = prefs.getString(KEY_THEME, OverlayThemeMode.AUTO.name)
        val sizeName = prefs.getString(KEY_SIZE, OverlaySizeMode.COMPACT.name)
        val theme = OverlayThemeMode.entries.firstOrNull { it.name == themeName } ?: OverlayThemeMode.AUTO
        val size = OverlaySizeMode.entries.firstOrNull { it.name == sizeName } ?: OverlaySizeMode.COMPACT
        val opacity = prefs.getInt(KEY_OPACITY, 90).coerceIn(50, 100)
        val posX = prefs.getInt(KEY_POS_X, -1)
        val posY = prefs.getInt(KEY_POS_Y, -1)
        return OverlayConfig(
            themeMode = theme,
            sizeMode = size,
            opacityPct = opacity,
            posX = posX,
            posY = posY,
        )
    }

    private fun saveOverlayConfig(config: OverlayConfig) {
        prefs.edit()
            .putString(KEY_THEME, config.themeMode.name)
            .putString(KEY_SIZE, config.sizeMode.name)
            .putInt(KEY_OPACITY, config.opacityPct)
            .putInt(KEY_POS_X, config.posX)
            .putInt(KEY_POS_Y, config.posY)
            .apply()
    }
}
