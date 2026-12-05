package com.r56canmeter.app.ui

import android.app.Application
import android.provider.Settings
import androidx.lifecycle.AndroidViewModel
import androidx.lifecycle.viewModelScope
import com.r56canmeter.app.alert.AlertHistoryEntry
import com.r56canmeter.app.decoder.R56MeterState
import com.r56canmeter.app.network.DemoFaultType
import com.r56canmeter.app.network.PeerWifiState
import com.r56canmeter.app.network.R56LinkDiagnostics
import com.r56canmeter.app.telemetry.OverlayConfig
import com.r56canmeter.app.telemetry.OverlaySizeMode
import com.r56canmeter.app.telemetry.OverlayThemeMode
import com.r56canmeter.app.telemetry.R56TelemetryManager
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.update
import kotlinx.coroutines.launch

enum class DashboardTab(val label: String) {
    METER("METER"),
    N14_DIAG("N14 DIAG"),
    ALERTS("ALERTS"),
}

data class R56UiState(
    val meter: R56MeterState = R56MeterState(),
    val selectedTab: DashboardTab = DashboardTab.METER,
    val demoMode: Boolean = false,
    val demoFault: DemoFaultType = DemoFaultType.NONE,
    val voiceEnabled: Boolean = true,
    val hasNotificationPermission: Boolean = true,
    val hasLocalNetworkPermission: Boolean = true,
    val hasOverlayPermission: Boolean = false,
    val overlayRunning: Boolean = false,
    val overlayConfig: OverlayConfig = OverlayConfig(),
    val socketError: String? = null,
    val linkDiag: R56LinkDiagnostics = R56LinkDiagnostics(),
    val bridgeAckAlive: Boolean = false,
    val peerWifiState: PeerWifiState = PeerWifiState.IDLE,
    val alertHistory: List<AlertHistoryEntry> = emptyList(),
)

class R56ViewModel(application: Application) : AndroidViewModel(application) {

    private val telemetry = R56TelemetryManager.getInstance(application)

    private val _uiState = MutableStateFlow(
        R56UiState(
            hasOverlayPermission = Settings.canDrawOverlays(application),
        ),
    )
    val uiState: StateFlow<R56UiState> = _uiState.asStateFlow()

    init {
        viewModelScope.launch {
            telemetry.snapshot.collect { snap ->
                _uiState.update { prev ->
                    prev.copy(
                        meter = snap.meter,
                        demoMode = snap.demoMode,
                        demoFault = snap.demoFault,
                        voiceEnabled = snap.voiceEnabled,
                        hasNotificationPermission = snap.hasNotificationPermission,
                        hasLocalNetworkPermission = snap.hasLocalNetworkPermission,
                        hasOverlayPermission = Settings.canDrawOverlays(getApplication()),
                        overlayRunning = snap.overlayRunning,
                        overlayConfig = snap.overlayConfig,
                        socketError = snap.socketError,
                        linkDiag = snap.linkDiag,
                        bridgeAckAlive = snap.bridgeAckAlive,
                        peerWifiState = snap.peerWifiState,
                        alertHistory = snap.alertHistory,
                    )
                }
            }
        }
    }

    fun selectTab(tab: DashboardTab) {
        _uiState.update { it.copy(selectedTab = tab) }
    }

    fun toggleDemoMode() = telemetry.toggleDemoMode()

    fun selectDemoFault(fault: DemoFaultType) = telemetry.selectDemoFault(fault)

    fun toggleVoice() = telemetry.toggleVoice()

    fun resetPeaks() = telemetry.resetPeaks()

    fun triggerTestNotification() = telemetry.triggerTestNotification()

    fun clearAlertHistory() = telemetry.clearAlertHistory()

    fun togglePeerWifi() = telemetry.togglePeerWifi()

    fun setOverlayTheme(mode: OverlayThemeMode) = telemetry.setOverlayTheme(mode)

    fun setOverlaySize(mode: OverlaySizeMode) = telemetry.setOverlaySize(mode)

    fun setOverlayOpacity(pct: Int) = telemetry.setOverlayOpacity(pct)

    fun refreshPermissions() {
        telemetry.refreshPermissionStatus()
        _uiState.update {
            it.copy(hasOverlayPermission = Settings.canDrawOverlays(getApplication()))
        }
    }
}
