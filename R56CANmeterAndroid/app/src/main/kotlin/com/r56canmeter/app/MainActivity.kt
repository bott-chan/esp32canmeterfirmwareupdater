package com.r56canmeter.app

import android.Manifest
import android.content.Intent
import android.content.pm.PackageManager
import android.net.Uri
import android.os.Build
import android.os.Bundle
import android.provider.Settings
import android.view.WindowManager
import android.widget.Toast
import androidx.activity.ComponentActivity
import androidx.activity.compose.setContent
import androidx.activity.enableEdgeToEdge
import androidx.activity.result.contract.ActivityResultContracts
import androidx.activity.viewModels
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.core.content.ContextCompat
import com.r56canmeter.app.overlay.R56OverlayService
import com.r56canmeter.app.ui.R56DashboardScreen
import com.r56canmeter.app.ui.R56ViewModel
import com.r56canmeter.app.ui.theme.R56CANMeterTheme

class MainActivity : ComponentActivity() {

    private enum class PendingOverlayAction {
        NONE,
        START_ONLY,
        START_AND_MAPS,
    }

    private val viewModel: R56ViewModel by viewModels()
    private var pendingOverlayAction = PendingOverlayAction.NONE

    private val runtimePermissionsLauncher = registerForActivityResult(
        ActivityResultContracts.RequestMultiplePermissions(),
    ) {
        viewModel.refreshPermissions()
    }

    private val overlayPermissionLauncher = registerForActivityResult(
        ActivityResultContracts.StartActivityForResult(),
    ) {
        viewModel.refreshPermissions()
        if (Settings.canDrawOverlays(this)) {
            when (pendingOverlayAction) {
                PendingOverlayAction.START_ONLY -> startOverlayService()
                PendingOverlayAction.START_AND_MAPS -> launchGoogleMapsWithHud()
                PendingOverlayAction.NONE -> Unit
            }
        } else if (pendingOverlayAction != PendingOverlayAction.NONE) {
            Toast.makeText(this, "「他のアプリの上に重ねて表示」を許可してください", Toast.LENGTH_SHORT).show()
        }
        pendingOverlayAction = PendingOverlayAction.NONE
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        enableEdgeToEdge()

        requestMissingRuntimePermissions()

        setContent {
            R56CANMeterTheme(darkTheme = true, dynamicColor = false) {
                val uiState by viewModel.uiState.collectAsState()
                R56DashboardScreen(
                    uiState = uiState,
                    onSelectTab = viewModel::selectTab,
                    onToggleDemo = viewModel::toggleDemoMode,
                    onSelectDemoFault = viewModel::selectDemoFault,
                    onToggleVoice = viewModel::toggleVoice,
                    onResetPeaks = viewModel::resetPeaks,
                    onTogglePeerWifi = viewModel::togglePeerWifi,
                    onRequestNotificationPermission = ::requestNotificationPermissionIfNeeded,
                    onRequestLocalNetworkPermission = ::requestLocalNetworkPermissionIfNeeded,
                    onOpenAppSettings = ::openAppSettings,
                    onTestNotification = viewModel::triggerTestNotification,
                    onClearHistory = viewModel::clearAlertHistory,
                    onToggleOverlay = ::toggleOverlay,
                    onLaunchMapsWithHud = ::launchGoogleMapsWithHud,
                    onRequestOverlayPermission = { requestOverlayPermission(PendingOverlayAction.START_ONLY) },
                    onSelectOverlayTheme = viewModel::setOverlayTheme,
                    onSelectOverlaySize = viewModel::setOverlaySize,
                    onSelectOverlayOpacity = viewModel::setOverlayOpacity,
                )
            }
        }
    }

    override fun onResume() {
        super.onResume()
        viewModel.refreshPermissions()
    }

    private fun toggleOverlay() {
        if (viewModel.uiState.value.overlayRunning) {
            stopOverlayService()
        } else {
            if (Settings.canDrawOverlays(this)) {
                startOverlayService()
            } else {
                requestOverlayPermission(PendingOverlayAction.START_ONLY)
            }
        }
    }

    private fun launchGoogleMapsWithHud() {
        if (!Settings.canDrawOverlays(this)) {
            requestOverlayPermission(PendingOverlayAction.START_AND_MAPS)
            return
        }
        startOverlayService()

        val mapsIntent = packageManager.getLaunchIntentForPackage("com.google.android.apps.maps")
        if (mapsIntent != null) {
            mapsIntent.addFlags(Intent.FLAG_ACTIVITY_NEW_TASK)
            startActivity(mapsIntent)
            return
        }
        val geoIntent = Intent(Intent.ACTION_VIEW, Uri.parse("geo:0,0")).apply {
            addFlags(Intent.FLAG_ACTIVITY_NEW_TASK)
        }
        if (geoIntent.resolveActivity(packageManager) != null) {
            startActivity(geoIntent)
        } else {
            Toast.makeText(this, "Googleマップが見つかりません（HUDのみ起動しました）", Toast.LENGTH_SHORT).show()
        }
    }

    private fun startOverlayService() {
        val intent = Intent(this, R56OverlayService::class.java).apply {
            action = R56OverlayService.ACTION_START
        }
        ContextCompat.startForegroundService(this, intent)
    }

    private fun stopOverlayService() {
        val intent = Intent(this, R56OverlayService::class.java).apply {
            action = R56OverlayService.ACTION_STOP
        }
        startService(intent)
    }

    private fun requestOverlayPermission(afterGrant: PendingOverlayAction) {
        pendingOverlayAction = afterGrant
        val intent = Intent(
            Settings.ACTION_MANAGE_OVERLAY_PERMISSION,
            Uri.parse("package:$packageName"),
        )
        overlayPermissionLauncher.launch(intent)
    }

    private fun requestMissingRuntimePermissions() {
        val toRequest = mutableListOf<String>()
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.TIRAMISU &&
            ContextCompat.checkSelfPermission(this, Manifest.permission.POST_NOTIFICATIONS) != PackageManager.PERMISSION_GRANTED
        ) {
            toRequest.add(Manifest.permission.POST_NOTIFICATIONS)
        }
        if (Build.VERSION.SDK_INT >= 37 &&
            ContextCompat.checkSelfPermission(this, Manifest.permission.ACCESS_LOCAL_NETWORK) != PackageManager.PERMISSION_GRANTED
        ) {
            toRequest.add(Manifest.permission.ACCESS_LOCAL_NETWORK)
        }
        if (toRequest.isNotEmpty()) {
            runtimePermissionsLauncher.launch(toRequest.toTypedArray())
        } else {
            viewModel.refreshPermissions()
        }
    }

    private fun requestNotificationPermissionIfNeeded() {
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.TIRAMISU) {
            val granted = ContextCompat.checkSelfPermission(
                this,
                Manifest.permission.POST_NOTIFICATIONS,
            ) == PackageManager.PERMISSION_GRANTED
            if (!granted) {
                runtimePermissionsLauncher.launch(arrayOf(Manifest.permission.POST_NOTIFICATIONS))
            } else {
                viewModel.refreshPermissions()
            }
        }
    }

    private fun requestLocalNetworkPermissionIfNeeded() {
        if (Build.VERSION.SDK_INT >= 37) {
            val granted = ContextCompat.checkSelfPermission(
                this,
                Manifest.permission.ACCESS_LOCAL_NETWORK,
            ) == PackageManager.PERMISSION_GRANTED
            if (!granted) {
                runtimePermissionsLauncher.launch(arrayOf(Manifest.permission.ACCESS_LOCAL_NETWORK))
            } else {
                viewModel.refreshPermissions()
            }
        }
    }

    private fun openAppSettings() {
        val intent = Intent(
            Settings.ACTION_APPLICATION_DETAILS_SETTINGS,
            Uri.fromParts("package", packageName, null),
        )
        startActivity(intent)
    }
}
