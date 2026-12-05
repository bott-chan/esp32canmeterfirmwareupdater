package com.r56canmeter.app.overlay

import android.app.Notification
import android.app.NotificationChannel
import android.app.NotificationManager
import android.app.PendingIntent
import android.app.Service
import android.content.Context
import android.content.Intent
import android.content.pm.ServiceInfo
import android.content.res.Configuration
import android.graphics.PixelFormat
import android.os.Build
import android.os.IBinder
import android.provider.Settings
import android.util.TypedValue
import android.view.Gravity
import android.view.WindowManager
import androidx.core.app.NotificationCompat
import androidx.core.app.ServiceCompat
import com.r56canmeter.app.MainActivity
import com.r56canmeter.app.R
import com.r56canmeter.app.telemetry.OverlayPositionClamper
import com.r56canmeter.app.telemetry.R56TelemetryManager
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.cancel
import kotlinx.coroutines.launch

class R56OverlayService : Service() {

    companion object {
        const val ACTION_START = "com.r56canmeter.app.overlay.ACTION_START"
        const val ACTION_STOP = "com.r56canmeter.app.overlay.ACTION_STOP"
        private const val CHANNEL_ID = "r56_overlay_service"
        private const val NOTIF_ID = 4201
    }

    private lateinit var telemetryManager: R56TelemetryManager
    private lateinit var windowManager: WindowManager
    private var overlayView: R56OverlayView? = null
    private var layoutParams: WindowManager.LayoutParams? = null

    private val serviceScope = CoroutineScope(SupervisorJob() + Dispatchers.Main.immediate)
    private var renderJob: Job? = null

    override fun onCreate() {
        super.onCreate()
        telemetryManager = R56TelemetryManager.getInstance(applicationContext)
        windowManager = getSystemService(Context.WINDOW_SERVICE) as WindowManager
        createServiceChannel()
    }

    override fun onStartCommand(intent: Intent?, flags: Int, startId: Int): Int {
        if (intent?.action == ACTION_STOP) {
            stopSelf()
            return START_NOT_STICKY
        }

        if (!Settings.canDrawOverlays(this)) {
            telemetryManager.setOverlayRunning(false)
            stopSelf()
            return START_NOT_STICKY
        }

        val fgType = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.UPSIDE_DOWN_CAKE) {
            ServiceInfo.FOREGROUND_SERVICE_TYPE_SPECIAL_USE
        } else {
            0
        }
        ServiceCompat.startForeground(this, NOTIF_ID, buildNotification(), fgType)

        ensureOverlayAttached()
        telemetryManager.setOverlayRunning(true)
        return START_STICKY
    }

    override fun onConfigurationChanged(newConfig: Configuration) {
        super.onConfigurationChanged(newConfig)
        clampAndUpdateLayout()
        overlayView?.render(telemetryManager.snapshot.value)
    }

    override fun onDestroy() {
        renderJob?.cancel()
        renderJob = null
        overlayView?.let { view ->
            try {
                windowManager.removeView(view)
            } catch (_: Throwable) {
            }
        }
        overlayView = null
        layoutParams = null
        telemetryManager.setOverlayRunning(false)
        serviceScope.cancel()
        super.onDestroy()
    }

    override fun onBind(intent: Intent?): IBinder? = null

    private fun ensureOverlayAttached() {
        if (overlayView != null) return

        val config = telemetryManager.snapshot.value.overlayConfig
        val defaultX = dp(16)
        val defaultY = dp(110)

        val params = WindowManager.LayoutParams(
            WindowManager.LayoutParams.WRAP_CONTENT,
            WindowManager.LayoutParams.WRAP_CONTENT,
            WindowManager.LayoutParams.TYPE_APPLICATION_OVERLAY,
            WindowManager.LayoutParams.FLAG_NOT_FOCUSABLE or
                WindowManager.LayoutParams.FLAG_LAYOUT_IN_SCREEN,
            PixelFormat.TRANSLUCENT,
        ).apply {
            gravity = Gravity.TOP or Gravity.START
            x = if (config.posX >= 0) config.posX else defaultX
            y = if (config.posY >= 0) config.posY else defaultY
        }

        val view = R56OverlayView(
            context = this,
            onDragDelta = { dx, dy ->
                val lp = layoutParams ?: return@R56OverlayView
                val v = overlayView ?: return@R56OverlayView
                val (sw, sh) = getScreenBounds()
                val (cx, cy) = OverlayPositionClamper.clamp(
                    x = lp.x + dx,
                    y = lp.y + dy,
                    viewWidth = v.width.coerceAtLeast(dp(80)),
                    viewHeight = v.height.coerceAtLeast(dp(40)),
                    screenWidth = sw,
                    screenHeight = sh,
                    marginPx = dp(6),
                )
                lp.x = cx
                lp.y = cy
                try {
                    windowManager.updateViewLayout(v, lp)
                } catch (_: Throwable) {
                }
            },
            onDragEnd = {
                val lp = layoutParams ?: return@R56OverlayView
                telemetryManager.setOverlayPosition(lp.x, lp.y)
            },
            onCycleSize = {
                telemetryManager.cycleOverlaySize()
                overlayView?.post { clampAndUpdateLayout() }
            },
            onCycleTheme = {
                telemetryManager.cycleOverlayTheme()
            },
            onOpenApp = {
                val openIntent = Intent(this, MainActivity::class.java).apply {
                    addFlags(Intent.FLAG_ACTIVITY_NEW_TASK or Intent.FLAG_ACTIVITY_SINGLE_TOP)
                }
                startActivity(openIntent)
            },
            onCloseOverlay = {
                stopSelf()
            },
        )

        layoutParams = params
        overlayView = view
        windowManager.addView(view, params)
        view.post { clampAndUpdateLayout() }

        renderJob?.cancel()
        renderJob = serviceScope.launch {
            telemetryManager.snapshot.collect { snap ->
                overlayView?.render(snap)
            }
        }
    }

    private fun clampAndUpdateLayout() {
        val lp = layoutParams ?: return
        val v = overlayView ?: return
        val (sw, sh) = getScreenBounds()
        val (cx, cy) = OverlayPositionClamper.clamp(
            x = lp.x,
            y = lp.y,
            viewWidth = v.width.coerceAtLeast(dp(80)),
            viewHeight = v.height.coerceAtLeast(dp(40)),
            screenWidth = sw,
            screenHeight = sh,
            marginPx = dp(6),
        )
        if (cx != lp.x || cy != lp.y) {
            lp.x = cx
            lp.y = cy
            try {
                windowManager.updateViewLayout(v, lp)
                telemetryManager.setOverlayPosition(cx, cy)
            } catch (_: Throwable) {
            }
        }
    }

    private fun getScreenBounds(): Pair<Int, Int> {
        return if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.R) {
            val bounds = windowManager.currentWindowMetrics.bounds
            bounds.width() to bounds.height()
        } else {
            val dm = resources.displayMetrics
            dm.widthPixels to dm.heightPixels
        }
    }

    private fun createServiceChannel() {
        val nm = getSystemService(Context.NOTIFICATION_SERVICE) as NotificationManager
        val channel = NotificationChannel(
            CHANNEL_ID,
            "R56 フローティング HUD",
            NotificationManager.IMPORTANCE_LOW,
        ).apply {
            description = "Googleマップ等の上に R56 メーターを常時表示します"
            setShowBadge(false)
        }
        nm.createNotificationChannel(channel)
    }

    private fun buildNotification(): Notification {
        val openIntent = PendingIntent.getActivity(
            this,
            0,
            Intent(this, MainActivity::class.java).apply {
                flags = Intent.FLAG_ACTIVITY_SINGLE_TOP or Intent.FLAG_ACTIVITY_CLEAR_TOP
            },
            PendingIntent.FLAG_UPDATE_CURRENT or PendingIntent.FLAG_IMMUTABLE,
        )
        val stopIntent = PendingIntent.getService(
            this,
            1,
            Intent(this, R56OverlayService::class.java).apply { action = ACTION_STOP },
            PendingIntent.FLAG_UPDATE_CURRENT or PendingIntent.FLAG_IMMUTABLE,
        )

        return NotificationCompat.Builder(this, CHANNEL_ID)
            .setSmallIcon(R.mipmap.ic_launcher)
            .setContentTitle("R56 HUD 表示中")
            .setContentText("Googleマップ上にリアルタイム表示しています")
            .setOngoing(true)
            .setSilent(true)
            .setContentIntent(openIntent)
            .addAction(0, "HUDを終了", stopIntent)
            .build()
    }

    private fun dp(value: Int): Int =
        TypedValue.applyDimension(
            TypedValue.COMPLEX_UNIT_DIP,
            value.toFloat(),
            resources.displayMetrics,
        ).toInt()
}
