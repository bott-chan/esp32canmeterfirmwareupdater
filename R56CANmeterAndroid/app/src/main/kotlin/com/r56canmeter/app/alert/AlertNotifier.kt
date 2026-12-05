package com.r56canmeter.app.alert

import android.Manifest
import android.app.NotificationChannel
import android.app.NotificationManager
import android.app.PendingIntent
import android.content.Context
import android.content.Intent
import android.content.pm.PackageManager
import android.os.Build
import android.speech.tts.TextToSpeech
import androidx.core.app.NotificationCompat
import androidx.core.app.NotificationManagerCompat
import androidx.core.content.ContextCompat
import com.r56canmeter.app.MainActivity
import com.r56canmeter.app.R
import com.r56canmeter.app.decoder.AlertSeverity
import com.r56canmeter.app.decoder.N14AlertCode
import com.r56canmeter.app.decoder.R56MeterState
import com.r56canmeter.app.decoder.SensorError
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import java.util.concurrent.ConcurrentHashMap

data class AlertHistoryEntry(
    val id: Long,
    val timeLabel: String,
    val key: String,
    val title: String,
    val detail: String,
    val severity: AlertSeverity,
    val metricsSummary: String,
)

class AlertNotifier(private val context: Context) {

    companion object {
        const val CHANNEL_ID = "r56_engine_alerts"
        private const val ALERT_COOLDOWN_MS = 30_000L
        private const val MAX_HISTORY = 100
    }

    private val notificationManager =
        context.getSystemService(Context.NOTIFICATION_SERVICE) as NotificationManager

    private var tts: TextToSpeech? = null
    @Volatile
    private var ttsReady = false
    @Volatile
    var voiceEnabled: Boolean = true

    private val lastNotifiedMs = ConcurrentHashMap<String, Long>()
    private val prevActiveKeys = HashSet<String>()
    private var nextHistoryId = 1L

    private val _history = MutableStateFlow<List<AlertHistoryEntry>>(emptyList())
    val history: StateFlow<List<AlertHistoryEntry>> = _history.asStateFlow()

    init {
        createNotificationChannel()
        initTts()
    }

    private fun createNotificationChannel() {
        val channel = NotificationChannel(
            CHANNEL_ID,
            "R56 異常・センサー警告",
            NotificationManager.IMPORTANCE_HIGH,
        ).apply {
            description = "N14B16A エンジン保護アラートおよび CAN/UDP センサーエラー通知"
            enableVibration(true)
            vibrationPattern = longArrayOf(0L, 250L, 120L, 250L)
        }
        notificationManager.createNotificationChannel(channel)
    }

    private fun initTts() {
        try {
            tts = TextToSpeech(context.applicationContext) { status ->
                if (status == TextToSpeech.SUCCESS) {
                    val res = tts?.setLanguage(Locale.JAPANESE)
                    ttsReady = res != TextToSpeech.LANG_MISSING_DATA &&
                        res != TextToSpeech.LANG_NOT_SUPPORTED
                }
            }
        } catch (_: Throwable) {
            ttsReady = false
        }
    }

    fun hasNotificationPermission(): Boolean {
        return if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.TIRAMISU) {
            ContextCompat.checkSelfPermission(
                context,
                Manifest.permission.POST_NOTIFICATIONS,
            ) == PackageManager.PERMISSION_GRANTED
        } else {
            true
        }
    }

    @Synchronized
    fun onAlertsUpdated(
        n14Mask: Int,
        sensorErrors: Set<SensorError>,
        state: R56MeterState,
        nowMs: Long,
    ) {
        val currentKeys = LinkedHashSet<String>()

        for (code in 1..8) {
            if ((n14Mask and (1 shl code)) != 0) {
                val alert = N14AlertCode.fromCode(code)
                val key = "N14_${alert.code}"
                currentKeys.add(key)
                maybeDispatch(
                    key = key,
                    notifId = 100 + alert.code,
                    title = "[N14] ${alert.title}",
                    message = alert.message,
                    spokenText = alert.spokenText,
                    severity = alert.severity,
                    state = state,
                    nowMs = nowMs,
                    isNewlyActive = !prevActiveKeys.contains(key),
                )
            }
        }

        for (err in sensorErrors) {
            val key = err.id
            currentKeys.add(key)
            maybeDispatch(
                key = key,
                notifId = 200 + err.ordinal,
                title = "[SENSOR] ${err.title}",
                message = err.message,
                spokenText = err.spokenText,
                severity = err.severity,
                state = state,
                nowMs = nowMs,
                isNewlyActive = !prevActiveKeys.contains(key),
            )
        }

        prevActiveKeys.clear()
        prevActiveKeys.addAll(currentKeys)
    }

    fun triggerTestNotification(state: R56MeterState) {
        val nowMs = System.currentTimeMillis()
        dispatchAlert(
            key = "TEST_ALERT",
            notifId = 999,
            title = "[TEST] 通知・音声アラート確認",
            message = "R56 CAN Meter のシステム通知と音声警告が正常に動作しています",
            spokenText = "テスト通知です。R56 CANメーターの警告システムは正常です。",
            severity = AlertSeverity.WARNING,
            state = state,
            wallTimeMs = nowMs,
        )
    }

    @Synchronized
    fun clearHistory() {
        _history.value = emptyList()
        lastNotifiedMs.clear()
        prevActiveKeys.clear()
    }

    private fun maybeDispatch(
        key: String,
        notifId: Int,
        title: String,
        message: String,
        spokenText: String,
        severity: AlertSeverity,
        state: R56MeterState,
        nowMs: Long,
        isNewlyActive: Boolean,
    ) {
        val lastMs = lastNotifiedMs[key] ?: 0L
        val cooldownExpired = (nowMs - lastMs) >= ALERT_COOLDOWN_MS
        if (!isNewlyActive && !cooldownExpired) return

        lastNotifiedMs[key] = nowMs
        dispatchAlert(
            key = key,
            notifId = notifId,
            title = title,
            message = message,
            spokenText = spokenText,
            severity = severity,
            state = state,
            wallTimeMs = System.currentTimeMillis(),
        )
    }

    private fun dispatchAlert(
        key: String,
        notifId: Int,
        title: String,
        message: String,
        spokenText: String,
        severity: AlertSeverity,
        state: R56MeterState,
        wallTimeMs: Long,
    ) {
        val timeFmt = SimpleDateFormat("HH:mm:ss", Locale.US).format(Date(wallTimeMs))
        val metricsSummary = String.format(
            Locale.US,
            "%.0frpm | %+.2fbar | %.1fMPa | 水%.0f°C | 油%.0f°C | %.1fV",
            state.rpm,
            state.boostBar,
            state.railPressMpa,
            state.coolantC,
            state.oilC,
            state.batteryV,
        )

        val entry = AlertHistoryEntry(
            id = nextHistoryId++,
            timeLabel = timeFmt,
            key = key,
            title = title,
            detail = message,
            severity = severity,
            metricsSummary = metricsSummary,
        )
        _history.value = (listOf(entry) + _history.value).take(MAX_HISTORY)

        postSystemNotification(notifId, title, "$message\n$metricsSummary", severity)

        if (voiceEnabled && ttsReady && spokenText.isNotEmpty()) {
            try {
                tts?.speak(spokenText, TextToSpeech.QUEUE_ADD, null, "r56_alert_$notifId")
            } catch (_: Throwable) {
            }
        }
    }

    private fun postSystemNotification(
        notifId: Int,
        title: String,
        body: String,
        severity: AlertSeverity,
    ) {
        if (!hasNotificationPermission()) return

        val intent = Intent(context, MainActivity::class.java).apply {
            flags = Intent.FLAG_ACTIVITY_SINGLE_TOP or Intent.FLAG_ACTIVITY_CLEAR_TOP
        }
        val pendingIntent = PendingIntent.getActivity(
            context,
            0,
            intent,
            PendingIntent.FLAG_UPDATE_CURRENT or PendingIntent.FLAG_IMMUTABLE,
        )

        val priority = if (severity == AlertSeverity.CRITICAL) {
            NotificationCompat.PRIORITY_MAX
        } else {
            NotificationCompat.PRIORITY_HIGH
        }

        val notification = NotificationCompat.Builder(context, CHANNEL_ID)
            .setSmallIcon(R.mipmap.ic_launcher)
            .setContentTitle(title)
            .setContentText(body)
            .setStyle(NotificationCompat.BigTextStyle().bigText(body))
            .setPriority(priority)
            .setCategory(NotificationCompat.CATEGORY_ALARM)
            .setAutoCancel(true)
            .setContentIntent(pendingIntent)
            .build()

        try {
            NotificationManagerCompat.from(context).notify(notifId, notification)
        } catch (_: SecurityException) {
        }
    }

    fun shutdown() {
        try {
            tts?.stop()
            tts?.shutdown()
        } catch (_: Throwable) {
        }
        tts = null
        ttsReady = false
    }
}
