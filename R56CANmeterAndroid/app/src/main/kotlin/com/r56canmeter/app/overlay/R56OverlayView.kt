package com.r56canmeter.app.overlay

import android.annotation.SuppressLint
import android.content.Context
import android.content.res.Configuration
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.graphics.RectF
import android.graphics.Typeface
import android.graphics.drawable.GradientDrawable
import android.text.TextUtils
import android.util.TypedValue
import android.view.Gravity
import android.view.MotionEvent
import android.view.View
import android.view.ViewConfiguration
import android.widget.LinearLayout
import android.widget.TextView
import com.r56canmeter.app.decoder.AlertSeverity
import com.r56canmeter.app.decoder.R56CanDecoder
import com.r56canmeter.app.decoder.ThermostatState
import com.r56canmeter.app.telemetry.OverlayAlertFormatter
import com.r56canmeter.app.telemetry.OverlayConfig
import com.r56canmeter.app.telemetry.OverlaySizeMode
import com.r56canmeter.app.telemetry.OverlayThemeMode
import com.r56canmeter.app.telemetry.R56TelemetrySnapshot
import java.util.Locale
import kotlin.math.abs

/**
 * Floating HUD card styled to blend naturally with Google Maps navigation
 * (Material pill corners, adaptive Day/Night Google Maps palette, thin RPM bar,
 * and automatic high-contrast alert popup strip).
 */
@SuppressLint("ViewConstructor")
class R56OverlayView(
    context: Context,
    private val onDragDelta: (dx: Int, dy: Int) -> Unit,
    private val onDragEnd: () -> Unit,
    private val onCycleSize: () -> Unit,
    private val onCycleTheme: () -> Unit,
    private val onOpenApp: () -> Unit,
    private val onCloseOverlay: () -> Unit,
) : LinearLayout(context) {

    private data class Palette(
        val isDark: Boolean,
        val cardBg: Int,
        val cardBorder: Int,
        val chipBg: Int,
        val textPrimary: Int,
        val textMuted: Int,
        val blue: Int,
        val green: Int,
        val amber: Int,
        val red: Int,
    )

    private val mainCard = LinearLayout(context)
    private val alertBanner = LinearLayout(context)

    // Compact views
    private val compactContainer = LinearLayout(context)
    private val rpmBar = RpmThinBarView(context)
    private val compactDot = View(context)
    private val compactStatusTxt = TextView(context)
    private val themeBtn = TextView(context)
    private val sizeBtn = TextView(context)
    private val openBtn = TextView(context)
    private val closeBtn = TextView(context)

    private val gearChip = TextView(context)
    private val speedTxt = TextView(context)
    private val rpmTxt = TextView(context)
    private val boostLbl = TextView(context)
    private val boostVal = TextView(context)
    private val waterLbl = TextView(context)
    private val waterVal = TextView(context)
    private val oilLbl = TextView(context)
    private val oilVal = TextView(context)
    private val hpfpLbl = TextView(context)
    private val hpfpVal = TextView(context)

    // Mini views
    private val miniContainer = LinearLayout(context)
    private val miniDot = View(context)
    private val miniText = TextView(context)
    private val miniCloseBtn = TextView(context)

    // Badge views
    private val badgeContainer = LinearLayout(context)
    private val badgeDot = View(context)
    private val badgeText = TextView(context)

    // Alert banner views
    private val alertTitleTxt = TextView(context)
    private val alertDetailTxt = TextView(context)

    private val touchSlop = ViewConfiguration.get(context).scaledTouchSlop
    private var lastRawX = 0f
    private var lastRawY = 0f
    private var downRawX = 0f
    private var downRawY = 0f
    private var dragging = false
    private var pulseCounter = 0

    init {
        orientation = VERTICAL
        clipToPadding = false
        clipChildren = false

        buildMainCard()
        buildAlertBanner()

        addView(mainCard, LayoutParams(LayoutParams.WRAP_CONTENT, LayoutParams.WRAP_CONTENT))
        addView(
            alertBanner,
            LayoutParams(LayoutParams.WRAP_CONTENT, LayoutParams.WRAP_CONTENT).apply {
                topMargin = dp(6)
            },
        )
        alertBanner.visibility = GONE
    }

    @SuppressLint("ClickableViewAccessibility")
    private fun buildMainCard() {
        mainCard.orientation = VERTICAL
        mainCard.elevation = dp(6).toFloat()
        mainCard.setOnTouchListener { _, event ->
            when (event.actionMasked) {
                MotionEvent.ACTION_DOWN -> {
                    lastRawX = event.rawX
                    lastRawY = event.rawY
                    downRawX = event.rawX
                    downRawY = event.rawY
                    dragging = false
                    true
                }
                MotionEvent.ACTION_MOVE -> {
                    val totalDx = event.rawX - downRawX
                    val totalDy = event.rawY - downRawY
                    if (!dragging && (abs(totalDx) > touchSlop || abs(totalDy) > touchSlop)) {
                        dragging = true
                    }
                    if (dragging) {
                        val dx = (event.rawX - lastRawX).toInt()
                        val dy = (event.rawY - lastRawY).toInt()
                        lastRawX = event.rawX
                        lastRawY = event.rawY
                        if (dx != 0 || dy != 0) onDragDelta(dx, dy)
                    }
                    true
                }
                MotionEvent.ACTION_UP -> {
                    if (dragging) {
                        onDragEnd()
                    } else {
                        onCycleSize()
                    }
                    dragging = false
                    true
                }
                MotionEvent.ACTION_CANCEL -> {
                    if (dragging) onDragEnd()
                    dragging = false
                    true
                }
                else -> false
            }
        }

        buildCompactContainer()
        buildMiniContainer()
        buildBadgeContainer()

        mainCard.addView(compactContainer)
        mainCard.addView(miniContainer)
        mainCard.addView(badgeContainer)
    }

    private fun buildCompactContainer() {
        compactContainer.orientation = VERTICAL
        compactContainer.setPadding(dp(12), dp(8), dp(12), dp(10))
        compactContainer.layoutParams = LayoutParams(dp(238), LayoutParams.WRAP_CONTENT)

        compactContainer.addView(
            rpmBar,
            LayoutParams(LayoutParams.MATCH_PARENT, dp(4)).apply {
                bottomMargin = dp(6)
            },
        )

        // Header row: status + quick controls
        val header = LinearLayout(context).apply {
            orientation = HORIZONTAL
            gravity = Gravity.CENTER_VERTICAL
        }
        compactDot.layoutParams = LayoutParams(dp(8), dp(8)).apply { rightMargin = dp(6) }
        compactStatusTxt.apply {
            setTextSize(TypedValue.COMPLEX_UNIT_SP, 11f)
            typeface = Typeface.DEFAULT_BOLD
            layoutParams = LayoutParams(0, LayoutParams.WRAP_CONTENT, 1f)
            maxLines = 1
            ellipsize = TextUtils.TruncateAt.END
        }

        configureHeaderAction(themeBtn, "自") { onCycleTheme() }
        configureHeaderAction(sizeBtn, "−") { onCycleSize() }
        configureHeaderAction(openBtn, "↗") { onOpenApp() }
        configureHeaderAction(closeBtn, "✕") { onCloseOverlay() }

        header.addView(compactDot)
        header.addView(compactStatusTxt)
        header.addView(themeBtn)
        header.addView(sizeBtn)
        header.addView(openBtn)
        header.addView(closeBtn)
        compactContainer.addView(header)

        // Primary row: Gear + Speed + RPM
        val heroRow = LinearLayout(context).apply {
            orientation = HORIZONTAL
            gravity = Gravity.CENTER_VERTICAL
            setPadding(0, dp(6), 0, dp(6))
        }
        gearChip.apply {
            setTextSize(TypedValue.COMPLEX_UNIT_SP, 16f)
            typeface = Typeface.MONOSPACE
            setTypeface(typeface, Typeface.BOLD)
            gravity = Gravity.CENTER
            setPadding(dp(8), dp(2), dp(8), dp(2))
            layoutParams = LayoutParams(dp(34), dp(30)).apply { rightMargin = dp(8) }
        }
        speedTxt.apply {
            setTextSize(TypedValue.COMPLEX_UNIT_SP, 18f)
            typeface = Typeface.MONOSPACE
            setTypeface(typeface, Typeface.BOLD)
            layoutParams = LayoutParams(0, LayoutParams.WRAP_CONTENT, 1f)
        }
        rpmTxt.apply {
            setTextSize(TypedValue.COMPLEX_UNIT_SP, 13f)
            typeface = Typeface.MONOSPACE
            setTypeface(typeface, Typeface.BOLD)
            gravity = Gravity.END
        }
        heroRow.addView(gearChip)
        heroRow.addView(speedTxt)
        heroRow.addView(rpmTxt)
        compactContainer.addView(heroRow)

        // Metrics grid (2x2)
        val row1 = LinearLayout(context).apply {
            orientation = HORIZONTAL
            setPadding(0, dp(2), 0, dp(2))
        }
        row1.addView(buildMetricCell(boostLbl, boostVal, "BOOST"))
        row1.addView(buildMetricCell(waterLbl, waterVal, "水温"))

        val row2 = LinearLayout(context).apply {
            orientation = HORIZONTAL
            setPadding(0, dp(2), 0, 0)
        }
        row2.addView(buildMetricCell(oilLbl, oilVal, "油温"))
        row2.addView(buildMetricCell(hpfpLbl, hpfpVal, "HPFP"))

        compactContainer.addView(row1)
        compactContainer.addView(row2)
    }

    private fun buildMetricCell(lbl: TextView, valTxt: TextView, title: String): LinearLayout {
        lbl.apply {
            text = title
            setTextSize(TypedValue.COMPLEX_UNIT_SP, 10f)
            typeface = Typeface.DEFAULT_BOLD
            layoutParams = LayoutParams(dp(40), LayoutParams.WRAP_CONTENT)
        }
        valTxt.apply {
            setTextSize(TypedValue.COMPLEX_UNIT_SP, 13f)
            typeface = Typeface.MONOSPACE
            setTypeface(typeface, Typeface.BOLD)
        }
        return LinearLayout(context).apply {
            orientation = HORIZONTAL
            gravity = Gravity.CENTER_VERTICAL
            layoutParams = LayoutParams(0, LayoutParams.WRAP_CONTENT, 1f)
            addView(lbl)
            addView(valTxt)
        }
    }

    private fun configureHeaderAction(btn: TextView, label: String, onClick: () -> Unit) {
        btn.apply {
            text = label
            setTextSize(TypedValue.COMPLEX_UNIT_SP, 12f)
            typeface = Typeface.DEFAULT_BOLD
            gravity = Gravity.CENTER
            setPadding(dp(6), dp(2), dp(6), dp(2))
            layoutParams = LayoutParams(LayoutParams.WRAP_CONTENT, LayoutParams.WRAP_CONTENT).apply {
                leftMargin = dp(2)
            }
            setOnClickListener { onClick() }
        }
    }

    private fun buildMiniContainer() {
        miniContainer.orientation = HORIZONTAL
        miniContainer.gravity = Gravity.CENTER_VERTICAL
        miniContainer.setPadding(dp(12), dp(7), dp(10), dp(7))

        miniDot.layoutParams = LayoutParams(dp(8), dp(8)).apply { rightMargin = dp(7) }
        miniText.apply {
            setTextSize(TypedValue.COMPLEX_UNIT_SP, 13f)
            typeface = Typeface.MONOSPACE
            setTypeface(typeface, Typeface.BOLD)
        }
        miniCloseBtn.apply {
            text = "✕"
            setTextSize(TypedValue.COMPLEX_UNIT_SP, 12f)
            typeface = Typeface.DEFAULT_BOLD
            setPadding(dp(8), dp(2), dp(2), dp(2))
            setOnClickListener { onCloseOverlay() }
        }
        miniContainer.addView(miniDot)
        miniContainer.addView(miniText)
        miniContainer.addView(miniCloseBtn)
    }

    private fun buildBadgeContainer() {
        badgeContainer.orientation = HORIZONTAL
        badgeContainer.gravity = Gravity.CENTER_VERTICAL
        badgeContainer.setPadding(dp(11), dp(7), dp(11), dp(7))

        badgeDot.layoutParams = LayoutParams(dp(8), dp(8)).apply { rightMargin = dp(6) }
        badgeText.apply {
            setTextSize(TypedValue.COMPLEX_UNIT_SP, 12f)
            typeface = Typeface.MONOSPACE
            setTypeface(typeface, Typeface.BOLD)
        }
        badgeContainer.addView(badgeDot)
        badgeContainer.addView(badgeText)
    }

    private fun buildAlertBanner() {
        alertBanner.orientation = VERTICAL
        alertBanner.elevation = dp(6).toFloat()
        alertBanner.setPadding(dp(12), dp(7), dp(12), dp(7))
        alertBanner.layoutParams = LayoutParams(dp(238), LayoutParams.WRAP_CONTENT)

        alertTitleTxt.apply {
            setTextSize(TypedValue.COMPLEX_UNIT_SP, 12f)
            typeface = Typeface.DEFAULT_BOLD
            setTextColor(Color.WHITE)
            maxLines = 1
            ellipsize = TextUtils.TruncateAt.END
        }
        alertDetailTxt.apply {
            setTextSize(TypedValue.COMPLEX_UNIT_SP, 11f)
            setTextColor(Color.parseColor("#FFFDE7"))
            maxLines = 2
            ellipsize = TextUtils.TruncateAt.END
        }
        alertBanner.addView(alertTitleTxt)
        alertBanner.addView(alertDetailTxt)
        alertBanner.setOnClickListener { onOpenApp() }
    }

    fun render(snapshot: R56TelemetrySnapshot) {
        pulseCounter++
        val config = snapshot.overlayConfig
        val meter = snapshot.meter
        val palette = resolvePalette(config)

        val cornerRadiusPx = dp(20).toFloat()
        mainCard.background = GradientDrawable().apply {
            shape = GradientDrawable.RECTANGLE
            cornerRadius = cornerRadiusPx
            setColor(palette.cardBg)
            setStroke(dp(1), palette.cardBorder)
        }

        val banner = OverlayAlertFormatter.formatBanner(meter)
        val healthColor = when {
            banner != null -> if (banner.severity == AlertSeverity.CRITICAL) palette.red else palette.amber
            meter.canConnected || snapshot.demoMode -> palette.green
            else -> palette.textMuted
        }
        val dotDrawable = GradientDrawable().apply {
            shape = GradientDrawable.OVAL
            setColor(healthColor)
        }

        when (config.sizeMode) {
            OverlaySizeMode.COMPACT -> {
                compactContainer.visibility = VISIBLE
                miniContainer.visibility = GONE
                badgeContainer.visibility = GONE

                compactDot.background = dotDrawable
                val statusLabel = when {
                    snapshot.demoMode -> "DEMO ${String.format(Locale.US, "%.0fHz", meter.rxFps)}"
                    meter.canConnected -> "R56 ${String.format(Locale.US, "%.0fHz", meter.rxFps)}"
                    else -> "R56 WAIT"
                }
                compactStatusTxt.text = statusLabel
                compactStatusTxt.setTextColor(palette.textMuted)

                themeBtn.text = when (config.themeMode) {
                    OverlayThemeMode.AUTO -> "自"
                    OverlayThemeMode.LIGHT -> "昼"
                    OverlayThemeMode.DARK -> "夜"
                }
                themeBtn.setTextColor(palette.blue)
                sizeBtn.setTextColor(palette.textMuted)
                openBtn.setTextColor(palette.textMuted)
                closeBtn.setTextColor(palette.textMuted)

                rpmBar.update(
                    rpm = meter.rpm,
                    isDark = palette.isDark,
                    greenColor = palette.green,
                    amberColor = palette.amber,
                    redColor = palette.red,
                    blueColor = palette.blue,
                )

                val gearColor = if (meter.gearChar == 'R') palette.red else palette.blue
                gearChip.text = meter.gearChar.toString()
                gearChip.setTextColor(gearColor)
                gearChip.background = GradientDrawable().apply {
                    cornerRadius = dp(8).toFloat()
                    setColor(palette.chipBg)
                }

                speedTxt.text = String.format(Locale.US, "%.0f km/h", meter.speedKmh)
                speedTxt.setTextColor(palette.textPrimary)

                val rpmColor = when {
                    meter.rpm >= R56CanDecoder.SHIFT_RPM_RED_FLASH -> palette.red
                    meter.rpm >= R56CanDecoder.SHIFT_RPM_YELLOW -> palette.amber
                    else -> palette.textMuted
                }
                rpmTxt.text = String.format(Locale.US, "%.0f", meter.rpm)
                rpmTxt.setTextColor(rpmColor)

                boostLbl.setTextColor(palette.textMuted)
                waterLbl.setTextColor(palette.textMuted)
                oilLbl.setTextColor(palette.textMuted)
                hpfpLbl.setTextColor(palette.textMuted)

                boostVal.text = String.format(Locale.US, "%+.2fb", meter.boostBar)
                boostVal.setTextColor(
                    when {
                        meter.boostBar >= R56CanDecoder.WARN_BOOST_CRIT_BAR -> palette.red
                        meter.boostBar >= R56CanDecoder.WARN_BOOST_WARN_BAR -> palette.amber
                        else -> palette.textPrimary
                    },
                )

                waterVal.text = String.format(Locale.US, "%.0f°C", meter.coolantC)
                waterVal.setTextColor(
                    when {
                        meter.coolantC >= R56CanDecoder.WARN_COOLANT_CRIT_C -> palette.red
                        meter.coolantC >= R56CanDecoder.WARN_COOLANT_WARN_C -> palette.amber
                        meter.thermostatState == ThermostatState.STUCK_OPEN -> palette.blue
                        else -> palette.textPrimary
                    },
                )

                oilVal.text = String.format(Locale.US, "%.0f°C", meter.oilC)
                oilVal.setTextColor(
                    when {
                        meter.oilC >= R56CanDecoder.WARN_OIL_CRIT_C -> palette.red
                        meter.oilC >= R56CanDecoder.WARN_OIL_WARN_C -> palette.amber
                        else -> palette.textPrimary
                    },
                )

                hpfpVal.text = String.format(Locale.US, "%.1fM", meter.railPressMpa)
                hpfpVal.setTextColor(
                    when {
                        meter.hpfpHealthPct < 78f -> palette.red
                        meter.hpfpHealthPct < 90f -> palette.amber
                        else -> palette.textPrimary
                    },
                )
            }

            OverlaySizeMode.MINI -> {
                compactContainer.visibility = GONE
                miniContainer.visibility = VISIBLE
                badgeContainer.visibility = GONE

                miniDot.background = dotDrawable
                miniText.text = String.format(
                    Locale.US,
                    "[%c] %+.2fb  水%.0f°  油%.0f°",
                    meter.gearChar,
                    meter.boostBar,
                    meter.coolantC,
                    meter.oilC,
                )
                miniText.setTextColor(palette.textPrimary)
                miniCloseBtn.setTextColor(palette.textMuted)
            }

            OverlaySizeMode.BADGE -> {
                compactContainer.visibility = GONE
                miniContainer.visibility = GONE
                badgeContainer.visibility = VISIBLE

                badgeDot.background = dotDrawable
                badgeText.text = "R56 ${meter.gearChar}"
                badgeText.setTextColor(palette.textPrimary)
            }
        }

        // Integrated warning popup strip (auto-shown even in MINI / BADGE mode)
        if (banner != null) {
            alertBanner.visibility = VISIBLE
            val flashPhase = (pulseCounter / 10) % 2 == 0
            val bg = when (banner.severity) {
                AlertSeverity.CRITICAL -> if (flashPhase) Color.parseColor("#D93025") else Color.parseColor("#B31412")
                AlertSeverity.WARNING -> if (flashPhase) Color.parseColor("#E37400") else Color.parseColor("#C26401")
            }
            alertBanner.background = GradientDrawable().apply {
                cornerRadius = dp(16).toFloat()
                setColor(bg)
                setStroke(dp(1), Color.parseColor("#80FFFFFF"))
            }
            alertTitleTxt.text = banner.title
            alertDetailTxt.text = banner.detail
        } else {
            alertBanner.visibility = GONE
        }
    }

    private fun resolvePalette(config: OverlayConfig): Palette {
        val systemNight = (resources.configuration.uiMode and Configuration.UI_MODE_NIGHT_MASK) ==
            Configuration.UI_MODE_NIGHT_YES
        val isDark = when (config.themeMode) {
            OverlayThemeMode.AUTO -> systemNight
            OverlayThemeMode.DARK -> true
            OverlayThemeMode.LIGHT -> false
        }
        val alpha = ((config.opacityPct.coerceIn(50, 100) * 255) / 100).coerceIn(128, 255)

        return if (isDark) {
            Palette(
                isDark = true,
                cardBg = Color.argb(alpha, 0x1F, 0x24, 0x29),
                cardBorder = Color.parseColor("#553C4043"),
                chipBg = Color.parseColor("#2D3238"),
                textPrimary = Color.parseColor("#E8EAED"),
                textMuted = Color.parseColor("#9AA0A6"),
                blue = Color.parseColor("#8AB4F8"),
                green = Color.parseColor("#81C995"),
                amber = Color.parseColor("#FDD663"),
                red = Color.parseColor("#F28B82"),
            )
        } else {
            Palette(
                isDark = false,
                cardBg = Color.argb(alpha, 0xFF, 0xFF, 0xFF),
                cardBorder = Color.parseColor("#80DADCE0"),
                chipBg = Color.parseColor("#F1F3F4"),
                textPrimary = Color.parseColor("#1F1F1F"),
                textMuted = Color.parseColor("#5F6368"),
                blue = Color.parseColor("#1A73E8"),
                green = Color.parseColor("#1E8E3E"),
                amber = Color.parseColor("#EA8600"),
                red = Color.parseColor("#D93025"),
            )
        }
    }

    private fun dp(value: Int): Int =
        TypedValue.applyDimension(
            TypedValue.COMPLEX_UNIT_DIP,
            value.toFloat(),
            resources.displayMetrics,
        ).toInt()
}

private class RpmThinBarView(context: Context) : View(context) {
    private var rpm = 0f
    private var trackColor = Color.parseColor("#E8EAED")
    private var fillColor = Color.parseColor("#1A73E8")
    private val paint = Paint(Paint.ANTI_ALIAS_FLAG)
    private val rect = RectF()

    fun update(
        rpm: Float,
        isDark: Boolean,
        greenColor: Int,
        amberColor: Int,
        redColor: Int,
        blueColor: Int,
    ) {
        this.rpm = rpm
        trackColor = if (isDark) Color.parseColor("#333840") else Color.parseColor("#E0E3E7")
        fillColor = when {
            rpm >= R56CanDecoder.SHIFT_RPM_RED_FLASH -> redColor
            rpm >= R56CanDecoder.SHIFT_RPM_YELLOW -> amberColor
            rpm >= R56CanDecoder.SHIFT_RPM_GREEN -> greenColor
            else -> blueColor
        }
        invalidate()
    }

    override fun onDraw(canvas: Canvas) {
        super.onDraw(canvas)
        val r = height * 0.5f
        rect.set(0f, 0f, width.toFloat(), height.toFloat())
        paint.color = trackColor
        canvas.drawRoundRect(rect, r, r, paint)

        val frac = (rpm / R56CanDecoder.MAX_RPM.toFloat()).coerceIn(0f, 1f)
        if (frac > 0.01f) {
            rect.set(0f, 0f, width * frac, height.toFloat())
            paint.color = fillColor
            canvas.drawRoundRect(rect, r, r, paint)
        }
    }
}
