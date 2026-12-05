package com.r56canmeter.app

import com.r56canmeter.app.decoder.AlertSeverity
import com.r56canmeter.app.decoder.N14AlertCode
import com.r56canmeter.app.decoder.R56MeterState
import com.r56canmeter.app.decoder.SensorError
import com.r56canmeter.app.telemetry.OverlayAlertFormatter
import com.r56canmeter.app.telemetry.OverlayPositionClamper
import com.r56canmeter.app.telemetry.OverlaySizeMode
import com.r56canmeter.app.telemetry.OverlayThemeMode
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Test

class R56OverlayConfigTest {

    @Test
    fun themeAndSizeModesCycleCorrectly() {
        assertEquals(OverlayThemeMode.LIGHT, OverlayThemeMode.AUTO.next())
        assertEquals(OverlayThemeMode.DARK, OverlayThemeMode.LIGHT.next())
        assertEquals(OverlayThemeMode.AUTO, OverlayThemeMode.DARK.next())

        assertEquals(OverlaySizeMode.MINI, OverlaySizeMode.COMPACT.next())
        assertEquals(OverlaySizeMode.BADGE, OverlaySizeMode.MINI.next())
        assertEquals(OverlaySizeMode.COMPACT, OverlaySizeMode.BADGE.next())
    }

    @Test
    fun positionClamperKeepsOverlayInsideScreenAcrossRotations() {
        val (x1, y1) = OverlayPositionClamper.clamp(
            x = -100,
            y = 2500,
            viewWidth = 400,
            viewHeight = 200,
            screenWidth = 1080,
            screenHeight = 2400,
            marginPx = 12,
        )
        assertEquals(12, x1)
        assertEquals(2188, y1)

        // Rotate to landscape (2400 x 1080) with previous portrait bottom Y
        val (x2, y2) = OverlayPositionClamper.clamp(
            x = 2200,
            y = 2188,
            viewWidth = 400,
            viewHeight = 200,
            screenWidth = 2400,
            screenHeight = 1080,
            marginPx = 12,
        )
        assertEquals(1988, x2)
        assertEquals(868, y2)
    }

    @Test
    fun alertFormatterPrioritizesN14AndSensorErrors() {
        assertNull(OverlayAlertFormatter.formatBanner(R56MeterState()))

        val hpfpState = R56MeterState(n14AlertCode = N14AlertCode.HPFP_DROP)
        val hpfpBanner = OverlayAlertFormatter.formatBanner(hpfpState)
        assertNotNull(hpfpBanner)
        assertEquals(AlertSeverity.CRITICAL, hpfpBanner!!.severity)
        assertEquals("⚠ HPFP 燃圧低下", hpfpBanner.title)

        val sensorState = R56MeterState(
            n14AlertCode = N14AlertCode.NONE,
            activeSensorErrors = setOf(SensorError.DME_TIMEOUT),
        )
        val sensorBanner = OverlayAlertFormatter.formatBanner(sensorState)
        assertNotNull(sensorBanner)
        assertEquals(AlertSeverity.CRITICAL, sensorBanner!!.severity)
        assertEquals("⚠ DME CAN タイムアウト", sensorBanner.title)
    }
}
