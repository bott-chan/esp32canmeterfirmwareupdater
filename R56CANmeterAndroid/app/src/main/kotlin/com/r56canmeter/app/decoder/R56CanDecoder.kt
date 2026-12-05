package com.r56canmeter.app.decoder

import com.r56canmeter.app.protocol.R56CanFrame
import com.r56canmeter.app.protocol.R56UdpBatchPacket
import kotlin.math.abs
import kotlin.math.roundToInt
import kotlin.math.tan

/**
 * Kotlin port of `ESP32P4_CANmeterforR56CooperS/include/r56_can_decoder.h`
 * plus bus/sensor timeout diagnostics for Android alerts.
 */
class R56CanDecoder(startInSimMode: Boolean = false) {

    companion object {
        const val CAN_ID_TORQUE_CLUTCH = 0x0A8
        const val CAN_ID_TORQUE_RPM = 0x0AA
        const val CAN_ID_STEERING_ANGLE = 0x0C4
        const val CAN_ID_WHEEL_SPEEDS = 0x0CE
        const val CAN_ID_CAS_TERMINAL = 0x130
        const val CAN_ID_DSC_BRAKE = 0x19E
        const val CAN_ID_SPEED_ACCEL_G = 0x1A0
        const val CAN_ID_ENGINE_TEMP = 0x1D0
        const val CAN_ID_GEARBOX_AT = 0x1D2
        const val CAN_ID_REVERSE_STATUS = 0x3B0
        const val CAN_ID_BATTERY_STATUS = 0x3B4
        const val CAN_ID_OBD_RESP_DME = 0x7E8

        const val WARN_COOLANT_WARN_C = 110.0f
        const val WARN_COOLANT_CRIT_C = 115.0f
        const val WARN_OIL_WARN_C = 120.0f
        const val WARN_OIL_CRIT_C = 130.0f
        const val WARN_IAT_WARN_C = 55.0f
        const val WARN_BOOST_WARN_BAR = 1.15f
        const val WARN_BOOST_CRIT_BAR = 1.35f

        const val SHIFT_RPM_GREEN = 4000
        const val SHIFT_RPM_YELLOW = 5200
        const val SHIFT_RPM_RED_FLASH = 6000
        const val MAX_RPM = 7000

        const val N14_ALERT_HOLD_MS = 5000L
        const val UDP_LINK_TIMEOUT_MS = 2000L
        const val DME_TIMEOUT_MS = 2500L
        const val DSC_TIMEOUT_MS = 2500L
        const val OBD_TIMEOUT_MS = 5000L
    }

    private var rpm = 0f
    private var gearChar = 'N'
    private var gearNum = 0
    private var clutchPressed = false
    private var reverseEngaged = false
    private var engineTorqueNm = 0f
    private var boostBar = -0.65f
    private var mapKpa = 36f
    private var baroKpa = 101.3f
    private var ignTimingDeg = 12f

    private var throttlePct = 0f
    private var brakePct = 0f
    private var steeringDeg = 0f

    private var speedKmh = 0f
    private var wheelFlKmh = 0f
    private var wheelFrKmh = 0f
    private var wheelRlKmh = 0f
    private var wheelRrKmh = 0f
    private var latG = 0f
    private var lonG = 0f
    private var yawRateDps = 0f
    private var dscActive = false

    private var coolantC = 25f
    private var oilC = 25f
    private var iatC = 28f
    private var batteryV = 14.1f

    private var peakRpm = 0f
    private var peakBoostBar = -0.65f
    private var peakThrottlePct = 0f
    private var peakBrakePct = 0f
    private var peakCoolantC = 25f
    private var peakOilC = 25f
    private var peakSpeedKmh = 0f
    private var peakLatG = 0f
    private var peakLonG = 0f
    private var peakRailMpa = 5.2f

    private var totalRxFrames = 0L
    private var rxPacketsTotal = 0L
    private var rxFps = 0f
    private var fpsWindowStartMs = 0L
    private var fpsPacketCount = 0

    private var lastRxMs = 0L
    private var udpEverConnected = false
    private var canConnected = false
    private var simMode = startInSimMode
    private var hasDirectOilTemp = false
    private var prevSpeedKmh = 0f
    private var prevSpeedMs = 0L

    private var railPressMpa = 5.2f
    private var targetRailMpa = 5.2f
    private var hpfpHealthPct = 100f
    private var stftPct = 0.8f
    private var ltftPct = 1.2f
    private var fuelTrimSumPct = 2.0f
    private var targetBoostBar = -0.65f
    private var boostDevBar = 0f
    private var wheelSpreadKmh = 0.2f
    private var knockRetardDeg = 0f
    private var thermostatState = ThermostatState.NOMINAL
    private var n14AlertCode = N14AlertCode.NONE
    private var n14ConfirmedMask = 0
    private var n14HealthScore = 100
    private val alertCondSinceMs = LongArray(9)

    private var hasDirectRailP = false
    private var hasDirectTrims = false
    private var hasDirectBatteryObd = false
    private var batteryInvalid3B4Count = 0
    private var lastDmeMs = 0L
    private var lastDscMs = 0L
    private var lastObdMs = 0L

    private var freezeFrame: FreezeFrameSnapshot? = null

    private var idleActive = false
    private var idleRpmJitter = 0f
    private var idleMapKpa = 36f
    private var idleTrimAvgPct = 0f
    private var loadTrimAvgPct = 0f
    private var vacLeakDeltaPct = 0f
    private var idleTrimSamples = 0
    private var loadTrimSamples = 0
    private var pcvDiagState = PcvDiagState.WAIT_OBD
    private var pcvCandState = PcvDiagState.WAIT_OBD
    private var pcvCandSinceMs = 0L
    private val idleWinMinRpm = IntArray(16) { 0xFFFF }
    private val idleWinMaxRpm = IntArray(16) { 0 }
    private var idleWinIdx = 0
    private var idleWinBucketMs = 0L
    private var lastPcvTrimSampleMs = 0L

    private var activeSensorErrors: Set<SensorError> = emptySet()

    @Synchronized
    fun setSimMode(enabled: Boolean) {
        if (simMode == enabled) return
        simMode = enabled
        if (enabled) {
            // Reset bus timeout timers when entering demo/sim mode
            lastDmeMs = 0L
            lastDscMs = 0L
            lastObdMs = 0L
            udpEverConnected = false
            batteryInvalid3B4Count = 0
            activeSensorErrors = emptySet()
        } else {
            resetForLiveListen()
        }
    }

    @Synchronized
    fun resetForLiveListen() {
        simMode = false
        canConnected = false
        udpEverConnected = false
        lastRxMs = 0L
        lastDmeMs = 0L
        lastDscMs = 0L
        lastObdMs = 0L
        fpsWindowStartMs = 0L
        fpsPacketCount = 0
        rxFps = 0f
        batteryInvalid3B4Count = 0
        hasDirectBatteryObd = false
        hasDirectRailP = false
        hasDirectTrims = false
        hasDirectOilTemp = false
        activeSensorErrors = emptySet()
        for (i in alertCondSinceMs.indices) alertCondSinceMs[i] = 0L
    }

    @Synchronized
    fun resetPeaks() {
        peakRpm = rpm
        peakBoostBar = boostBar
        peakThrottlePct = throttlePct
        peakBrakePct = brakePct
        peakCoolantC = coolantC
        peakOilC = oilC
        peakSpeedKmh = speedKmh
        peakLatG = abs(latG)
        peakLonG = abs(lonG)
        peakRailMpa = railPressMpa
        freezeFrame = null
        n14AlertCode = N14AlertCode.NONE
        n14ConfirmedMask = 0
        n14HealthScore = 100
        for (i in alertCondSinceMs.indices) alertCondSinceMs[i] = 0L

        idleRpmJitter = 0f
        idleTrimAvgPct = 0f
        loadTrimAvgPct = 0f
        vacLeakDeltaPct = 0f
        idleTrimSamples = 0
        loadTrimSamples = 0
        pcvCandState = pcvDiagState
        pcvCandSinceMs = 0L
        for (i in 0 until 16) {
            idleWinMinRpm[i] = 0xFFFF
            idleWinMaxRpm[i] = 0
        }
    }

    @Synchronized
    fun decodeBatch(packet: R56UdpBatchPacket, nowMs: Long) {
        rxPacketsTotal++
        udpEverConnected = true
        updateRxFps(nowMs)
        for (frame in packet.frames) {
            decodeFrameInternal(frame.canId, frame.dlc, frame.data, nowMs)
        }
        evaluateSensorErrors(nowMs)
    }

    @Synchronized
    fun decodeFrame(canId: Int, dlc: Int, data: ByteArray, nowMs: Long) {
        decodeFrameInternal(canId, dlc, data, nowMs)
        evaluateSensorErrors(nowMs)
    }

    @Synchronized
    fun tick(nowMs: Long): R56MeterState {
        if (fpsWindowStartMs > 0L && nowMs - fpsWindowStartMs >= 1000L) {
            val elapsedMs = (nowMs - fpsWindowStartMs).coerceAtLeast(1L)
            rxFps = fpsPacketCount * 1000f / elapsedMs
            fpsWindowStartMs = nowMs
            fpsPacketCount = 0
        }
        if (lastRxMs > 0L && nowMs - lastRxMs > UDP_LINK_TIMEOUT_MS) {
            canConnected = false
            rxFps = 0f
        }
        evaluateN14EngineGuard(nowMs)
        evaluateSensorErrors(nowMs)
        return snapshot(nowMs)
    }

    private fun updateRxFps(nowMs: Long) {
        if (fpsWindowStartMs == 0L) {
            fpsWindowStartMs = nowMs
            fpsPacketCount = 1
        } else {
            fpsPacketCount++
            val elapsed = nowMs - fpsWindowStartMs
            if (elapsed >= 500L) {
                rxFps = fpsPacketCount * 1000f / elapsed.coerceAtLeast(1L)
                fpsWindowStartMs = nowMs
                fpsPacketCount = 0
            }
        }
    }

    private fun decodeFrameInternal(canId: Int, dlc: Int, data: ByteArray, nowMs: Long) {
        totalRxFrames++
        lastRxMs = nowMs
        canConnected = true

        when (canId) {
            CAN_ID_TORQUE_CLUTCH -> {
                lastDmeMs = nowMs
                if (dlc >= 6 && data.size >= 6) {
                    val rawTrq = (((data[2].toInt() and 0xFF) shl 8) or (data[1].toInt() and 0xFF)).toShort()
                    engineTorqueNm = (rawTrq.toInt() shr 4) * 0.5f
                    clutchPressed = (data[5].toInt() and 0x01) != 0
                    update6mtGear()
                }
            }

            CAN_ID_TORQUE_RPM -> {
                lastDmeMs = nowMs
                if (dlc >= 6 && data.size >= 6) {
                    val rawRpm = ((data[5].toInt() and 0xFF) shl 8) or (data[4].toInt() and 0xFF)
                    rpm = rawRpm * 0.25f
                    throttlePct = ((data[3].toInt() and 0xFF) / 254.0f * 100.0f).coerceAtMost(100.0f)
                    update6mtGear()
                }
            }

            CAN_ID_STEERING_ANGLE -> {
                if (dlc >= 2 && data.size >= 2) {
                    val rawSteer = (((data[1].toInt() and 0xFF) shl 8) or (data[0].toInt() and 0xFF)).toShort()
                    steeringDeg = rawSteer * 0.04395f
                }
            }

            CAN_ID_WHEEL_SPEEDS -> {
                lastDscMs = nowMs
                if (dlc >= 8 && data.size >= 8) {
                    val rawFl = ((data[1].toInt() and 0xFF) shl 8) or (data[0].toInt() and 0xFF)
                    val rawFr = ((data[3].toInt() and 0xFF) shl 8) or (data[2].toInt() and 0xFF)
                    val rawRl = ((data[5].toInt() and 0xFF) shl 8) or (data[4].toInt() and 0xFF)
                    val rawRr = ((data[7].toInt() and 0xFF) shl 8) or (data[6].toInt() and 0xFF)
                    wheelFlKmh = rawFl * 0.0625f
                    wheelFrKmh = rawFr * 0.0625f
                    wheelRlKmh = rawRl * 0.0625f
                    wheelRrKmh = rawRr * 0.0625f

                    if (!simMode) {
                        val vLeftMps = ((wheelFlKmh + wheelRlKmh) * 0.5f) / 3.6f
                        val vRightMps = ((wheelFrKmh + wheelRrKmh) * 0.5f) / 3.6f
                        val vAvgMps = (vLeftMps + vRightMps) * 0.5f
                        if (vAvgMps < 0.4f) {
                            latG = 0f
                            yawRateDps = 0f
                        } else {
                            val yawWheelRadS = (vRightMps - vLeftMps) / 1.459f
                            val latGWheel = (vAvgMps * yawWheelRadS) / 9.80665f
                            val roadWheelRad = (steeringDeg / 14.1f) * 0.01745329f
                            val latGSteer = (vAvgMps * vAvgMps * tan(roadWheelRad) / 2.467f) / 9.80665f
                            val latGEst = (if (abs(steeringDeg) > 0.5f) {
                                latGSteer * 0.65f + latGWheel * 0.35f
                            } else {
                                latGWheel
                            }).coerceIn(-1.8f, 1.8f)
                            latG = latG * 0.70f + latGEst * 0.30f
                            yawRateDps = yawWheelRadS * 57.29578f
                        }
                    }
                }
            }

            CAN_ID_DSC_BRAKE -> {
                lastDscMs = nowMs
                if (dlc >= 7 && data.size >= 7) {
                    dscActive = (data[0].toInt() and 0x04) != 0
                    val b6 = data[6].toInt() and 0xFF
                    val rawBrk = if (b6 > 1) (b6 - 1).toFloat() else 0f
                    brakePct = (rawBrk / 90.0f * 100.0f).coerceAtMost(100.0f)
                }
            }

            CAN_ID_SPEED_ACCEL_G -> {
                lastDscMs = nowMs
                if (dlc >= 7 && data.size >= 7) {
                    val rawSpd = ((data[1].toInt() and 0x0F) shl 8) or (data[0].toInt() and 0xFF)
                    val spdKmh = (rawSpd * 0.1f).coerceIn(0f, 300f)
                    val d2 = data[2].toInt() and 0xFF
                    val d3 = data[3].toInt() and 0xFF
                    val isSimFrame = simMode || (
                        data[4].toInt() == 0 &&
                            data[5].toInt() == 0 &&
                            data[6].toInt() == 0 &&
                            (dlc < 8 || data.size < 8 || data[7].toInt() == 0) &&
                            d2 in 40..216 &&
                            d3 in 40..216
                        )

                    if (isSimFrame) {
                        lonG = (d2 - 128) * 0.02f
                        latG = (d3 - 128) * 0.02f
                        val rawYaw = (((data[6].toInt() and 0xFF) shl 8) or (data[5].toInt() and 0xFF)).toShort()
                        yawRateDps = rawYaw * 0.05f
                    } else {
                        if (spdKmh < 1.0f) {
                            lonG = 0f
                            latG = 0f
                            yawRateDps = 0f
                        } else if (prevSpeedMs > 0L && nowMs > prevSpeedMs) {
                            val dtMs = nowMs - prevSpeedMs
                            if (dtMs in 8..500) {
                                val dvMps = (spdKmh - prevSpeedKmh) / 3.6f
                                val dtS = dtMs * 0.001f
                                val instG = (dvMps / dtS) / 9.80665f
                                if (instG in -1.8f..1.8f) {
                                    lonG = lonG * 0.75f + instG * 0.25f
                                }
                                if (abs(lonG) < 0.015f) lonG = 0f
                            }
                            if (wheelFlKmh < 0.5f && wheelFrKmh < 0.5f) {
                                val vMps = spdKmh / 3.6f
                                val roadWheelRad = (steeringDeg / 14.1f) * 0.01745329f
                                val latGSteer = (vMps * vMps * tan(roadWheelRad) / 2.467f / 9.80665f)
                                    .coerceIn(-1.8f, 1.8f)
                                latG = latG * 0.75f + latGSteer * 0.25f
                            }
                        }
                        prevSpeedKmh = spdKmh
                        prevSpeedMs = nowMs
                    }
                    speedKmh = spdKmh
                    update6mtGear()
                }
            }

            CAN_ID_ENGINE_TEMP -> {
                lastDmeMs = nowMs
                if (dlc >= 2 && data.size >= 2) {
                    coolantC = (data[0].toInt() and 0xFF) - 48.0f
                    val d1 = data[1].toInt() and 0xFF
                    if (d1 != 0xFF && d1 > 0) {
                        oilC = d1 - 48.0f
                        hasDirectOilTemp = true
                    } else if (!hasDirectOilTemp) {
                        val loadHeat = if (rpm > 3500f) (rpm - 3500f) * 0.003f else 0f
                        val boostHeat = if (boostBar > 0f) boostBar * 4.5f else 0f
                        val targetOil = coolantC + 5.0f + loadHeat + boostHeat
                        oilC = if (oilC <= 25.5f) coolantC else oilC * 0.88f + targetOil * 0.12f
                    }
                }
            }

            CAN_ID_REVERSE_STATUS -> {
                if (dlc >= 1 && data.isNotEmpty()) {
                    reverseEngaged = (data[0].toInt() and 0xFF) == 0xFE
                    update6mtGear()
                }
            }

            CAN_ID_BATTERY_STATUS -> {
                if (dlc >= 2 && data.size >= 2) {
                    val b0 = data[0].toInt() and 0xFF
                    val b1 = data[1].toInt() and 0xFF
                    if (b0 == 0xFF && b1 == 0xFF) {
                        if (batteryInvalid3B4Count < 100) batteryInvalid3B4Count++
                    } else {
                        val raw10 = ((b1 and 0x03) shl 8) or b0
                        val v10 = raw10 / 68.0f
                        if (v10 in 8.0f..18.0f) {
                            batteryV = v10
                            batteryInvalid3B4Count = 0
                        } else {
                            val raw12 = ((b1 and 0x0F) shl 8) or b0
                            val v12 = raw12 / 68.0f
                            if (v12 in 8.0f..18.0f) {
                                batteryV = v12
                                batteryInvalid3B4Count = 0
                            }
                        }
                    }
                }
            }

            CAN_ID_OBD_RESP_DME -> {
                lastObdMs = nowMs
                if (dlc >= 4 && data.size >= 4 && (data[1].toInt() and 0xFF) == 0x41) {
                    val pid = data[2].toInt() and 0xFF
                    val a = data[3].toInt() and 0xFF
                    val b = if (dlc >= 5 && data.size >= 5) data[4].toInt() and 0xFF else 0

                    when (pid) {
                        0x06 -> {
                            stftPct = (a - 128) * (100.0f / 128.0f)
                            hasDirectTrims = true
                        }
                        0x07 -> {
                            ltftPct = (a - 128) * (100.0f / 128.0f)
                            hasDirectTrims = true
                        }
                        0x0B -> {
                            mapKpa = a.toFloat()
                            boostBar = (mapKpa - baroKpa) * 0.01f
                        }
                        0x0F -> {
                            iatC = a - 40.0f
                        }
                        0x0E -> {
                            ignTimingDeg = (a * 0.5f) - 64.0f
                        }
                        0x33 -> {
                            if (a in 70..115) baroKpa = a.toFloat()
                        }
                        0x5C -> {
                            if (a != 0xFF && a > 0) {
                                oilC = a - 40.0f
                                hasDirectOilTemp = true
                            }
                        }
                        0x0C -> {
                            if (dlc >= 5 && data.size >= 5) {
                                rpm = ((a shl 8) or b) * 0.25f
                                update6mtGear()
                            }
                        }
                        0x42 -> {
                            if (dlc >= 5 && data.size >= 5) {
                                val vEcu = ((a shl 8) or b) / 1000.0f
                                if (vEcu in 8.0f..18.0f) {
                                    batteryV = vEcu
                                    hasDirectBatteryObd = true
                                }
                            }
                        }
                        0x23 -> {
                            if (dlc >= 5 && data.size >= 5) {
                                val railMpa = ((a shl 8) or b) * 0.01f
                                if (railMpa in 0.1f..25.0f) {
                                    railPressMpa = railMpa
                                    hasDirectRailP = true
                                }
                            }
                        }
                    }
                }
            }
        }

        evaluateN14EngineGuard(nowMs)
        updatePeaks()
    }

    private fun update6mtGear() {
        if (reverseEngaged) {
            gearChar = 'R'
            gearNum = 7
            return
        }
        if (clutchPressed || speedKmh < 3.0f || rpm < 500.0f) {
            gearChar = 'N'
            gearNum = 0
            return
        }
        val ratio = rpm / speedKmh
        when {
            ratio > 155.0f || ratio < 16.0f -> { gearChar = 'N'; gearNum = 0 }
            ratio >= 88.0f -> { gearChar = '1'; gearNum = 1 }
            ratio >= 56.0f -> { gearChar = '2'; gearNum = 2 }
            ratio >= 40.0f -> { gearChar = '3'; gearNum = 3 }
            ratio >= 31.8f -> { gearChar = '4'; gearNum = 4 }
            ratio >= 26.2f -> { gearChar = '5'; gearNum = 5 }
            else -> { gearChar = '6'; gearNum = 6 }
        }
    }

    private fun updatePeaks() {
        if (rpm > peakRpm) peakRpm = rpm
        if (boostBar > peakBoostBar) peakBoostBar = boostBar
        if (throttlePct > peakThrottlePct) peakThrottlePct = throttlePct
        if (brakePct > peakBrakePct) peakBrakePct = brakePct
        if (coolantC > peakCoolantC) peakCoolantC = coolantC
        if (oilC > peakOilC) peakOilC = oilC
        if (speedKmh > peakSpeedKmh) peakSpeedKmh = speedKmh
        if (abs(latG) > peakLatG) peakLatG = abs(latG)
        if (abs(lonG) > peakLonG) peakLonG = abs(lonG)
        if (railPressMpa > peakRailMpa) peakRailMpa = railPressMpa
    }

    private fun evaluateN14EngineGuard(nowMs: Long) {
        val engineRunning = rpm >= 450.0f
        targetRailMpa = if (engineRunning) {
            val rpmNorm = ((rpm - 750.0f) / 5750.0f).coerceIn(0f, 1f)
            val loadNorm = ((boostBar + 0.65f) / 1.95f).coerceIn(0f, 1f)
            5.0f + rpmNorm * 4.4f + loadNorm * 2.8f
        } else {
            0.45f
        }
        if (!hasDirectRailP && !simMode) {
            railPressMpa = targetRailMpa
        }

        hpfpHealthPct = if (!engineRunning) {
            100.0f
        } else if (targetRailMpa > 1.0f) {
            (railPressMpa / targetRailMpa * 100.0f).coerceIn(0f, 105f)
        } else {
            100.0f
        }

        fuelTrimSumPct = stftPct + ltftPct

        targetBoostBar = if (throttlePct > 45.0f && rpm > 2100.0f && !clutchPressed) {
            val thrFactor = (throttlePct - 45.0f) / 55.0f
            val spoolFactor = ((rpm - 2100.0f) / 1100.0f).coerceAtMost(1.0f)
            -0.20f + thrFactor * spoolFactor * 1.38f
        } else {
            -0.65f + (throttlePct / 45.0f) * 0.45f
        }
        boostDevBar = boostBar - targetBoostBar

        if (abs(steeringDeg) < 12.0f && speedKmh > 15.0f && brakePct < 5.0f && throttlePct < 75.0f) {
            val wMin = minOf(wheelFlKmh, wheelFrKmh, wheelRlKmh, wheelRrKmh)
            val wMax = maxOf(wheelFlKmh, wheelFrKmh, wheelRlKmh, wheelRrKmh)
            wheelSpreadKmh = wheelSpreadKmh * 0.85f + (wMax - wMin) * 0.15f
        } else if (speedKmh < 5.0f) {
            wheelSpreadKmh = 0f
        }

        knockRetardDeg = if (boostBar > 0.25f && rpm > 2800.0f) {
            val expectedMinIgn = 5.0f + (rpm - 2800.0f) * 0.0018f - boostBar * 2.2f
            (expectedMinIgn - ignTimingDeg).coerceAtLeast(0f)
        } else {
            0f
        }

        thermostatState = when {
            coolantC >= 113.0f -> ThermostatState.OVERHEAT
            coolantC < 74.0f && oilC > 80.0f -> ThermostatState.STUCK_OPEN
            coolantC < 75.0f -> ThermostatState.WARMUP
            else -> ThermostatState.NOMINAL
        }

        val isIdle = rpm in 300.0f..1850.0f && speedKmh < 3.0f && throttlePct < 3.0f
        if (isIdle) {
            val rpmU = rpm.roundToInt()
            if (!idleActive) {
                for (i in 0 until 16) {
                    idleWinMinRpm[i] = 0xFFFF
                    idleWinMaxRpm[i] = 0
                }
                idleWinIdx = 0
                idleWinBucketMs = nowMs
                idleWinMinRpm[0] = rpmU
                idleWinMaxRpm[0] = rpmU
                idleActive = true
            } else {
                if (nowMs - idleWinBucketMs >= 150L) {
                    idleWinIdx = (idleWinIdx + 1) and 0x0F
                    idleWinMinRpm[idleWinIdx] = rpmU
                    idleWinMaxRpm[idleWinIdx] = rpmU
                    idleWinBucketMs = nowMs
                } else {
                    if (rpmU < idleWinMinRpm[idleWinIdx]) idleWinMinRpm[idleWinIdx] = rpmU
                    if (rpmU > idleWinMaxRpm[idleWinIdx]) idleWinMaxRpm[idleWinIdx] = rpmU
                }
            }
            var gMin = 0xFFFF
            var gMax = 0
            for (i in 0 until 16) {
                if (idleWinMaxRpm[i] > 0) {
                    if (idleWinMinRpm[i] < gMin) gMin = idleWinMinRpm[i]
                    if (idleWinMaxRpm[i] > gMax) gMax = idleWinMaxRpm[i]
                }
            }
            idleRpmJitter = if (gMax >= gMin) (gMax - gMin).toFloat() else 0f
        } else {
            idleActive = false
        }

        if ((hasDirectTrims || simMode) && (nowMs - lastPcvTrimSampleMs >= 250L)) {
            lastPcvTrimSampleMs = nowMs
            if (isIdle) {
                if (idleTrimSamples == 0) {
                    idleTrimAvgPct = fuelTrimSumPct
                    idleMapKpa = mapKpa
                } else {
                    idleTrimAvgPct = idleTrimAvgPct * 0.88f + fuelTrimSumPct * 0.12f
                    idleMapKpa = idleMapKpa * 0.85f + mapKpa * 0.15f
                }
                if (idleTrimSamples < 60000) idleTrimSamples++
            } else if (rpm >= 1500f && (throttlePct >= 10f || speedKmh >= 15f || boostBar >= -0.25f)) {
                loadTrimAvgPct = if (loadTrimSamples == 0) {
                    fuelTrimSumPct
                } else {
                    loadTrimAvgPct * 0.88f + fuelTrimSumPct * 0.12f
                }
                if (loadTrimSamples < 60000) loadTrimSamples++
            }
        }

        vacLeakDeltaPct = if (idleTrimSamples > 0 && loadTrimSamples > 0) {
            idleTrimAvgPct - loadTrimAvgPct
        } else {
            0f
        }

        if (!hasDirectTrims && !simMode) {
            pcvDiagState = PcvDiagState.WAIT_OBD
            pcvCandState = PcvDiagState.WAIT_OBD
            pcvCandSinceMs = 0L
        } else {
            val trimRef = if (idleActive) {
                fuelTrimSumPct
            } else if (idleTrimSamples > 0) {
                idleTrimAvgPct
            } else {
                fuelTrimSumPct
            }
            val highVacDelta = idleTrimSamples > 0 && loadTrimSamples > 0 && vacLeakDeltaPct >= 6.0f
            val hunting = idleRpmJitter >= 75.0f
            val weakVac = idleMapKpa >= 44.0f && idleTrimSamples > 0
            val rawPcv = when {
                trimRef >= 13.0f || (trimRef >= 8.5f && (highVacDelta || hunting || weakVac)) -> PcvDiagState.VAC_LEAK_SUSPECT
                trimRef >= 6.0f || highVacDelta || (idleActive && hunting) || weakVac -> PcvDiagState.WATCH
                else -> PcvDiagState.SEALED_OK
            }
            if (pcvDiagState == PcvDiagState.WAIT_OBD) {
                pcvDiagState = PcvDiagState.SEALED_OK
            }
            if (rawPcv == pcvDiagState) {
                pcvCandState = rawPcv
                pcvCandSinceMs = 0L
            } else {
                if (rawPcv != pcvCandState || pcvCandSinceMs == 0L) {
                    pcvCandState = rawPcv
                    pcvCandSinceMs = if (nowMs != 0L) nowMs else 1L
                }
                val holdMs = if (rawPcv.ordinal >= PcvDiagState.WATCH.ordinal) N14_ALERT_HOLD_MS else 1500L
                if (nowMs - pcvCandSinceMs >= holdMs) {
                    pcvDiagState = rawPcv
                    pcvCandSinceMs = 0L
                }
            }
        }

        val rawCond = BooleanArray(9)
        rawCond[N14AlertCode.CRITICAL_TEMP.code] =
            coolantC >= WARN_COOLANT_CRIT_C || oilC >= WARN_OIL_CRIT_C || boostBar >= WARN_BOOST_CRIT_BAR
        rawCond[N14AlertCode.HPFP_DROP.code] =
            engineRunning && (railPressMpa < targetRailMpa * 0.78f || railPressMpa < 3.8f)
        rawCond[N14AlertCode.KNOCK_RETARD.code] = knockRetardDeg >= 3.0f
        rawCond[N14AlertCode.FUEL_TRIM.code] = abs(fuelTrimSumPct) >= 12.0f
        rawCond[N14AlertCode.BOOST_LEAK.code] =
            throttlePct > 65.0f && rpm > 2800.0f && !clutchPressed && boostDevBar <= -0.38f
        rawCond[N14AlertCode.THERMOSTAT.code] =
            thermostatState == ThermostatState.STUCK_OPEN || thermostatState == ThermostatState.OVERHEAT
        rawCond[N14AlertCode.IAT_HEATSOAK.code] = iatC >= 56.0f
        rawCond[N14AlertCode.ALT_WHEEL.code] =
            (rpm > 700.0f && (batteryV < 13.1f || batteryV > 15.1f)) || wheelSpreadKmh >= 2.2f

        var confirmedMask = 0
        for (code in 1..8) {
            if (rawCond[code]) {
                if (alertCondSinceMs[code] == 0L) {
                    alertCondSinceMs[code] = if (nowMs != 0L) nowMs else 1L
                }
                if (nowMs - alertCondSinceMs[code] >= N14_ALERT_HOLD_MS) {
                    confirmedMask = confirmedMask or (1 shl code)
                }
            } else {
                alertCondSinceMs[code] = 0L
            }
        }

        var score = 100
        var alert = N14AlertCode.NONE

        if ((confirmedMask and (1 shl N14AlertCode.CRITICAL_TEMP.code)) != 0) {
            alert = N14AlertCode.CRITICAL_TEMP
            score -= 45
        }
        if ((confirmedMask and (1 shl N14AlertCode.HPFP_DROP.code)) != 0) {
            if (alert == N14AlertCode.NONE) alert = N14AlertCode.HPFP_DROP
            score -= ((100.0f - hpfpHealthPct) * 1.4f).toInt()
        }
        if ((confirmedMask and (1 shl N14AlertCode.KNOCK_RETARD.code)) != 0) {
            if (alert == N14AlertCode.NONE) alert = N14AlertCode.KNOCK_RETARD
            score -= (knockRetardDeg * 5.0f).toInt()
        }
        if ((confirmedMask and (1 shl N14AlertCode.FUEL_TRIM.code)) != 0) {
            if (alert == N14AlertCode.NONE) alert = N14AlertCode.FUEL_TRIM
            score -= (abs(fuelTrimSumPct) * 1.2f).toInt()
        }
        if ((confirmedMask and (1 shl N14AlertCode.BOOST_LEAK.code)) != 0) {
            if (alert == N14AlertCode.NONE) alert = N14AlertCode.BOOST_LEAK
            score -= 18
        }
        if ((confirmedMask and (1 shl N14AlertCode.THERMOSTAT.code)) != 0) {
            if (alert == N14AlertCode.NONE) alert = N14AlertCode.THERMOSTAT
            score -= 22
        }
        if ((confirmedMask and (1 shl N14AlertCode.IAT_HEATSOAK.code)) != 0) {
            if (alert == N14AlertCode.NONE) alert = N14AlertCode.IAT_HEATSOAK
            score -= ((iatC - 50.0f) * 2.0f).toInt()
        }
        if ((confirmedMask and (1 shl N14AlertCode.ALT_WHEEL.code)) != 0) {
            if (alert == N14AlertCode.NONE) alert = N14AlertCode.ALT_WHEEL
            score -= 15
        }

        n14ConfirmedMask = confirmedMask
        n14HealthScore = score.coerceIn(10, 100)
        n14AlertCode = alert

        val existingFf = freezeFrame
        if (alert != N14AlertCode.NONE && (existingFf == null || alert.code < existingFf.alertCode.code)) {
            freezeFrame = FreezeFrameSnapshot(
                alertCode = alert,
                rpm = rpm,
                boostBar = boostBar,
                railMpa = railPressMpa,
                trimPct = fuelTrimSumPct,
                ignDeg = ignTimingDeg,
                coolantC = coolantC,
                oilC = oilC,
                timestampMs = nowMs,
            )
        }
    }

    private fun evaluateSensorErrors(nowMs: Long) {
        val errors = LinkedHashSet<SensorError>()
        if (udpEverConnected && lastRxMs > 0L && nowMs - lastRxMs > UDP_LINK_TIMEOUT_MS) {
            errors.add(SensorError.UDP_LINK_LOST)
        }
        if (lastDmeMs > 0L && nowMs - lastDmeMs > DME_TIMEOUT_MS) {
            errors.add(SensorError.DME_TIMEOUT)
        }
        if (lastDscMs > 0L && nowMs - lastDscMs > DSC_TIMEOUT_MS) {
            errors.add(SensorError.DSC_TIMEOUT)
        }
        if (lastObdMs > 0L && nowMs - lastObdMs > OBD_TIMEOUT_MS) {
            errors.add(SensorError.OBD_TIMEOUT)
        }
        if (batteryInvalid3B4Count >= 3 && !hasDirectBatteryObd) {
            errors.add(SensorError.BATTERY_SENSOR_INVALID)
        }
        activeSensorErrors = errors
    }

    private fun snapshot(nowMs: Long): R56MeterState = R56MeterState(
        rpm = rpm,
        gearChar = gearChar,
        gearNum = gearNum,
        clutchPressed = clutchPressed,
        reverseEngaged = reverseEngaged,
        engineTorqueNm = engineTorqueNm,
        boostBar = boostBar,
        mapKpa = mapKpa,
        baroKpa = baroKpa,
        ignTimingDeg = ignTimingDeg,
        throttlePct = throttlePct,
        brakePct = brakePct,
        steeringDeg = steeringDeg,
        speedKmh = speedKmh,
        wheelFlKmh = wheelFlKmh,
        wheelFrKmh = wheelFrKmh,
        wheelRlKmh = wheelRlKmh,
        wheelRrKmh = wheelRrKmh,
        latG = latG,
        lonG = lonG,
        yawRateDps = yawRateDps,
        dscActive = dscActive,
        coolantC = coolantC,
        oilC = oilC,
        iatC = iatC,
        batteryV = batteryV,
        peakRpm = peakRpm,
        peakBoostBar = peakBoostBar,
        peakThrottlePct = peakThrottlePct,
        peakBrakePct = peakBrakePct,
        peakCoolantC = peakCoolantC,
        peakOilC = peakOilC,
        peakSpeedKmh = peakSpeedKmh,
        peakLatG = peakLatG,
        peakLonG = peakLonG,
        peakRailMpa = peakRailMpa,
        totalRxFrames = totalRxFrames,
        rxPacketsTotal = rxPacketsTotal,
        rxFps = rxFps,
        canConnected = canConnected,
        simMode = simMode,
        hasDirectOilTemp = hasDirectOilTemp,
        hasDirectRailP = hasDirectRailP,
        hasDirectTrims = hasDirectTrims,
        dmeOnline = lastDmeMs > 0L && (nowMs - lastDmeMs <= DME_TIMEOUT_MS),
        dscOnline = lastDscMs > 0L && (nowMs - lastDscMs <= DSC_TIMEOUT_MS),
        obdOnline = lastObdMs > 0L && (nowMs - lastObdMs <= OBD_TIMEOUT_MS),
        railPressMpa = railPressMpa,
        targetRailMpa = targetRailMpa,
        hpfpHealthPct = hpfpHealthPct,
        stftPct = stftPct,
        ltftPct = ltftPct,
        fuelTrimSumPct = fuelTrimSumPct,
        targetBoostBar = targetBoostBar,
        boostDevBar = boostDevBar,
        wheelSpreadKmh = wheelSpreadKmh,
        knockRetardDeg = knockRetardDeg,
        thermostatState = thermostatState,
        n14AlertCode = n14AlertCode,
        n14ConfirmedMask = n14ConfirmedMask,
        n14HealthScore = n14HealthScore,
        freezeFrame = freezeFrame,
        idleActive = idleActive,
        idleRpmJitter = idleRpmJitter,
        idleMapKpa = idleMapKpa,
        idleTrimAvgPct = idleTrimAvgPct,
        loadTrimAvgPct = loadTrimAvgPct,
        vacLeakDeltaPct = vacLeakDeltaPct,
        pcvDiagState = pcvDiagState,
        activeSensorErrors = activeSensorErrors,
    )
}
