package com.r56canmeter.app.decoder

enum class AlertSeverity {
    WARNING,
    CRITICAL,
}

enum class SensorError(
    val id: String,
    val title: String,
    val message: String,
    val spokenText: String,
    val severity: AlertSeverity,
) {
    UDP_LINK_LOST(
        id = "SENSOR_UDP_LOST",
        title = "UDP 通信途絶",
        message = "ATOMS3 Lite からの UDP 受信が 2 秒以上停止しています",
        spokenText = "警告、通信が途絶えました",
        severity = AlertSeverity.WARNING,
    ),
    DME_TIMEOUT(
        id = "SENSOR_DME_TIMEOUT",
        title = "DME CAN タイムアウト",
        message = "エンジン ECU (0x0A8/0x0AA/0x1D0) フレームが受信できていません",
        spokenText = "警告、エンジンECU信号がタイムアウトしました",
        severity = AlertSeverity.CRITICAL,
    ),
    DSC_TIMEOUT(
        id = "SENSOR_DSC_TIMEOUT",
        title = "DSC / ABS CAN タイムアウト",
        message = "DSC・車輪速センサー (0x0CE/0x19E/0x1A0) が途絶しています",
        spokenText = "警告、DSCセンサー信号が途絶えました",
        severity = AlertSeverity.WARNING,
    ),
    OBD_TIMEOUT(
        id = "SENSOR_OBD_TIMEOUT",
        title = "OBD-II 応答タイムアウト",
        message = "DME OBD-II PID (0x7E8) の応答が 5 秒以上ありません",
        spokenText = "注意、OBD診断応答が途絶えました",
        severity = AlertSeverity.WARNING,
    ),
    BATTERY_SENSOR_INVALID(
        id = "SENSOR_BATT_INVALID",
        title = "電圧センサー異常 (0x3B4)",
        message = "0x3B4 が無効値 (0xFFFF) を返し、OBD 0x42 の代替値もありません",
        spokenText = "注意、バッテリー電圧センサーの値が無効です",
        severity = AlertSeverity.WARNING,
    ),
}

enum class N14AlertCode(
    val code: Int,
    val title: String,
    val message: String,
    val spokenText: String,
    val severity: AlertSeverity,
) {
    NONE(
        code = 0,
        title = "正常",
        message = "異常なし",
        spokenText = "",
        severity = AlertSeverity.WARNING,
    ),
    HPFP_DROP(
        code = 1,
        title = "HPFP 燃圧低下",
        message = "高圧燃料ポンプの燃圧が目標比78%未満または3.8MPa未満です",
        spokenText = "警告、高圧燃料ポンプの燃圧が低下しています",
        severity = AlertSeverity.CRITICAL,
    ),
    KNOCK_RETARD(
        code = 2,
        title = "ノック遅角検知",
        message = "過給中に点火時期が大きく遅角しています (3°以上)",
        spokenText = "警告、過給中のノッキング遅角を検知しました",
        severity = AlertSeverity.CRITICAL,
    ),
    THERMOSTAT(
        code = 3,
        title = "サーモスタット異常",
        message = "電子制御サーモ開弁固着 (<74°C) またはオーバーヒート傾向 (>=113°C)",
        spokenText = "警告、サーモスタットまたは冷却水温の異常を検知しました",
        severity = AlertSeverity.WARNING,
    ),
    IAT_HEATSOAK(
        code = 4,
        title = "IC ヒートソーク",
        message = "吸気温度が 56°C 以上に上昇しています",
        spokenText = "注意、インタークーラーの吸気温度が上昇しています",
        severity = AlertSeverity.WARNING,
    ),
    CRITICAL_TEMP(
        code = 5,
        title = "危険温度 / 過過給",
        message = "水温>=115°C、油温>=130°C、またはブースト>=1.35bar に達しました",
        spokenText = "緊急警告、エンジン温度または過給圧が危険領域です",
        severity = AlertSeverity.CRITICAL,
    ),
    FUEL_TRIM(
        code = 6,
        title = "燃料トリム異常 (Pre-CEL)",
        message = "STFT+LTFT が ±12% 以上ドリフト (2次エア吸込み / PCV / O2 疑い)",
        spokenText = "注意、燃料トリム異常を検知しました",
        severity = AlertSeverity.WARNING,
    ),
    BOOST_LEAK(
        code = 7,
        title = "ブーストリーク疑い",
        message = "高負荷時に実ブーストが目標より 0.38 bar 以上不足 (DV膜破れ等)",
        spokenText = "注意、ブースト圧の漏れが疑われます",
        severity = AlertSeverity.WARNING,
    ),
    ALT_WHEEL(
        code = 8,
        title = "発電 / 車輪速異常",
        message = "オルタ電圧異常 (<13.1V / >15.1V) または 4輪車輪速差 >= 2.2 km/h",
        spokenText = "注意、発電電圧または車輪速センサーの異常を検知しました",
        severity = AlertSeverity.WARNING,
    );

    companion object {
        fun fromCode(code: Int): N14AlertCode =
            entries.firstOrNull { it.code == code } ?: NONE
    }
}

data class FreezeFrameSnapshot(
    val alertCode: N14AlertCode,
    val rpm: Float,
    val boostBar: Float,
    val railMpa: Float,
    val trimPct: Float,
    val ignDeg: Float,
    val coolantC: Float,
    val oilC: Float,
    val timestampMs: Long,
)

enum class ThermostatState(val label: String) {
    WARMUP("WARMUP"),
    NOMINAL("NOMINAL"),
    STUCK_OPEN("STUCK OPEN"),
    OVERHEAT("OVERHEAT"),
}

enum class PcvDiagState(val label: String) {
    WAIT_OBD("WAIT OBD"),
    SEALED_OK("SEALED OK"),
    WATCH("WATCH"),
    VAC_LEAK_SUSPECT("VAC LEAK"),
}

data class R56MeterState(
    // 1. Powertrain & 6MT Gear
    val rpm: Float = 0f,
    val gearChar: Char = 'N',
    val gearNum: Int = 0,
    val clutchPressed: Boolean = false,
    val reverseEngaged: Boolean = false,
    val engineTorqueNm: Float = 0f,
    val boostBar: Float = -0.65f,
    val mapKpa: Float = 36f,
    val baroKpa: Float = 101.3f,
    val ignTimingDeg: Float = 12f,

    // 2. Driver Inputs
    val throttlePct: Float = 0f,
    val brakePct: Float = 0f,
    val steeringDeg: Float = 0f,

    // 3. Chassis & 4-Wheel Speeds
    val speedKmh: Float = 0f,
    val wheelFlKmh: Float = 0f,
    val wheelFrKmh: Float = 0f,
    val wheelRlKmh: Float = 0f,
    val wheelRrKmh: Float = 0f,
    val latG: Float = 0f,
    val lonG: Float = 0f,
    val yawRateDps: Float = 0f,
    val dscActive: Boolean = false,

    // 4. Temperatures & Electrical
    val coolantC: Float = 25f,
    val oilC: Float = 25f,
    val iatC: Float = 28f,
    val batteryV: Float = 14.1f,

    // 5. Peak Hold Values
    val peakRpm: Float = 0f,
    val peakBoostBar: Float = -0.65f,
    val peakThrottlePct: Float = 0f,
    val peakBrakePct: Float = 0f,
    val peakCoolantC: Float = 25f,
    val peakOilC: Float = 25f,
    val peakSpeedKmh: Float = 0f,
    val peakLatG: Float = 0f,
    val peakLonG: Float = 0f,
    val peakRailMpa: Float = 5.2f,

    // 6. Bus & Connection Status
    val totalRxFrames: Long = 0L,
    val rxPacketsTotal: Long = 0L,
    val rxFps: Float = 0f,
    val canConnected: Boolean = false,
    val simMode: Boolean = false,
    val hasDirectOilTemp: Boolean = false,
    val hasDirectRailP: Boolean = false,
    val hasDirectTrims: Boolean = false,
    val dmeOnline: Boolean = false,
    val dscOnline: Boolean = false,
    val obdOnline: Boolean = false,

    // 7. N14B16A Predictive Engine Guard
    val railPressMpa: Float = 5.2f,
    val targetRailMpa: Float = 5.2f,
    val hpfpHealthPct: Float = 100f,
    val stftPct: Float = 0.8f,
    val ltftPct: Float = 1.2f,
    val fuelTrimSumPct: Float = 2.0f,
    val targetBoostBar: Float = -0.65f,
    val boostDevBar: Float = 0f,
    val wheelSpreadKmh: Float = 0f,
    val knockRetardDeg: Float = 0f,
    val thermostatState: ThermostatState = ThermostatState.NOMINAL,
    val n14AlertCode: N14AlertCode = N14AlertCode.NONE,
    val n14ConfirmedMask: Int = 0,
    val n14HealthScore: Int = 100,
    val freezeFrame: FreezeFrameSnapshot? = null,

    // 8. PCV / Vacuum Leak Monitor
    val idleActive: Boolean = false,
    val idleRpmJitter: Float = 0f,
    val idleMapKpa: Float = 36f,
    val idleTrimAvgPct: Float = 0f,
    val loadTrimAvgPct: Float = 0f,
    val vacLeakDeltaPct: Float = 0f,
    val pcvDiagState: PcvDiagState = PcvDiagState.WAIT_OBD,

    // 9. Sensor / Bus Errors
    val activeSensorErrors: Set<SensorError> = emptySet(),
)
