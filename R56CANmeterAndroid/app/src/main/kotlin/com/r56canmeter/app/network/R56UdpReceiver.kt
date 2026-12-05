package com.r56canmeter.app.network

import android.content.Context
import android.net.ConnectivityManager
import android.net.Network
import android.net.NetworkCapabilities
import android.net.wifi.WifiManager
import android.os.SystemClock
import com.r56canmeter.app.decoder.R56CanDecoder
import com.r56canmeter.app.protocol.R56CanFrame
import com.r56canmeter.app.protocol.R56UdpBatchPacket
import com.r56canmeter.app.protocol.R56UdpPacket
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.delay
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import java.net.DatagramPacket
import java.net.DatagramSocket
import java.net.Inet4Address
import java.net.InetAddress
import java.net.InetSocketAddress
import java.net.SocketTimeoutException
import kotlin.math.roundToInt
import kotlin.math.sin

enum class DemoFaultType(val label: String) {
    NONE("正常走行"),
    HPFP_DROP("HPFP 燃圧低下"),
    KNOCK_RETARD("ノック遅角 + IC熱ダレ"),
    OVERHEAT("オーバーヒート (118°C)"),
    SENSOR_TIMEOUT("センサー/DME 途絶"),
}

data class R56LinkDiagnostics(
    val localWifiIp: String? = null,
    val bridgeAckSource: String? = null,
    val bridgeCanActive: Boolean = false,
    val bridgeBenchMode: Boolean = false,
    val lastAckMs: Long = 0L,
    val helloSentCount: Long = 0L,
    val lastSendError: String? = null,
) {
    fun isAckAlive(nowMs: Long): Boolean = lastAckMs > 0L && (nowMs - lastAckMs) <= 3500L
}

/**
 * Listens for 50Hz UDP CAN batch packets on port 5235 (Option A: P4 + Android simultaneous display),
 * sends 1Hz unicast subscribe heartbeats (`R5H`) prioritizing P4 SoftAP relay (`192.168.4.1`)
 * and ATOMS3 Lite (`192.168.4.50`), and provides an indoor Demo & Fault-Injection simulator.
 */
class R56UdpReceiver(
    private val context: Context,
    private val decoder: R56CanDecoder,
    private val preferredNetworkProvider: () -> Network? = { null },
) {
    private var rxJob: Job? = null
    private var simJob: Job? = null

    @Volatile
    var lastError: String? = null
        private set

    @Volatile
    var linkDiag: R56LinkDiagnostics = R56LinkDiagnostics()
        private set

    private data class WifiNetInfo(
        val network: Network?,
        val handle: Long,
        val ipv4: String?,
    )

    fun startUdp(scope: CoroutineScope) {
        stopAll()
        decoder.resetForLiveListen()
        lastError = null
        linkDiag = R56LinkDiagnostics()

        rxJob = scope.launch(Dispatchers.IO) {
            val wifiManager =
                context.applicationContext.getSystemService(Context.WIFI_SERVICE) as? WifiManager
            val multicastLock = wifiManager?.createMulticastLock("R56CanUdpLock")?.apply {
                setReferenceCounted(false)
                acquire()
            }
            val cm = context.getSystemService(Context.CONNECTIVITY_SERVICE) as? ConnectivityManager

            var socket: DatagramSocket? = null
            var boundNetHandle = -1L
            var boundWifiIp: String? = null
            var processBoundToR56 = false
            var allowProcessBind = true
            var consecutiveEpermCount = 0

            try {
                val buf = ByteArray(512)
                val packet = DatagramPacket(buf, buf.size)
                var lastNetCheckMs = 0L
                var lastHelloMs = 0L
                var lastP4AckMs = 0L

                while (isActive) {
                    val nowMs = SystemClock.elapsedRealtime()
                    val preferredNet = preferredNetworkProvider()
                    if (socket == null || preferredNet != null || nowMs - lastNetCheckMs >= 1000L) {
                        lastNetCheckMs = nowMs
                        val wifiInfo = resolveActiveWifiNetwork(cm, preferredNet)
                        val isR56Subnet = wifiInfo.ipv4?.startsWith("192.168.4.") == true || preferredNet != null
                        linkDiag = linkDiag.copy(localWifiIp = wifiInfo.ipv4)

                        if (cm != null) {
                            if (allowProcessBind && isR56Subnet && wifiInfo.network != null && !processBoundToR56) {
                                try {
                                    cm.bindProcessToNetwork(wifiInfo.network)
                                    processBoundToR56 = true
                                } catch (_: Throwable) {
                                }
                            } else if ((!isR56Subnet || !allowProcessBind) && processBoundToR56) {
                                try {
                                    cm.bindProcessToNetwork(null)
                                } catch (_: Throwable) {
                                }
                                processBoundToR56 = false
                            }
                        }

                        val wifiChanged = wifiInfo.handle != boundNetHandle || wifiInfo.ipv4 != boundWifiIp
                        if (socket == null || wifiChanged) {
                            try {
                                socket?.close()
                            } catch (_: Throwable) {
                            }
                            socket = openAndBindSocket(wifiInfo.network)
                            boundNetHandle = wifiInfo.handle
                            boundWifiIp = wifiInfo.ipv4
                            lastHelloMs = 0L
                            consecutiveEpermCount = 0
                        }
                    }

                    val activeSocket = socket
                    if (nowMs - lastHelloMs >= 1000L) {
                        lastHelloMs = nowMs
                        val alsoAtoms3 = (lastP4AckMs == 0L || nowMs - lastP4AckMs > 1500L)
                        sendSubscribeHellos(
                            socket = activeSocket,
                            sendAtoms3Fallback = alsoAtoms3,
                        )
                        val err = linkDiag.lastSendError
                        if (err != null && err.contains("EPERM", ignoreCase = true)) {
                            consecutiveEpermCount++
                            if (consecutiveEpermCount >= 2 && processBoundToR56 && allowProcessBind) {
                                allowProcessBind = false
                                if (cm != null) {
                                    try {
                                        cm.bindProcessToNetwork(null)
                                    } catch (_: Throwable) {
                                    }
                                }
                                processBoundToR56 = false
                                try {
                                    socket.close()
                                } catch (_: Throwable) {
                                }
                                socket = openAndBindSocket(resolveActiveWifiNetwork(cm, preferredNetworkProvider()).network)
                            }
                        } else if (err == null) {
                            consecutiveEpermCount = 0
                        }
                    }

                    try {
                        activeSocket.receive(packet)
                        val rxNow = SystemClock.elapsedRealtime()
                        val ack = R56UdpPacket.parseAck(packet.data, packet.length)
                        if (ack != null) {
                            if (ack.sourceId == R56UdpPacket.SRC_P4_RELAY) {
                                lastP4AckMs = rxNow
                            }
                            linkDiag = linkDiag.copy(
                                bridgeAckSource = ack.sourceLabel,
                                bridgeCanActive = ack.canActive,
                                bridgeBenchMode = ack.benchMode,
                                lastAckMs = rxNow,
                                lastSendError = null,
                            )
                            lastError = null
                        } else {
                            val parsed = R56UdpPacket.parse(packet.data, packet.length)
                            if (parsed != null) {
                                decoder.decodeBatch(parsed, rxNow)
                                lastError = null
                            }
                        }
                    } catch (_: SocketTimeoutException) {
                        // Normal 250ms poll interval
                    }
                }
            } catch (t: Throwable) {
                lastError = t.message ?: "UDP socket error"
            } finally {
                if (processBoundToR56 && cm != null) {
                    try {
                        cm.bindProcessToNetwork(null)
                    } catch (_: Throwable) {
                    }
                }
                try {
                    socket?.close()
                } catch (_: Throwable) {
                }
                try {
                    if (multicastLock?.isHeld == true) multicastLock.release()
                } catch (_: Throwable) {
                }
            }
        }
    }

    fun startDemo(scope: CoroutineScope, faultProvider: () -> DemoFaultType) {
        stopAll()
        decoder.setSimMode(true)
        lastError = null

        simJob = scope.launch(Dispatchers.Default) {
            val startMs = SystemClock.elapsedRealtime()
            var faultEnteredMs = 0L
            var prevFault = DemoFaultType.NONE

            while (isActive) {
                val nowMs = SystemClock.elapsedRealtime()
                val fault = faultProvider()
                if (fault != prevFault) {
                    prevFault = fault
                    faultEnteredMs = nowMs
                }

                val t = (nowMs - startMs) * 0.001f
                val phase = (sin(t * 0.9f) + 1.0f) * 0.5f

                if (fault == DemoFaultType.SENSOR_TIMEOUT && nowMs - faultEnteredMs > 1000L) {
                    delay(100)
                    continue
                }

                val rpm = when (fault) {
                    DemoFaultType.HPFP_DROP -> 4800f + phase * 1400f
                    DemoFaultType.KNOCK_RETARD -> 4500f + phase * 1600f
                    else -> 1600f + phase * 4600f
                }
                val throttle = when (fault) {
                    DemoFaultType.HPFP_DROP, DemoFaultType.KNOCK_RETARD -> 88f
                    else -> 20f + phase * 75f
                }
                val speedKmh = rpm / 46.0f
                val boostBar = when (fault) {
                    DemoFaultType.HPFP_DROP, DemoFaultType.KNOCK_RETARD -> 1.05f
                    else -> -0.35f + phase * 1.45f
                }
                val mapKpa = (101.3f + boostBar * 100f).coerceIn(30f, 245f)
                val coolantC = if (fault == DemoFaultType.OVERHEAT) 118f else 94f + phase * 6f
                val oilC = if (fault == DemoFaultType.OVERHEAT) 132f else 102f + phase * 8f
                val iatC = if (fault == DemoFaultType.KNOCK_RETARD) 64f else 34f + phase * 10f
                val ignDeg = if (fault == DemoFaultType.KNOCK_RETARD) -3.5f else 11.0f - boostBar * 3.0f
                val railMpa = if (fault == DemoFaultType.HPFP_DROP) 4.4f else (5.5f + phase * 6.0f)

                val rawRpm = (rpm * 4f).roundToInt()
                val rawThr = ((throttle / 100f) * 254f).roundToInt().coerceIn(0, 254)
                val f0aa = byteArrayOf(
                    0x50, 0x00, 0x00, rawThr.toByte(),
                    (rawRpm and 0xFF).toByte(), ((rawRpm shr 8) and 0xFF).toByte(), 0x00, 0x00,
                )

                val rawSpd = (speedKmh * 10f).roundToInt()
                val f1a0 = byteArrayOf(
                    (rawSpd and 0xFF).toByte(), ((rawSpd shr 8) and 0x0F).toByte(),
                    136.toByte(), 128.toByte(), 0x00, 0x00, 0x00, 0x00,
                )

                val f1d0 = byteArrayOf(
                    (coolantC.roundToInt() + 48).toByte(),
                    (oilC.roundToInt() + 48).toByte(),
                    0x80.toByte(), 0x00, 0x00, 0x00, 0x00, 0x00,
                )

                val rawWheel = (speedKmh * 16f).roundToInt()
                val wLo = (rawWheel and 0xFF).toByte()
                val wHi = ((rawWheel shr 8) and 0xFF).toByte()
                val f0ce = byteArrayOf(wLo, wHi, wLo, wHi, wLo, wHi, wLo, wHi)

                val rawRail = (railMpa * 100f).roundToInt()
                val f7e8Rail = byteArrayOf(
                    0x04, 0x41, 0x23,
                    ((rawRail shr 8) and 0xFF).toByte(), (rawRail and 0xFF).toByte(),
                    0x00, 0x00, 0x00,
                )
                val f7e8Map = byteArrayOf(
                    0x03, 0x41, 0x0B, mapKpa.roundToInt().toByte(), 0x00, 0x00, 0x00, 0x00,
                )
                val f7e8Iat = byteArrayOf(
                    0x03, 0x41, 0x0F, (iatC.roundToInt() + 40).toByte(), 0x00, 0x00, 0x00, 0x00,
                )
                val rawIgn = ((ignDeg + 64f) * 2f).roundToInt().coerceIn(0, 255)
                val f7e8Ign = byteArrayOf(
                    0x03, 0x41, 0x0E, rawIgn.toByte(), 0x00, 0x00, 0x00, 0x00,
                )
                val f7e8Batt = byteArrayOf(
                    0x04, 0x41, 0x42, 0x37, 0x14, 0x00, 0x00, 0x00,
                )

                val batch = R56UdpBatchPacket(
                    version = R56UdpPacket.VERSION_V2,
                    frames = listOf(
                        R56CanFrame(R56CanDecoder.CAN_ID_TORQUE_RPM, 8, 0, f0aa),
                        R56CanFrame(R56CanDecoder.CAN_ID_SPEED_ACCEL_G, 8, 0, f1a0),
                        R56CanFrame(R56CanDecoder.CAN_ID_ENGINE_TEMP, 8, 0, f1d0),
                        R56CanFrame(R56CanDecoder.CAN_ID_WHEEL_SPEEDS, 8, 0, f0ce),
                        R56CanFrame(R56CanDecoder.CAN_ID_OBD_RESP_DME, 8, 0, f7e8Rail),
                        R56CanFrame(R56CanDecoder.CAN_ID_OBD_RESP_DME, 8, 0, f7e8Map),
                        R56CanFrame(R56CanDecoder.CAN_ID_OBD_RESP_DME, 8, 0, f7e8Iat),
                        R56CanFrame(R56CanDecoder.CAN_ID_OBD_RESP_DME, 8, 0, f7e8Ign),
                        R56CanFrame(R56CanDecoder.CAN_ID_OBD_RESP_DME, 8, 0, f7e8Batt),
                    ),
                )
                decoder.decodeBatch(batch, nowMs)
                delay(20L)
            }
        }
    }

    fun stopAll() {
        rxJob?.cancel()
        rxJob = null
        simJob?.cancel()
        simJob = null
    }

    private fun openAndBindSocket(wifiNetwork: Network?): DatagramSocket {
        val sock = DatagramSocket(null).apply {
            reuseAddress = true
            broadcast = true
            soTimeout = 250
        }
        if (wifiNetwork != null) {
            try {
                wifiNetwork.bindSocket(sock)
            } catch (_: Throwable) {
            }
        }
        sock.bind(InetSocketAddress(R56UdpPacket.UDP_PORT))
        return sock
    }

    private fun sendSubscribeHellos(socket: DatagramSocket, sendAtoms3Fallback: Boolean) {
        val hello = R56UdpPacket.HELLO_BYTES
        val errP4 = sendDatagramWithResult(socket, hello, R56UdpPacket.P4_AP_IP)
        var errOther: String? = null
        if (sendAtoms3Fallback) {
            errOther = sendDatagramWithResult(socket, hello, R56UdpPacket.ATOMS3_IP)
            sendDatagramWithResult(socket, hello, R56UdpPacket.SUBNET_BCAST_IP)
        }
        linkDiag = linkDiag.copy(
            helloSentCount = linkDiag.helloSentCount + 1L,
            lastSendError = errP4 ?: errOther,
        )
    }

    private fun sendDatagramWithResult(socket: DatagramSocket, payload: ByteArray, host: String): String? {
        return try {
            val addr = InetAddress.getByName(host)
            socket.send(DatagramPacket(payload, payload.size, addr, R56UdpPacket.UDP_PORT))
            null
        } catch (t: Throwable) {
            "${host}: ${t.message ?: t.javaClass.simpleName}"
        }
    }

    private fun resolveActiveWifiNetwork(cm: ConnectivityManager?, preferredNet: Network?): WifiNetInfo {
        if (preferredNet != null && cm != null) {
            return try {
                val ipv4 = cm.getLinkProperties(preferredNet)
                    ?.linkAddresses
                    ?.firstOrNull { it.address is Inet4Address }
                    ?.address
                    ?.hostAddress
                WifiNetInfo(preferredNet, preferredNet.networkHandle, ipv4)
            } catch (_: Throwable) {
                WifiNetInfo(preferredNet, preferredNet.networkHandle, null)
            }
        }
        return findWifiNetwork(cm)
    }

    @Suppress("DEPRECATION")
    private fun findWifiNetwork(cm: ConnectivityManager?): WifiNetInfo {
        if (cm == null) return WifiNetInfo(null, -1L, null)
        return try {
            val candidates = cm.allNetworks.mapNotNull { net ->
                val caps = cm.getNetworkCapabilities(net)
                if (caps != null && caps.hasTransport(NetworkCapabilities.TRANSPORT_WIFI)) {
                    val ipv4 = cm.getLinkProperties(net)
                        ?.linkAddresses
                        ?.firstOrNull { it.address is Inet4Address }
                        ?.address
                        ?.hostAddress
                    WifiNetInfo(net, net.networkHandle, ipv4)
                } else {
                    null
                }
            }
            candidates.firstOrNull { it.ipv4?.startsWith("192.168.4.") == true }
                ?: candidates.firstOrNull()
                ?: WifiNetInfo(null, -1L, null)
        } catch (_: Throwable) {
            WifiNetInfo(null, -1L, null)
        }
    }
}
