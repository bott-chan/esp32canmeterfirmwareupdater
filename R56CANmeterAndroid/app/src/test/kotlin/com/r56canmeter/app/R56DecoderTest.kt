package com.r56canmeter.app

import com.r56canmeter.app.decoder.N14AlertCode
import com.r56canmeter.app.decoder.R56CanDecoder
import com.r56canmeter.app.decoder.SensorError
import com.r56canmeter.app.network.PeerWifiState
import com.r56canmeter.app.protocol.R56UdpPacket
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import java.nio.ByteBuffer
import java.nio.ByteOrder

class R56DecoderTest {

    @Test
    fun parseValidV2BatchPacket() {
        val buf = ByteBuffer.allocate(4 + 12 * 2).order(ByteOrder.LITTLE_ENDIAN)
        buf.putShort(R56UdpPacket.MAGIC.toShort())
        buf.put(R56UdpPacket.VERSION_V2.toByte())
        buf.put(2.toByte())

        // Item 1: 0x0AA
        buf.putShort(0x0AA.toShort())
        buf.put(8.toByte())
        buf.put(0.toByte())
        buf.put(byteArrayOf(0x50, 0x00, 0x00, 0x7F, 0x80.toByte(), 0x3E, 0x00, 0x00))

        // Item 2: 0x1D0
        buf.putShort(0x1D0.toShort())
        buf.put(8.toByte())
        buf.put(0x80.toByte())
        buf.put(byteArrayOf((95 + 48).toByte(), (102 + 48).toByte(), 0, 0, 0, 0, 0, 0))

        val parsed = R56UdpPacket.parse(buf.array())
        assertNotNull(parsed)
        assertEquals(R56UdpPacket.VERSION_V2, parsed!!.version)
        assertEquals(2, parsed.frames.size)
        assertEquals(0x0AA, parsed.frames[0].canId)
        assertEquals(0x1D0, parsed.frames[1].canId)
        assertTrue(parsed.frames[1].isKeepalive)
    }

    @Test
    fun parseValidV1PacketAndRejectBadPackets() {
        val v1 = ByteBuffer.allocate(16).order(ByteOrder.LITTLE_ENDIAN)
        v1.putShort(R56UdpPacket.MAGIC.toShort())
        v1.put(R56UdpPacket.VERSION_V1.toByte())
        v1.put(8.toByte())
        v1.putInt(0x1A0)
        v1.put(byteArrayOf(0xE8.toByte(), 0x03, 128.toByte(), 128.toByte(), 0, 0, 0, 0))

        val parsedV1 = R56UdpPacket.parse(v1.array())
        assertNotNull(parsedV1)
        assertEquals(1, parsedV1!!.frames.size)
        assertEquals(0x1A0, parsedV1.frames[0].canId)

        // Bad magic
        val badMagic = byteArrayOf(0x00, 0x00, 0x02, 0x01, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)
        assertNull(R56UdpPacket.parse(badMagic))

        // Truncated v2
        val truncated = byteArrayOf(0x35, 0x52, 0x02, 0x02, 0xAA.toByte(), 0x00)
        assertNull(R56UdpPacket.parse(truncated))
    }

    @Test
    fun decodeCoreFramesAndObdPids() {
        val decoder = R56CanDecoder(startInSimMode = false)
        val t = 1000L

        // 0x0AA: RPM = 4000 (raw 16000 = 0x3E80), Throttle = 50% (127/254)
        decoder.decodeFrame(
            0x0AA,
            8,
            byteArrayOf(0, 0, 0, 127, 0x80.toByte(), 0x3E, 0, 0),
            t,
        )
        // 0x1A0: Speed = 100.0 km/h (raw 1000 = 0x03E8)
        decoder.decodeFrame(
            0x1A0,
            8,
            byteArrayOf(0xE8.toByte(), 0x03, 128.toByte(), 128.toByte(), 0, 0, 0, 0),
            t,
        )
        // 0x1D0: Coolant = 96C, Oil = 105C
        decoder.decodeFrame(
            0x1D0,
            8,
            byteArrayOf((96 + 48).toByte(), (105 + 48).toByte(), 0, 0, 0, 0, 0, 0),
            t,
        )
        // 0x7E8 PID 0x0B MAP = 201 kPa (~+1.00 bar boost)
        decoder.decodeFrame(
            0x7E8,
            8,
            byteArrayOf(0x03, 0x41, 0x0B, 201.toByte(), 0, 0, 0, 0),
            t,
        )
        // 0x7E8 PID 0x23 HPFP Rail = 10.50 MPa (1050 = 0x041A)
        decoder.decodeFrame(
            0x7E8,
            8,
            byteArrayOf(0x04, 0x41, 0x23, 0x04, 0x1A, 0, 0, 0),
            t,
        )
        // 0x7E8 PID 0x06 STFT = +5.0% (~134), PID 0x07 LTFT = +5.0% (~134)
        decoder.decodeFrame(0x7E8, 8, byteArrayOf(0x03, 0x41, 0x06, 134.toByte(), 0, 0, 0, 0), t)
        decoder.decodeFrame(0x7E8, 8, byteArrayOf(0x03, 0x41, 0x07, 134.toByte(), 0, 0, 0, 0), t)
        // 0x7E8 PID 0x42 Battery = 14.200V (14200 = 0x3778)
        decoder.decodeFrame(0x7E8, 8, byteArrayOf(0x04, 0x41, 0x42, 0x37, 0x78, 0, 0, 0), t)

        val st = decoder.tick(t + 50L)
        assertEquals(4000f, st.rpm, 0.5f)
        assertEquals(50f, st.throttlePct, 0.5f)
        assertEquals(100f, st.speedKmh, 0.2f)
        assertEquals('3', st.gearChar) // ratio 4000 / 100 = 40.0 -> 3rd gear
        assertEquals(96f, st.coolantC, 0.1f)
        assertEquals(105f, st.oilC, 0.1f)
        assertEquals(0.997f, st.boostBar, 0.02f)
        assertEquals(10.50f, st.railPressMpa, 0.05f)
        assertEquals(14.20f, st.batteryV, 0.01f)
        assertTrue(st.fuelTrimSumPct > 8.0f)
    }

    @Test
    fun hpfpDropTripsAfter5SecondsAndCapturesFreezeFrame() {
        val decoder = R56CanDecoder(startInSimMode = false)
        val rpm4500 = byteArrayOf(0, 0, 0, 200.toByte(), 0x60, 0x46, 0, 0) // 4500 rpm
        val lowRail = byteArrayOf(0x04, 0x41, 0x23, 0x01, 0x90.toByte(), 0, 0, 0) // 4.00 MPa (target ~9.3 MPa)

        decoder.decodeFrame(0x0AA, 8, rpm4500, 1000L)
        decoder.decodeFrame(0x7E8, 8, lowRail, 1000L)

        val beforeHold = decoder.tick(5500L)
        assertEquals(N14AlertCode.NONE, beforeHold.n14AlertCode)

        decoder.decodeFrame(0x0AA, 8, rpm4500, 6100L)
        decoder.decodeFrame(0x7E8, 8, lowRail, 6100L)
        val afterHold = decoder.tick(6100L)
        assertEquals(N14AlertCode.HPFP_DROP, afterHold.n14AlertCode)
        assertNotNull(afterHold.freezeFrame)
        assertEquals(N14AlertCode.HPFP_DROP, afterHold.freezeFrame!!.alertCode)
    }

    @Test
    fun sensorTimeoutsAreDetected() {
        val decoder = R56CanDecoder(startInSimMode = false)
        val pkt = R56UdpPacket.parse(
            ByteBuffer.allocate(16).order(ByteOrder.LITTLE_ENDIAN).apply {
                putShort(R56UdpPacket.MAGIC.toShort())
                put(R56UdpPacket.VERSION_V2.toByte())
                put(1.toByte())
                putShort(0x0AA.toShort())
                put(8.toByte())
                put(0.toByte())
                put(byteArrayOf(0, 0, 0, 0, 0x80.toByte(), 0x0C, 0, 0))
            }.array(),
        )!!

        decoder.decodeBatch(pkt, 1000L)
        val okState = decoder.tick(1500L)
        assertTrue(okState.activeSensorErrors.isEmpty())

        val lostState = decoder.tick(4000L)
        assertTrue(lostState.activeSensorErrors.contains(SensorError.UDP_LINK_LOST))
        assertTrue(lostState.activeSensorErrors.contains(SensorError.DME_TIMEOUT))
    }

    @Test
    fun parseBridgeAckFrames() {
        val atoms3Ack = byteArrayOf(0x52, 0x35, 0x41, 0x01, 0x01, 0x03)
        val parsedA = R56UdpPacket.parseAck(atoms3Ack)
        assertNotNull(parsedA)
        assertEquals("ATOMS3", parsedA!!.sourceLabel)
        assertTrue(parsedA.canActive)
        assertTrue(parsedA.benchMode)

        val p4Ack = byteArrayOf(0x52, 0x35, 0x41, 0x01, 0x02, 0x00)
        val parsedP4 = R56UdpPacket.parseAck(p4Ack)
        assertNotNull(parsedP4)
        assertEquals("P4 RELAY", parsedP4!!.sourceLabel)
        assertEquals(false, parsedP4.canActive)
        assertEquals(false, parsedP4.benchMode)

        val notAck = byteArrayOf(0x35, 0x52, 0x02, 0x01, 0xAA.toByte(), 0x00)
        assertNull(R56UdpPacket.parseAck(notAck))
    }

    @Test
    fun wifiCredentialsAndPeerStateLabelsAreDefined() {
        assertEquals("R56_CAN_P4", R56UdpPacket.WIFI_AP_SSID)
        assertEquals("r56coopers", R56UdpPacket.WIFI_AP_PASS)
        assertEquals("4G維持接続", PeerWifiState.CONNECTED.label)
    }
}
