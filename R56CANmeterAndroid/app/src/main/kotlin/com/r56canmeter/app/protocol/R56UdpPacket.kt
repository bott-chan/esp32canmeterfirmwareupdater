package com.r56canmeter.app.protocol

/**
 * UDP binary bridge protocol shared with ATOMS3 Lite & ESP32-P4 (`r56_espnow_protocol.h`).
 */
data class R56CanFrame(
    val canId: Int,
    val dlc: Int,
    val reserved: Int,
    val data: ByteArray,
) {
    val isKeepalive: Boolean get() = (reserved and 0x80) != 0

    override fun equals(other: Any?): Boolean {
        if (this === other) return true
        if (other !is R56CanFrame) return false
        return canId == other.canId &&
            dlc == other.dlc &&
            reserved == other.reserved &&
            data.contentEquals(other.data)
    }

    override fun hashCode(): Int {
        var result = canId
        result = 31 * result + dlc
        result = 31 * result + reserved
        result = 31 * result + data.contentHashCode()
        return result
    }
}

data class R56UdpBatchPacket(
    val version: Int,
    val frames: List<R56CanFrame>,
)

data class R56BridgeAck(
    val sourceId: Int,
    val canActive: Boolean,
    val benchMode: Boolean,
) {
    val sourceLabel: String
        get() = when (sourceId) {
            R56UdpPacket.SRC_ATOMS3 -> "ATOMS3"
            R56UdpPacket.SRC_P4_RELAY -> "P4 RELAY"
            else -> "BRIDGE"
        }
}

object R56UdpPacket {
    const val WIFI_AP_SSID = "R56_CAN_P4"
    const val WIFI_AP_PASS = "r56coopers"
    const val P4_AP_IP = "192.168.4.1"
    const val ATOMS3_IP = "192.168.4.50"
    const val SUBNET_BCAST_IP = "192.168.4.255"
    const val UDP_PORT = 5235
    const val MAGIC = 0x5235
    const val VERSION_V1 = 0x01
    const val VERSION_V2 = 0x02
    const val MAX_BATCH_ITEMS = 12
    private const val V1_PACKET_SIZE = 16
    private const val V2_HEADER_SIZE = 4
    private const val V2_ITEM_SIZE = 12

    const val CTRL_MAGIC_0 = 0x52
    const val CTRL_MAGIC_1 = 0x35
    const val CTRL_HELLO = 0x48
    const val CTRL_ACK = 0x41
    const val CTRL_VER = 0x01
    const val SRC_ATOMS3 = 0x01
    const val SRC_P4_RELAY = 0x02

    val HELLO_BYTES: ByteArray = byteArrayOf(
        CTRL_MAGIC_0.toByte(),
        CTRL_MAGIC_1.toByte(),
        CTRL_HELLO.toByte(),
        CTRL_VER.toByte(),
    )

    fun parseAck(bytes: ByteArray, length: Int = bytes.size): R56BridgeAck? {
        if (length < 6 || length > bytes.size) return null
        if ((bytes[0].toInt() and 0xFF) != CTRL_MAGIC_0) return null
        if ((bytes[1].toInt() and 0xFF) != CTRL_MAGIC_1) return null
        if ((bytes[2].toInt() and 0xFF) != CTRL_ACK) return null
        if ((bytes[3].toInt() and 0xFF) != CTRL_VER) return null

        val sourceId = bytes[4].toInt() and 0xFF
        val flags = bytes[5].toInt() and 0xFF
        return R56BridgeAck(
            sourceId = sourceId,
            canActive = (flags and 0x01) != 0,
            benchMode = (flags and 0x02) != 0,
        )
    }

    fun parse(bytes: ByteArray, length: Int = bytes.size): R56UdpBatchPacket? {
        if (length < V2_HEADER_SIZE || length > bytes.size) return null

        val magic = (bytes[0].toInt() and 0xFF) or ((bytes[1].toInt() and 0xFF) shl 8)
        if (magic != MAGIC) return null

        val version = bytes[2].toInt() and 0xFF
        return when (version) {
            VERSION_V2 -> {
                val count = bytes[3].toInt() and 0xFF
                if (count !in 1..MAX_BATCH_ITEMS) return null
                val requiredBytes = V2_HEADER_SIZE + count * V2_ITEM_SIZE
                if (length < requiredBytes) return null

                val frames = ArrayList<R56CanFrame>(count)
                var offset = V2_HEADER_SIZE
                for (i in 0 until count) {
                    val canId = (bytes[offset].toInt() and 0xFF) or
                        ((bytes[offset + 1].toInt() and 0xFF) shl 8)
                    val dlc = (bytes[offset + 2].toInt() and 0xFF).coerceIn(0, 8)
                    val reserved = bytes[offset + 3].toInt() and 0xFF
                    val data = bytes.copyOfRange(offset + 4, offset + 12)
                    frames.add(R56CanFrame(canId = canId, dlc = dlc, reserved = reserved, data = data))
                    offset += V2_ITEM_SIZE
                }
                R56UdpBatchPacket(version = VERSION_V2, frames = frames)
            }

            VERSION_V1 -> {
                if (length < V1_PACKET_SIZE) return null
                val dlc = (bytes[3].toInt() and 0xFF).coerceIn(0, 8)
                val canId = (bytes[4].toInt() and 0xFF) or
                    ((bytes[5].toInt() and 0xFF) shl 8) or
                    ((bytes[6].toInt() and 0xFF) shl 16) or
                    ((bytes[7].toInt() and 0xFF) shl 24)
                val data = bytes.copyOfRange(8, 16)
                R56UdpBatchPacket(
                    version = VERSION_V1,
                    frames = listOf(R56CanFrame(canId = canId, dlc = dlc, reserved = 0, data = data)),
                )
            }

            else -> null
        }
    }
}
