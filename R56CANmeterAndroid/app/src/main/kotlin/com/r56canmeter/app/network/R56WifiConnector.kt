package com.r56canmeter.app.network

import android.content.Context
import android.net.ConnectivityManager
import android.net.LinkProperties
import android.net.Network
import android.net.NetworkCapabilities
import android.net.NetworkRequest
import android.net.wifi.WifiNetworkSpecifier
import android.os.Build
import com.r56canmeter.app.protocol.R56UdpPacket
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import java.net.Inet4Address

enum class PeerWifiState(val label: String) {
    IDLE("未接続"),
    CONNECTING("接続中..."),
    CONNECTED("4G維持接続"),
    UNAVAILABLE("接続失敗/キャンセル"),
}

/**
 * Connects to `R56_CAN_P4` as a local-only peer Wi-Fi network (`WifiNetworkSpecifier` without
 * `NET_CAPABILITY_INTERNET`) on Android 10+, keeping 4G/5G mobile data active for Google Maps
 * and other apps while routing R56 CAN Meter's traffic over the SoftAP.
 */
class R56WifiConnector(
    context: Context,
    private val onNetworkChanged: () -> Unit = {},
) {
    private val cm = context.applicationContext.getSystemService(Context.CONNECTIVITY_SERVICE) as? ConnectivityManager

    private val _state = MutableStateFlow(PeerWifiState.IDLE)
    val state: StateFlow<PeerWifiState> = _state.asStateFlow()

    @Volatile
    var activeNetwork: Network? = null
        private set

    @Volatile
    var activeIpv4: String? = null
        private set

    private var activeCallback: ConnectivityManager.NetworkCallback? = null

    @Synchronized
    fun connect() {
        if (Build.VERSION.SDK_INT < Build.VERSION_CODES.Q || cm == null) {
            _state.value = PeerWifiState.UNAVAILABLE
            return
        }

        disconnectInternal(resetState = false)
        _state.value = PeerWifiState.CONNECTING

        val specifier = WifiNetworkSpecifier.Builder()
            .setSsid(R56UdpPacket.WIFI_AP_SSID)
            .setWpa2Passphrase(R56UdpPacket.WIFI_AP_PASS)
            .build()

        val request = NetworkRequest.Builder()
            .addTransportType(NetworkCapabilities.TRANSPORT_WIFI)
            .removeCapability(NetworkCapabilities.NET_CAPABILITY_INTERNET)
            .setNetworkSpecifier(specifier)
            .build()

        val callback = object : ConnectivityManager.NetworkCallback() {
            override fun onAvailable(network: Network) {
                activeNetwork = network
                activeIpv4 = cm.getLinkProperties(network)
                    ?.linkAddresses
                    ?.firstOrNull { it.address is Inet4Address }
                    ?.address
                    ?.hostAddress
                _state.value = PeerWifiState.CONNECTED
                onNetworkChanged()
            }

            override fun onLinkPropertiesChanged(network: Network, linkProperties: LinkProperties) {
                if (activeNetwork == network) {
                    activeIpv4 = linkProperties.linkAddresses
                        .firstOrNull { it.address is Inet4Address }
                        ?.address
                        ?.hostAddress
                    onNetworkChanged()
                }
            }

            override fun onUnavailable() {
                activeNetwork = null
                activeIpv4 = null
                _state.value = PeerWifiState.UNAVAILABLE
                onNetworkChanged()
            }

            override fun onLost(network: Network) {
                if (activeNetwork == network) {
                    activeNetwork = null
                    activeIpv4 = null
                    _state.value = PeerWifiState.IDLE
                    onNetworkChanged()
                }
            }
        }

        activeCallback = callback
        try {
            cm.requestNetwork(request, callback)
        } catch (_: Throwable) {
            activeCallback = null
            activeNetwork = null
            activeIpv4 = null
            _state.value = PeerWifiState.UNAVAILABLE
        }
    }

    @Synchronized
    fun disconnect() {
        disconnectInternal(resetState = true)
        onNetworkChanged()
    }

    @Synchronized
    fun toggle() {
        when (_state.value) {
            PeerWifiState.CONNECTING, PeerWifiState.CONNECTED -> disconnect()
            PeerWifiState.IDLE, PeerWifiState.UNAVAILABLE -> connect()
        }
    }

    private fun disconnectInternal(resetState: Boolean) {
        activeCallback?.let { cb ->
            try {
                cm?.unregisterNetworkCallback(cb)
            } catch (_: Throwable) {
            }
        }
        activeCallback = null
        activeNetwork = null
        activeIpv4 = null
        if (resetState) {
            _state.value = PeerWifiState.IDLE
        }
    }
}
