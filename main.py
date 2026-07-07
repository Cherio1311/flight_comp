import network

def mac_address_helper():
    sta = network.WLAN(network.STA_IF)
    sta.active(True)
    mac = sta.config('mac')
    print("MAC address:", ':'.join('{:02X}'.format(b) for b in mac))
    print("Bytes literal for PEER_MAC:", mac)