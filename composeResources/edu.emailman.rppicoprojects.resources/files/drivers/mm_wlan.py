# mm_wlan.py - MicroPython Wi-Fi connectivity module for Raspberry Pi Pico W

import network
import time

# Global variable to store the WLAN interface
_wlan = None

def connect_to_network(ssid, password, max_wait=20):
    """
    Connect to Wi-Fi network with error handling and status reporting

    Args:
        ssid: Network name
        password: Network password
        max_wait: Maximum time to wait for connection in seconds

    Returns:
        IP address as string
    """
    global _wlan

    print(f'Connecting to WiFi network: {ssid}...')

    # Initialize the WLAN interface
    _wlan = network.WLAN(network.STA_IF)
    _wlan.active(True)
    _wlan.connect(ssid, password)

    # Wait for connection with timeout
    attempts = 0
    while attempts < max_wait:
        status = _wlan.status()
        if status < 0 or status >= 3:
            break
        print('.', end='')
        time.sleep(1)
        attempts += 1

    print()  # New line after dots

    # Check connection status
    status = _wlan.status()
    if status != 3:
        status_messages = {
            0: 'IDLE',
            1: 'CONNECTING',
            2: 'WRONG PASSWORD',
            3: 'GOT IP',
            -1: 'NO AP FOUND',
            -2: 'CONNECT FAIL',
            -3: 'OTHER ERROR'
        }
        error_msg = status_messages.get(status, f'Unknown status {status}')
        raise RuntimeError(f'Network connection failed: {error_msg}')

    ip = _wlan.ifconfig()[0]
    print(f'Connected successfully to {ssid}')
    print(f'IP address: {ip}')

    return ip

def get_ip():
    """
    Get current IP address

    Returns:
        IP address as string, or None if not connected
    """
    global _wlan
    if _wlan and _wlan.isconnected():
        return _wlan.ifconfig()[0]
    return None

def disconnect_from_network():
    """
    Disconnect from Wi-Fi network
    """
    global _wlan
    if _wlan:
        _wlan.disconnect()
        _wlan.active(False)
        print('WiFi disconnected')

def is_connected():
    """
    Check if connected to Wi-Fi

    Returns:
        True if connected, False otherwise
    """
    global _wlan
    if _wlan:
        return _wlan.isconnected()
    return False
