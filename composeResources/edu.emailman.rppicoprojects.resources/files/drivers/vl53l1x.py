"""
vl53l1x.py - minimal MicroPython driver for the ST VL53L1X time-of-flight
distance sensor (e.g. the TOF400C module). Range: about 40 mm to 4000 mm.

Based on ST's "Ultra Lite Driver" (ULD) start-up sequence.

Usage:
    from machine import I2C, Pin
    from vl53l1x import VL53L1X
    i2c = I2C(1, sda=Pin(14), scl=Pin(15), freq=400000)
    tof = VL53L1X(i2c)
    tof.start_ranging()
    while True:
        if tof.data_ready():
            mm, status = tof.read()
            ...
"""

import utime

DEFAULT_ADDRESS = 0x29
MODEL_ID = 0xEACC

# Registers (the VL53L1X uses 16-bit register addresses)
REG_SOFT_RESET = 0x0000
REG_VHV_TIMEOUT = 0x0008
REG_GPIO_HV_MUX_CTRL = 0x0030
REG_GPIO_TIO_HV_STATUS = 0x0031
REG_INTERRUPT_CLEAR = 0x0086
REG_MODE_START = 0x0087
REG_RANGE_STATUS = 0x0089
REG_DISTANCE_MM = 0x0096
REG_FIRMWARE_STATUS = 0x00E5
REG_MODEL_ID = 0x010F

# ST's default configuration, written to registers 0x2D .. 0x87
DEFAULT_CONFIG = bytes([
    0x00, 0x00, 0x00, 0x01, 0x02, 0x00, 0x02, 0x08,  # 0x2D - 0x34
    0x00, 0x08, 0x10, 0x01, 0x01, 0x00, 0x00, 0x00,  # 0x35 - 0x3C
    0x00, 0xFF, 0x00, 0x0F, 0x00, 0x00, 0x00, 0x00,  # 0x3D - 0x44
    0x00, 0x20, 0x0B, 0x00, 0x00, 0x02, 0x0A, 0x21,  # 0x45 - 0x4C
    0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 0x00, 0xC8,  # 0x4D - 0x54
    0x00, 0x00, 0x38, 0xFF, 0x01, 0x00, 0x08, 0x00,  # 0x55 - 0x5C
    0x00, 0x01, 0xCC, 0x0F, 0x01, 0xF1, 0x0D, 0x01,  # 0x5D - 0x64
    0x68, 0x00, 0x80, 0x08, 0xB8, 0x00, 0x00, 0x00,  # 0x65 - 0x6C
    0x00, 0x0F, 0x89, 0x00, 0x00, 0x00, 0x00, 0x00,  # 0x6D - 0x74
    0x00, 0x00, 0x01, 0x0F, 0x0D, 0x0E, 0x0E, 0x00,  # 0x75 - 0x7C
    0x00, 0x02, 0xC7, 0xFF, 0x9B, 0x00, 0x00, 0x00,  # 0x7D - 0x84
    0x01, 0x00, 0x00,                                # 0x85 - 0x87
])

# Raw range status -> simplified status (0 = good reading)
_STATUS_MAP = (255, 255, 255, 5, 2, 4, 1, 7, 3, 0, 255, 255,
               9, 13, 255, 255, 255, 255, 10, 6, 255, 255, 11, 12)

STATUS_TEXT = {
    0: 'OK',
    1: 'sigma fail (noisy)',
    2: 'signal too weak',
    4: 'out of range',
    7: 'wrap-around',
}


class VL53L1X:
    def __init__(self, i2c, address=DEFAULT_ADDRESS):
        self.i2c = i2c
        self.address = address

        model = self._read16(REG_MODEL_ID)
        if model != MODEL_ID:
            raise RuntimeError('VL53L1X not found (model id 0x%04X)' % model)

        self._wait_for_boot()

        # Load ST's default settings
        self.i2c.writeto_mem(self.address, 0x2D, DEFAULT_CONFIG, addrsize=16)

        # Do one measurement so the sensor calibrates itself (VHV), then stop
        self.start_ranging()
        while not self.data_ready():
            utime.sleep_ms(1)
        self.clear_interrupt()
        self.stop_ranging()
        self._write8(REG_VHV_TIMEOUT, 0x09)
        self._write8(0x000B, 0x00)

    # ---- low-level register access ----
    def _write8(self, reg, value):
        self.i2c.writeto_mem(self.address, reg, bytes([value]), addrsize=16)

    def _read8(self, reg):
        return self.i2c.readfrom_mem(self.address, reg, 1, addrsize=16)[0]

    def _read16(self, reg):
        data = self.i2c.readfrom_mem(self.address, reg, 2, addrsize=16)
        return (data[0] << 8) | data[1]

    def _wait_for_boot(self, timeout_ms=1000):
        start = utime.ticks_ms()
        while not (self._read8(REG_FIRMWARE_STATUS) & 0x01):
            if utime.ticks_diff(utime.ticks_ms(), start) > timeout_ms:
                raise RuntimeError('VL53L1X did not boot')
            utime.sleep_ms(2)

    # ---- public functions ----
    def start_ranging(self):
        """Start continuous measurements."""
        self._write8(REG_MODE_START, 0x40)

    def stop_ranging(self):
        self._write8(REG_MODE_START, 0x00)

    def clear_interrupt(self):
        """Tell the sensor we have read the result, so it can do the next one."""
        self._write8(REG_INTERRUPT_CLEAR, 0x01)

    def data_ready(self):
        """True when a new measurement is waiting to be read."""
        polarity = 0 if (self._read8(REG_GPIO_HV_MUX_CTRL) & 0x10) else 1
        return (self._read8(REG_GPIO_TIO_HV_STATUS) & 0x01) == polarity

    def read(self):
        """Return (distance_mm, status). status 0 means the reading is good."""
        raw = self._read8(REG_RANGE_STATUS) & 0x1F
        status = _STATUS_MAP[raw] if raw < len(_STATUS_MAP) else 255
        distance = self._read16(REG_DISTANCE_MM)
        self.clear_interrupt()
        return distance, status
