"""Direct I2C access to the DOFBOT expansion board (address 0x15), the protocol Yahboom's Arm_Lib uses.

Angles are in Arm_Lib's servo degrees, so they match Yahboom's documentation: servos 1 to 4 and 6
cover 0 to 180, servo 5 covers 0 to 270, and servos 2, 3 and 4 are mirrored. Unlike Arm_Lib, reads
keep the full resolution (about 0.08 deg) and do not discard values just outside the range.

Measured on this arm (2026-12-18):
  - a write to servo N within about 10 ms after reading servo N is silently dropped, so writes wait
    WRITE_AFTER_READ_S after the last read
  - the first read after a write can return 0, which means no answer, not an angle
"""
import threading
import time

import smbus

ADDRESS = 0x15
WRITE_AFTER_READ_S = 0.015
MIRRORED = (2, 3, 4)


def raw_to_deg(servo, raw):
    if servo == 5:
        return (raw - 380) * 270.0 / 3320.0
    deg = (raw - 900) * 180.0 / 2200.0
    return 180.0 - deg if servo in MIRRORED else deg


def in_range(servo, deg):
    """The nearest angle the servo can be sent to (0 to 180 degrees, or 0 to 270 for servo 5)."""
    return min(max(deg, 0.0), 270.0 if servo == 5 else 180.0)


def deg_to_raw(servo, deg):
    # Measured angles can sit a few degrees outside the servo range (servo 4 rests near -6).
    # Clamp so the controller is never sent a position it can't reach.
    if servo == 5:
        return int(round(3320.0 * min(max(deg, 0.0), 270.0) / 270.0 + 380))
    deg = min(max(deg, 0.0), 180.0)
    if servo in MIRRORED:
        deg = 180.0 - deg
    return int(round(2200.0 * deg / 180.0 + 900))


class DofbotBus:
    def __init__(self, bus_number=1):
        self.bus = smbus.SMBus(bus_number)
        self.lock = threading.Lock()
        self.last_read = 0.0

    def read(self, servo):
        """Returns the servo angle in degrees, or None if the servo did not answer."""
        with self.lock:
            try:
                self.bus.write_byte_data(ADDRESS, 0x30 + servo, 0)
                time.sleep(0.003)
                word = self.bus.read_word_data(ADDRESS, 0x30 + servo)
            except OSError:
                return None
            finally:
                self.last_read = time.monotonic()
        raw = ((word >> 8) & 0xFF) | ((word << 8) & 0xFF00)
        return None if raw == 0 else raw_to_deg(servo, raw)

    def write(self, targets, ms):
        """Moves servos to targets {servo: degrees} over ms milliseconds."""
        ms = max(0, min(int(ms), 0xFFFF))
        with self.lock:
            wait = self.last_read + WRITE_AFTER_READ_S - time.monotonic()
            if wait > 0:
                time.sleep(wait)
            if len(targets) == 6:
                data = []
                for servo in range(1, 7):
                    raw = deg_to_raw(servo, targets[servo])
                    data += [(raw >> 8) & 0xFF, raw & 0xFF]
                self.bus.write_i2c_block_data(ADDRESS, 0x1E, [(ms >> 8) & 0xFF, ms & 0xFF])
                self.bus.write_i2c_block_data(ADDRESS, 0x1D, data)
            else:
                for servo, deg in targets.items():
                    raw = deg_to_raw(servo, deg)
                    self.bus.write_i2c_block_data(
                        ADDRESS, 0x10 + servo, [(raw >> 8) & 0xFF, raw & 0xFF, (ms >> 8) & 0xFF, ms & 0xFF])

    def set_torque(self, on):
        with self.lock:
            self.bus.write_byte_data(ADDRESS, 0x1A, 0x01 if on else 0x00)
