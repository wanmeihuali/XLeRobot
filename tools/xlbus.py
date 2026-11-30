"""Feetech STS3215 bus helpers for XLeRobot bring-up (macOS/Linux).

Protocol: FF FF ID LEN INSTR PARAMS CHK   CHK = ~(sum of ID..last param) & 0xFF
LEN = len(params) + 2 ; read reply params = [status, data...]

Notes learned the hard way (see build_log.md):
  * 1-byte reads are often unanswered -> always read 2 bytes and take the low one.
  * Writing ID/offset needs the EEPROM unlocked: Lock(0x37)=0, then restore 1.
  * Homing_Offset is sign-magnitude: |v| | 0x800 for negative.
  * Large |Homing_Offset| (>=~1800) breaks the position loop -> keep it moderate.
  * The position loop is a plain linear error: it does NOT wrap, so a joint whose
    range crosses 0/4095 cannot be driven across the boundary. Move the range into
    the middle with Homing_Offset instead.
"""
import glob, time, serial

REG = {
    "id": 5, "baud": 6, "min": 9, "max": 11, "phase": 18, "homing": 31,
    "mode": 33, "protection": 34, "torque": 40, "goal": 42,
    "torque_limit": 48, "lock": 55, "pos": 56, "load": 60, "volt_temp": 62,
    "p": 21, "d": 22, "i": 23, "punch": 24,
    "speed": 46,
}
BAUD_CODE = {0: 1_000_000, 1: 500_000, 2: 250_000, 3: 128_000, 4: 115_200}


def _chk(body):
    return (~sum(body)) & 0xFF


class Bus:
    def __init__(self, port, baudrate=1_000_000, timeout=0.15):
        self.port = port
        self.ser = serial.Serial(port, baudrate, timeout=timeout, write_timeout=timeout)

    def close(self):
        self.ser.close()

    def __enter__(self):
        return self

    def __exit__(self, *a):
        self.close()

    def _xfer(self, sid, instr, params, n, tries=5):
        body = bytes([sid, len(params) + 2, instr, *params])
        for _ in range(tries):
            self.ser.reset_input_buffer()
            self.ser.write(b"\xff\xff" + body + bytes([_chk(body)]))
            self.ser.flush()
            f = self.ser.read(n + 6)
            if len(f) == n + 6 and f[:4] == bytes([0xFF, 0xFF, sid, n + 2]):
                return f
            time.sleep(0.01)
        raise IOError("no reply from id %d on %s" % (sid, self.port))

    def read(self, sid, name, n=2):
        frame = self._xfer(sid, 2, [REG[name], n], n)
        return int.from_bytes(frame[5:5 + n], "little")

    def read_byte(self, sid, name):
        return self.read(sid, name, 2) & 0xFF

    def write(self, sid, name, value, n=1):
        if value < 0:                      # sign-magnitude (homing offset only)
            value = (-value) | 0x800
        self._xfer(sid, 3, [REG[name], *value.to_bytes(n, "little")], 0)

    # --- convenience -------------------------------------------------------
    def ping(self, sid):
        try:
            self._xfer(sid, 1, [], 0, tries=2)
            return True
        except IOError:
            return False

    def scan(self, lo=0, hi=15):
        return [i for i in range(lo, hi + 1) if self.ping(i)]

    def set_homing(self, sid, value):
        lock = self.read_byte(sid, "lock")
        self.write(sid, "lock", 0)
        try:
            self.write(sid, "homing", value, 2)
            time.sleep(0.15)
            if self.read(sid, "homing", 2) != (value & 0xFFFF if value >= 0 else ((-value) | 0x800)):
                raise IOError("homing readback mismatch on id %d" % sid)
        finally:
            self.write(sid, "lock", 1 if lock != 0 else 0)

    def set_id(self, sid, new_id):
        lock = self.read_byte(sid, "lock")
        self.write(sid, "lock", 0)
        try:
            self.write(sid, "id", new_id)
            time.sleep(0.15)
            if self.read_byte(new_id, "id") != new_id:
                raise IOError("id readback mismatch")
        finally:
            try:
                if self.ping(new_id):
                    self.write(new_id, "lock", 1 if lock != 0 else 0)
            except IOError:
                pass

    def release_all(self, ids=range(1, 16)):
        for i in ids:
            try:
                if self.read_byte(i, "torque"):
                    self.write(i, "torque", 0)
            except IOError:
                pass

    def set_speed(self, sid, speed):
        """Wheel/speed-mode target. Bit 15 is the direction (sign-magnitude)."""
        raw = (abs(int(speed)) & 0x7FFF) | (0x8000 if speed < 0 else 0)
        self.write(sid, "speed", raw, 2)

    def ramp(self, sid, target, step=4, dwell=0.03, on_tick=None):
        goal = self.read(sid, "goal", 2)
        goal = goal if 0 <= goal <= 4095 else self.read(sid, "pos", 2)
        self.write(sid, "goal", goal, 2)
        self.write(sid, "torque", 1)
        while goal != target:
            delta = target - goal
            goal += max(-step, min(step, delta))
            self.write(sid, "goal", goal, 2)
            time.sleep(dwell)
            if on_tick:
                on_tick(goal, self.read(sid, "pos", 2), self.read(sid, "load", 2) & 0x3FF)


def ports():
    return sorted(glob.glob("/dev/cu.usbmodem*") + glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*"))
