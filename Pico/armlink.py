import bluetooth, time
from micropython import const

_DISCONNECT = const(2)
_WRITE = const(3)
_SVC = bluetooth.UUID("a3f1c0de-1111-4a5b-9c1d-5e6f7a8b9c01")
_CHR = (bluetooth.UUID("a3f1c0de-1111-4a5b-9c1d-5e6f7a8b9c02"),
        bluetooth.FLAG_READ | bluetooth.FLAG_WRITE)

class ArmLink:
    def __init__(self, name="rocketv2", drop_ft=1.5, timeout_s=12.0):
        self.armed = False
        self.drop_ft = drop_ft
        self.timeout_s = timeout_s
        self.servo_cmd = None
        self.servo_state = "L"
        self.baro_ok = False
        self.imu_ok = False
        self.alt = 0.0
        self.roll = 0.0
        self.pitch = 0.0
        self.last_loop = None
        self._live = False
        self._name = name.encode()
        self._ble = bluetooth.BLE()
        self._ble.active(True)
        self._ble.irq(self._irq)
        ((self._h,),) = self._ble.gatts_register_services(((_SVC, (_CHR,)),))
        self._ble.gatts_write(self._h, self._status())
        self._advertise()

    def _status(self):
        loop = 1 if (self.last_loop is not None and
                     time.ticks_diff(time.ticks_ms(), self.last_loop) < 1000) else 0
        baro = 1 if self.baro_ok else 0
        imu = 1 if self.imu_ok else 0
        if self._live:
            return "{:.1f},{:.0f},{:.0f},{}{}{}".format(
                self.alt, self.roll, self.pitch, loop, baro, imu).encode()
        return "{},{:.1f},{:.1f},{},{},{},{}".format(
            1 if self.armed else 0, self.drop_ft, self.timeout_s,
            self.servo_state, loop, baro, imu).encode()

    def _advertise(self):
        adv = bytes((2, 0x01, 0x06, len(self._name) + 1, 0x09)) + self._name
        self._ble.gap_advertise(250000, adv_data=adv)

    def _handle(self, cmd):
        self._live = cmd[:1] == "V"
        try:
            c = cmd[0]
            if c == "A":
                if self.servo_state == "L":
                    self.armed = True
            elif c == "D":
                self.armed = False
            elif c in ("F", "E", "L") and not self.armed:
                self.servo_cmd = c
            elif c == "T" and not self.armed:
                v = float(cmd[1:])
                if 0.5 <= v <= 50:
                    self.drop_ft = v
            elif c == "O" and not self.armed:
                v = float(cmd[1:])
                if 1 <= v <= 120:
                    self.timeout_s = v
        except Exception:
            pass

    def _irq(self, event, data):
        if event == _DISCONNECT:
            self._advertise()
        elif event == _WRITE:
            cmd = bytes(self._ble.gatts_read(self._h)).decode().strip()
            self._handle(cmd)
            self._ble.gatts_write(self._h, self._status())