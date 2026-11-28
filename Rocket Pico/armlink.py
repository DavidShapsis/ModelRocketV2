import bluetooth, time, machine
from micropython import const
import updater

_DISCONNECT = const(2)
_WRITE = const(3)
_SVC = bluetooth.UUID("a3f1c0de-1111-4a5b-9c1d-5e6f7a8b9c01")
_CHR = (bluetooth.UUID("a3f1c0de-1111-4a5b-9c1d-5e6f7a8b9c02"),
        bluetooth.FLAG_READ | bluetooth.FLAG_WRITE)
_UPD = (bluetooth.UUID("a3f1c0de-1111-4a5b-9c1d-5e6f7a8b9c03"),
        bluetooth.FLAG_READ | bluetooth.FLAG_WRITE)
_CHUNK = const(16)

class ArmLink:
    def __init__(self, name="rocketv2", drop_ft=1.5, timeout_s=12.0):
        self.armed = False
        self.drop_ft = drop_ft
        self.timeout_s = timeout_s
        self.test = False
        self.servo_cmd = None
        self.servo_state = "L"
        self.baro_ok = False
        self.imu_ok = False
        self.alt = 0.0
        self.roll = 0.0
        self.pitch = 0.0
        self.last_loop = None
        self._live = False
        self._auth = False
        self._u = None
        self._timer = None
        self._name = name.encode()
        self._ble = bluetooth.BLE()
        self._ble.active(True)
        self._ble.irq(self._irq)
        ((self._h, self._uh),) = self._ble.gatts_register_services(((_SVC, (_CHR, _UPD)),))
        self._ble.gatts_set_buffer(self._uh, 32)
        self._ble.gatts_write(self._h, self._status())
        self._ble.gatts_write(self._uh, b"READY")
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
            (1 if self.armed else 0) + (2 if self.test else 0), self.drop_ft, self.timeout_s,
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
            elif c == "M" and not self.armed:
                self.test = cmd[1:2] == "1"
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

    def _schedule_reset(self):
        # short delay so the reply reaches the ground before the reset
        self._timer = machine.Timer(mode=machine.Timer.ONE_SHOT, period=800,
                                    callback=lambda t: machine.reset())

    def _update(self, raw):
        """Update channel. Returns a reply string, or None for data chunks."""
        c = raw[:1]
        if self.armed:
            self._u = None
            return None if c == b"D" else "E:armed"
        if c == b"P":
            self._auth = raw[1:].decode() == updater.UPDATE_PASS
            return "OK" if self._auth else "E:auth"
        if not self._auth:
            return None if c == b"D" else "E:auth"
        if c == b"N":
            name = raw[1:].decode().strip()
            if not updater.valid_name(name):
                return "E:name"
            self._u = {"name": name, "buf": None, "size": 0, "hash": "",
                       "next": 0, "got": 0, "err": None}
            return "OK"
        if c == b"S":
            u = self._u
            if u is None:
                return "E:order"
            try:
                size, h = raw[1:].decode().split(",")
                size = int(size)
            except Exception:
                return "E:size"
            if not 0 < size <= updater.MAX_SIZE:
                return "E:size"
            u["buf"] = bytearray(size)
            u["size"] = size
            u["hash"] = h
            return "OK"
        if c == b"D":
            u = self._u
            if u is None or u["buf"] is None or u["err"]:
                return None
            if len(raw) < 4:
                u["err"] = "E:seq"
                return None
            seq = (raw[1] << 8) | raw[2]
            if seq != u["next"]:
                u["err"] = "E:seq"
                return None
            off = seq * _CHUNK
            chunk = raw[3:]
            if off + len(chunk) > u["size"]:
                u["err"] = "E:size"
                return None
            u["buf"][off:off + len(chunk)] = chunk
            u["got"] = off + len(chunk)
            u["next"] += 1
            return None
        if c == b"C":
            u = self._u
            self._u = None
            if u is None or u["buf"] is None:
                return "E:order"
            if u["err"]:
                return u["err"]
            if u["got"] != u["size"]:
                return "E:size"
            if updater.hash8(u["buf"]) != u["hash"]:
                return "E:hash"
            return updater.install(u["name"], u["buf"])
        if c == b"K":
            names = updater.rollback()
            if not names:
                return "E:none"
            self._schedule_reset()
            return "OK"
        if c == b"R":
            self._schedule_reset()
            return "OK"
        return "E:cmd"

    def _irq(self, event, data):
        if event == _DISCONNECT:
            self._auth = False
            self._u = None
            try:
                self._advertise()
            except OSError:
                pass
        elif event == _WRITE:
            attr = data[1]
            if attr == self._uh:
                raw = bytes(self._ble.gatts_read(self._uh))
                try:
                    reply = self._update(raw)
                except Exception:
                    reply = "E:fs"
                if reply is not None:
                    self._ble.gatts_write(self._uh, reply.encode())
            else:
                cmd = bytes(self._ble.gatts_read(self._h)).decode().strip()
                self._handle(cmd)
                self._ble.gatts_write(self._h, self._status())