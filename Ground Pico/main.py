import bluetooth, time, hashlib, binascii

UPDATE_PASS = "changeme123"   # must match UPDATE_PASS in the rocket's updater.py
PROTECTED = ("main.py", "updater.py", "boot.py")

SVC = bluetooth.UUID("a3f1c0de-1111-4a5b-9c1d-5e6f7a8b9c01")
CHR = bluetooth.UUID("a3f1c0de-1111-4a5b-9c1d-5e6f7a8b9c02")
UPD = bluetooth.UUID("a3f1c0de-1111-4a5b-9c1d-5e6f7a8b9c03")
NAME = b"rocketv2"

ble = bluetooth.BLE()
ble.active(True)
st = {"addr": None, "atype": None, "conn": None,
      "start": None, "end": None, "vh": None, "uh": None, "value": None,
      "scan_done": False, "chars_done": False, "wdone": False}

def adv_name(adv):
    adv = bytes(adv)
    i = 0
    while i + 1 < len(adv):
        n = adv[i]
        if n == 0:
            break
        if adv[i + 1] in (0x08, 0x09):
            return adv[i + 2:i + 1 + n]
        i += 1 + n
    return None

def irq(event, data):
    if event == 5:  # scan result
        atype, addr, _, _, adv = data
        if st["addr"] is None and adv_name(adv) == NAME:
            st["atype"] = atype
            st["addr"] = bytes(addr)
            ble.gap_scan(None)
    elif event == 6:  # scan done
        st["scan_done"] = True
    elif event == 7:  # connected
        st["conn"] = data[0]
        ble.gattc_discover_services(st["conn"])
    elif event == 8:  # disconnected
        st["conn"] = None
        st["vh"] = None
        st["uh"] = None
    elif event == 9:  # service result
        _, start, end, uuid = data
        if uuid == SVC:
            st["start"], st["end"] = start, end
    elif event == 10:  # service discovery done
        if st["start"] is not None:
            ble.gattc_discover_characteristics(st["conn"], st["start"], st["end"])
        else:
            st["chars_done"] = True
    elif event == 11:  # characteristic result
        _, _, vh, _, uuid = data
        if uuid == CHR:
            st["vh"] = vh
        elif uuid == UPD:
            st["uh"] = vh
    elif event == 12:  # characteristic discovery done
        st["chars_done"] = True
    elif event == 15:  # read result
        st["value"] = bytes(data[2])
    elif event == 17:  # write acknowledged
        st["wdone"] = True

ble.irq(irq)

def wait(cond, ms):
    t = time.ticks_ms()
    while not cond():
        if time.ticks_diff(time.ticks_ms(), t) > ms:
            return False
        time.sleep_ms(20)
    return True

def connect():
    if st["conn"] is not None and st["vh"] is not None:
        return True
    for attempt in range(3):
        st.update(addr=None, conn=None, start=None, end=None, vh=None, uh=None,
                  scan_done=False, chars_done=False)
        ble.gap_scan(8000, 30000, 30000)
        if not wait(lambda: st["addr"] is not None, 9000):
            print("Rocket not found")
            continue
        wait(lambda: st["scan_done"], 2000)
        ble.gap_connect(st["atype"], st["addr"])
        if wait(lambda: st["chars_done"], 8000) and st["vh"] is not None:
            return True
        print("Connect failed, retrying...")
        if st["conn"] is not None:
            ble.gap_disconnect(st["conn"])
            time.sleep(1)
    return False

def read_status(cmd):
    if not connect():
        return None
    st["value"] = None
    ble.gattc_write(st["conn"], st["vh"], cmd.encode(), 1)
    time.sleep_ms(300)
    ble.gattc_read(st["conn"], st["vh"])
    if wait(lambda: st["value"] is not None, 2000):
        return st["value"].decode().split(",")
    return None

def ok(x):
    return "OK" if x == "1" else "FAIL"

def send(cmd):
    p = read_status(cmd)
    if p is None:
        print("No status reply")
        return
    names = {"L": "LOCKED", "E": "EJECTED", "F": "FREE"}
    if len(p) == 7:
        a, d, o, sv, lp, bo, io = p
        ai = int(a)
        print("Armed:", "YES" if ai & 1 else "no",
              "| drop:", d, "ft | timeout:", o, "s | servo:", names.get(sv, sv))
        if ai & 2:
            print("MODE: TEST (2 readings, 1 ft drop, no filter). NOT FOR FLIGHT.")
        else:
            print("Mode: flight")
        if lp == "0":
            print("WARNING: flight loop NOT running, sensor flags unreliable")
        print("Loop:", ok(lp), "| Barometer:", ok(bo), "| IMU:", ok(io))
    elif len(p) == 4:
        alt, roll, pitch, fl = p
        print("Alt:", alt, "ft | roll:", roll, "| pitch:", pitch)
        print("Loop:", ok(fl[0]), "| Barometer:", ok(fl[1]), "| IMU:", ok(fl[2]))
    else:
        print("Bad status:", p)

def ang_spread(vals):
    d = [((v - vals[0] + 180) % 360) - 180 for v in vals]
    return max(d) - min(d)

def check():
    rows = []
    for i in range(6):
        p = read_status("V")
        if p is None or len(p) != 4:
            print("FAIL: no live data from rocket")
            return False
        rows.append(p)
        time.sleep_ms(300)
    alts = [float(r[0]) for r in rows]
    rolls = [float(r[1]) for r in rows]
    pitches = [float(r[2]) for r in rows]
    mean_alt = sum(alts) / len(alts)
    alt_spread = max(alts) - min(alts)
    roll_spread = ang_spread(rolls)
    pitch_spread = max(pitches) - min(pitches)
    problems = []
    if any(r[3] != "111" for r in rows):
        problems.append("loop, barometer or IMU flag not OK")
    if abs(mean_alt) > 5:
        problems.append("altitude {:.1f} ft is not near 0".format(mean_alt))
    if alt_spread > 1.5:
        problems.append("altitude noisy ({:.1f} ft spread)".format(alt_spread))
    if roll_spread > 3 or pitch_spread > 3:
        problems.append("rocket is moving or IMU unstable")
    print("Alt: {:.1f} ft (spread {:.1f}) | roll: {:.0f} | pitch: {:.0f}".format(
        mean_alt, alt_spread, rolls[-1], pitches[-1]))
    if problems:
        for x in problems:
            print("FAIL:", x)
        return False
    print("PAD CHECK PASSED")
    return True

def test_mode_on():
    p = read_status("S")
    return p is not None and len(p) == 7 and int(p[0]) & 2 != 0

def toggle_test():
    on = not test_mode_on()
    send("M1" if on else "M0")
    send("S")

def arm():
    if test_mode_on():
        print("WARNING: rocket is in TEST MODE. Do not fly like this.")
        if input("Arm in test mode? (y/n) ").strip().lower() != "y":
            print("Not armed.")
            return
    print("Running pad check before arming...")
    if not check():
        print("WARNING: pad check FAILED. Arming now may cause a bad deployment.")
        if input("Arm anyway? Type ARM to confirm: ").strip() != "ARM":
            print("Not armed.")
            return
    send("A")

# ---------- over-the-air code updates ----------
UPD_ERRORS = {
    "E:armed": "rocket is armed, disarm it first",
    "E:auth": "wrong passcode (UPDATE_PASS differs between ground and rocket)",
    "E:name": "bad file name (must be .py, max 18 chars, not main.py or updater.py)",
    "E:size": "file size wrong or too big (64 KB max)",
    "E:seq": "packets were lost, try again",
    "E:hash": "checksum did not match, try again",
    "E:verify": "rocket flash write could not be verified",
    "E:fs": "rocket file system error",
    "E:order": "commands out of order, try again",
    "E:none": "nothing to roll back",
}

def uwrite(payload):
    st["wdone"] = False
    try:
        ble.gattc_write(st["conn"], st["uh"], payload, 1)
    except OSError:
        return False
    return wait(lambda: st["wdone"], 2000)

def ucmd(payload):
    if not uwrite(payload):
        return None
    st["value"] = None
    try:
        ble.gattc_read(st["conn"], st["uh"])
    except OSError:
        return None
    if wait(lambda: st["value"] is not None, 2000):
        return st["value"].decode()
    return None

def explain(r):
    return UPD_ERRORS.get(r, "no reply from rocket" if r is None else r)

def update_ready():
    if not connect():
        return False
    if st["uh"] is None:
        print("Rocket has no update channel. Install the new rocket files over USB once.")
        return False
    r = ucmd(("P" + UPDATE_PASS).encode())
    if r != "OK":
        print("Update refused:", explain(r))
        return False
    return True

def upload(path):
    name = path.split("/")[-1]
    if name in PROTECTED:
        print(name, "is protected and can only be changed over USB.")
        return False
    try:
        with open(path, "rb") as f:
            data = f.read()
    except OSError:
        print("File not found on the ground Pico:", path)
        return False
    if not update_ready():
        return False
    h = binascii.hexlify(hashlib.sha256(data).digest())[:8].decode()
    for p in ("N" + name, "S{},{}".format(len(data), h)):
        r = ucmd(p.encode())
        if r != "OK":
            print("Update refused:", explain(r))
            return False
    n = (len(data) + 15) // 16
    t0 = time.ticks_ms()
    shown = -1
    for seq in range(n):
        if not uwrite(b"D" + bytes((seq >> 8, seq & 255)) + data[seq * 16:(seq + 1) * 16]):
            print("Transfer failed at {}%, nothing was installed".format(seq * 100 // n))
            return False
        pct = (seq + 1) * 100 // n
        if pct // 10 != shown:
            shown = pct // 10
            print("  {} {}%".format(name, pct))
    r = ucmd(b"C")
    if r != "OK":
        print("Install failed:", explain(r))
        return False
    print("Installed {} ({} bytes, {:.0f} s)".format(
        name, len(data), time.ticks_diff(time.ticks_ms(), t0) / 1000))
    return True

def update(paths):
    for p in paths:
        if not upload(p):
            print("Update stopped. Files installed before this one stay pending until reboot.")
            return
    if input("Reboot rocket now to run the new code? (y/n) ").strip().lower() == "y":
        r = ucmd(b"R")
        if r == "OK":
            print("Rocket rebooting. Wait ~10 s, then s and c. Settings are back to defaults.")
        else:
            print("Reboot refused:", explain(r))

def rollback():
    if input("Restore the previous code on the rocket and reboot? (y/n) ").strip().lower() != "y":
        return
    if not update_ready():
        return
    r = ucmd(b"K")
    if r == "OK":
        print("Rolled back. Rocket rebooting, wait ~10 s.")
    else:
        print("Rollback failed:", explain(r))

print("a arm, d disarm, f free, e eject, l lock, t <ft> drop, o <sec> timeout,")
print("v live, c pad check, test mode toggle, s status, u <file> [file...] update, k rollback, q quit")
while True:
    raw = input("> ").strip()
    c = raw.lower()
    if c == "q":
        break
    elif c == "a":
        arm()
    elif c == "d":
        send("D")
    elif c == "f":
        send("F")
    elif c == "e":
        if input("Eject servo now? (y/n) ").strip().lower() == "y":
            send("E")
    elif c == "l":
        send("L")
    elif c.startswith("t "):
        send("T" + c[2:].strip())
    elif c.startswith("o "):
        send("O" + c[2:].strip())
    elif c == "test":
        toggle_test()
    elif c == "v":
        send("V")
    elif c == "c":
        check()
    elif c == "s":
        send("S")
    elif c.startswith("u "):
        update(raw[2:].split())
    elif c == "k":
        rollback()