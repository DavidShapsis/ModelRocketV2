import bluetooth, time

SVC = bluetooth.UUID("a3f1c0de-1111-4a5b-9c1d-5e6f7a8b9c01")
CHR = bluetooth.UUID("a3f1c0de-1111-4a5b-9c1d-5e6f7a8b9c02")
NAME = b"rocketv2"

ble = bluetooth.BLE()
ble.active(True)
st = {"addr": None, "atype": None, "conn": None,
      "start": None, "end": None, "vh": None, "value": None,
      "scan_done": False}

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
    elif event == 9:  # service result
        _, start, end, uuid = data
        if uuid == SVC:
            st["start"], st["end"] = start, end
    elif event == 10:  # service discovery done
        if st["start"] is not None:
            ble.gattc_discover_characteristics(st["conn"], st["start"], st["end"])
    elif event == 11:  # characteristic result
        _, _, vh, _, uuid = data
        if uuid == CHR:
            st["vh"] = vh
    elif event == 15:  # read result
        st["value"] = bytes(data[2])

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
        st.update(addr=None, conn=None, start=None, end=None, vh=None, scan_done=False)
        ble.gap_scan(8000, 30000, 30000)
        if not wait(lambda: st["addr"] is not None, 9000):
            print("Rocket not found")
            continue
        wait(lambda: st["scan_done"], 2000)
        ble.gap_connect(st["atype"], st["addr"])
        if wait(lambda: st["vh"] is not None, 8000):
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
        print("Armed:", "YES" if a == "1" else "no",
              "| drop:", d, "ft | timeout:", o, "s | servo:", names.get(sv, sv))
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

def arm():
    print("Running pad check before arming...")
    if not check():
        print("WARNING: pad check FAILED. Arming now may cause a bad deployment.")
        if input("Arm anyway? Type ARM to confirm: ").strip() != "ARM":
            print("Not armed.")
            return
    send("A")

print("a arm, d disarm, f free, e eject, l lock, t <ft> drop, o <sec> timeout,")
print("v live, c pad check, s status, q quit")
while True:
    c = input("> ").strip().lower()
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
    elif c == "v":
        send("V")
    elif c == "c":
        check()
    elif c == "s":
        send("S")