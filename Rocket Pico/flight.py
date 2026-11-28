from armlink import ArmLink
from machine import Pin, SoftI2C
import time
import os
from bmp280 import BMP280
from servo import Servo
from bno085 import BNO085
import updater

# ==========================================
# ROCKET FLIGHT CONFIGURATION
# ==========================================
SERVO_PIN = 10
SERVO_START_ANGLE = 90
SERVO_DEPLOY_ANGLE = 30

METERS_TO_FEET = 3.28084

# Test mode (low-height indoor testing), switched from the ground with 'test'
TEST_DROP_FT = 1.0
TEST_COUNT = 2
FLIGHT_COUNT = 5

MAX_ALT_JUMP_FT = 300      # reject barometer readings that jump more than this
LOG_PREFIX = "flight_log_"
LOG_EXT = ".txt"
MAX_LOGS = 3
LOW_SPACE_BYTES = 150000   # delete oldest log below this much free flash

# ==========================================
# LOG FILE MANAGEMENT
# ==========================================
def log_files():
    files = []
    for n in os.listdir():
        if n.startswith(LOG_PREFIX) and n.endswith(LOG_EXT):
            try:
                files.append((int(n[len(LOG_PREFIX):-len(LOG_EXT)]), n))
            except ValueError:
                pass
    files.sort()
    return files

def free_bytes():
    s = os.statvfs("/")
    return s[0] * s[3]

def delete_oldest(keep_name):
    for idx, n in log_files():
        if n != keep_name:
            try:
                os.remove(n)
                return True
            except OSError:
                return False
    return False

existing = log_files()
next_idx = existing[-1][0] + 1 if existing else 1
LOG = "{}{}{}".format(LOG_PREFIX, next_idx, LOG_EXT)
while len(existing) > MAX_LOGS - 1:
    try:
        os.remove(existing[0][1])
    except OSError:
        pass
    existing.pop(0)
while free_bytes() < LOW_SPACE_BYTES and delete_oldest(LOG):
    pass

# ==========================================
# ArmLink Configuration
# ==========================================
link = ArmLink()
launch_time = None

# ==========================================
# HARDWARE INITIALIZATION
# ==========================================
i2c_bmp = SoftI2C(scl=Pin(9, Pin.IN, Pin.PULL_UP), sda=Pin(8, Pin.IN, Pin.PULL_UP), freq=50000)
i2c_imu = SoftI2C(scl=Pin(7, Pin.IN, Pin.PULL_UP), sda=Pin(6, Pin.IN, Pin.PULL_UP), freq=50000)

bmp = BMP280(i2c_bmp)

print("Initializing BNO085 IMU...")
time.sleep_ms(150)
imu = BNO085(i2c_imu)

imu.enable_feature(imu.REPORT_LINEAR_ACCELERATION)
imu.enable_feature(imu.REPORT_ROTATION_VECTOR)
imu.set_quaternion_euler_vector(imu.REPORT_ROTATION_VECTOR)

ejection_servo = Servo(pin_num=SERVO_PIN)
ejection_servo.write_angle(SERVO_START_ANGLE)

print("------------------------------------------")
print("Logging to", LOG)
print("Servo locked at {} deg. Ready for launch.".format(SERVO_START_ANGLE))
print("------------------------------------------")

deployed = False

last_time = time.ticks_ms() / 1000.0
last_baro_time = last_time
try:
    current_altitude = bmp.altitude
except Exception:
    current_altitude = 0.0
last_altitude = current_altitude
last_good_alt = current_altitude
bad_streak = 0
baro_ok = True
imu_ok = True
log_count = 0
test_applied = False

speed_bmp = 0.0
speed_imu = 0.0

with open(LOG, "w") as f:
    f.write("Time(s),Altitude(ft),Speed_BMP(ft/s),Speed_IMU(ft/s),Roll(deg),Pitch(deg),Yaw(deg),BaroOK\n")

while True:
    # Servo commands from the ground controller (only honored while disarmed)
    cmd = link.servo_cmd
    if cmd is not None:
        link.servo_cmd = None
        if not link.armed:
            if cmd == "F":
                ejection_servo.deinit()
                link.servo_state = "F"
            elif cmd == "E":
                ejection_servo.write_angle(SERVO_DEPLOY_ANGLE)
                link.servo_state = "E"
            elif cmd == "L":
                ejection_servo.write_angle(SERVO_START_ANGLE)
                link.servo_state = "L"
                deployed = False
                launch_time = None
                bmp.apogee_detected = False
                bmp.max_altitude_ft = current_altitude
                bmp._decline_count = 0

    # Apply test or flight barometer filter (done here, not in the BLE handler, to avoid I2C clashes)
    if link.test != test_applied:
        try:
            bmp._write(0xF4, 0)            # sleep first, or the config write may be ignored
            bmp.use_case(4 if link.test else 1)
            test_applied = link.test
            print("TEST MODE ON" if link.test else "FLIGHT MODE")
        except Exception:
            pass

    current_time = time.ticks_ms() / 1000.0
    link.last_loop = time.ticks_ms()
    dt = current_time - last_time

    # Protected barometer read
    try:
        alt = bmp.altitude
        if abs(alt - last_good_alt) > MAX_ALT_JUMP_FT and bad_streak < 10:
            raise ValueError("altitude jump")
        current_altitude = alt
        last_good_alt = alt
        bad_streak = 0
        baro_ok = True
    except Exception:
        bad_streak += 1
        baro_ok = False

    if baro_ok:
        bdt = current_time - last_baro_time
        if bdt > 0:
            speed_bmp = (current_altitude - last_altitude) / bdt
        last_altitude = current_altitude
        last_baro_time = current_time

    if dt > 0:
        try:
            ax, ay, az = imu.acc_linear
            imu_ok = True
            acc_vertical_fps = -ay * METERS_TO_FEET

            if abs(acc_vertical_fps) > 0.15:
                speed_imu += acc_vertical_fps * dt
            else:
                speed_imu *= 0.95

            if not deployed:
                if speed_imu < 0:
                    speed_imu = 0.0
            else:
                if speed_imu > 0:
                    speed_imu = 0.0
        except Exception:
            imu_ok = False

        last_time = current_time

    try:
        roll, pitch, yaw = imu.euler
    except Exception:
        roll, pitch, yaw = 0.0, 0.0, 0.0
        imu_ok = False

    # Values the ground station can read
    link.baro_ok = baro_ok
    link.imu_ok = imu_ok
    link.alt = current_altitude
    link.roll = roll
    link.pitch = pitch

    # Logging
    try:
        with open(LOG, "a") as f:
            f.write("{:.3f},{:.2f},{:.1f},{:.1f},{:.1f},{:.1f},{:.1f},{}\n".format(
                current_time, current_altitude, speed_bmp, speed_imu,
                roll, pitch, yaw, 1 if baro_ok else 0
            ))
    except Exception as e:
        print("Logging Error:", e)

    log_count += 1
    if log_count == 50:
        # new code has run about 7 s without crashing: keep it
        try:
            updater.confirm()
        except Exception:
            pass
    if log_count % 20 == 0:
        try:
            while free_bytes() < LOW_SPACE_BYTES and delete_oldest(LOG):
                pass
        except Exception:
            pass

    print("Alt: {:.1f}ft | Speed[BMP]: {:5.1f}ft/s | Speed[IMU]: {:5.1f}ft/s | Pitch: {:5.1f}{}".format(
        current_altitude, speed_bmp, speed_imu, pitch, "" if baro_ok else " [BARO ERR]"
    ))

    # Apogee check and recovery trigger
    if not deployed:
        if not link.armed:
            if baro_ok:
                bmp.max_altitude_ft = current_altitude
                bmp._decline_count = 0
        else:
            if launch_time is None and baro_ok and current_altitude > 30:
                launch_time = current_time
            if link.test:
                bmp.drop_ft = TEST_DROP_FT
                bmp._apogee_threshold_readings = TEST_COUNT
            else:
                bmp.drop_ft = link.drop_ft
                bmp._apogee_threshold_readings = FLIGHT_COUNT
            timed_out = launch_time is not None and (current_time - launch_time) > link.timeout_s
            if (baro_ok and bmp.check_apogee(current_altitude)) or timed_out:
                ejection_servo.write_angle(SERVO_DEPLOY_ANGLE)
                deployed = True
                link.servo_state = "E"
                print("\n!!! RECOVERY DEPLOYED !!!\n")

    time.sleep(0.05)