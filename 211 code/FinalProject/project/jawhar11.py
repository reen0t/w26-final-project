from utils import sound
from utils.brick import (Motor, EV3ColorSensor, EV3UltrasonicSensor, EV3GyroSensor,
                         TouchSensor, configure_ports, busy_sleep)
import math
import threading
import time
import os

# --------------------------------------------------------------------------
# COLOR CALIBRATION
# --------------------------------------------------------------------------
GREEN_R_MEAN  = 0.433900;  GREEN_G_MEAN  = 0.520179;  GREEN_B_MEAN  = 0.045921
YELLOW_R_MEAN = 0.570138;  YELLOW_G_MEAN = 0.368785;  YELLOW_B_MEAN = 0.061077
RED_R_MEAN    = 0.896804;  RED_G_MEAN    = 0.070061;  RED_B_MEAN    = 0.033135

COLOR_CENTROIDS = {
    "red":    (RED_R_MEAN,    RED_G_MEAN,    RED_B_MEAN),
    "yellow": (YELLOW_R_MEAN, YELLOW_G_MEAN, YELLOW_B_MEAN),
    "green":  (GREEN_R_MEAN,  GREEN_G_MEAN,  GREEN_B_MEAN),
}

GREEN_COUNT       = 0
SENSOR_TURN_SCALE = 2.0

# --------------------------------------------------------------------------
# ROBOT CONFIG
# --------------------------------------------------------------------------
WHEEL_DIAMETER_CM      = 4
AXLE_WIDTH_CM          = 13.959
COLOR_SAMPLES          = 20
RIGHT_MOTOR_FLIPPED    = False
WHEEL_CIRCUMFERENCE_CM = math.pi * WHEEL_DIAMETER_CM

DRIVE_DPS = 400
TURN_DPS  = 300

# --------------------------------------------------------------------------
# GYRO DRIVE CORRECTION — FORWARD
# --------------------------------------------------------------------------
DRIVE_FWD_KP = 40.0
DRIVE_FWD_KI = 0.2
DRIVE_FWD_KD = 4.0

# --------------------------------------------------------------------------
# GYRO DRIVE CORRECTION — BACKWARD
# --------------------------------------------------------------------------
DRIVE_BWD_KP = 2.4
DRIVE_BWD_KI = 10.0
DRIVE_BWD_KD = 0.0

DRIVE_CORRECTION_HZ    = 50
US_VERIFY_TOLERANCE_CM = 0.3
US_CORRECT_MAX_RETRIES = 3
US_SAMPLES             = 5

# --------------------------------------------------------------------------
# CHECK POSITION X
# --------------------------------------------------------------------------
X_TOLERANCE = 1.5
X_STEP_CM   = 1.2
POS_VALUES  = [79.5, 12.9, 47.1, 60.8, 57.9, 48.3, 60.3, 39.3, 48.3, 60.4,
               22.0, 48.3, 60.4, 14.4, 48.3, 60.5, 11.3]

# --------------------------------------------------------------------------
# OTHER
# --------------------------------------------------------------------------
MOTOR_HOME_OFFSET    = -120
ROTATING_MOTOR_SPEED = 300
SWEEP_CREEP_MAX_CM   = 5.0
SWEEP_CREEP_MIN_CM   = 1.0
ROOMNAV_CENTER       = -90
ROOMNAV_SWEEP_POSITIONS = [-75, -60, -45, -30, -15, 0]
_roomnav_active      = False

ALIGN_CST = 90.0

SOUND1 = sound.Sound(duration=0.2, pitch="A4", volume=150)
SOUND2 = sound.Sound(duration=0.2, pitch="A3", volume=150)

# --------------------------------------------------------------------------
# HARDWARE
# --------------------------------------------------------------------------
(COLOR_SENSOR, TOUCH_SENSOR, GYRO_SENSOR, US_SENSOR,
 LEFT_MOTOR, RIGHT_MOTOR, CONVEYOR, ROTATING_MOTOR) = configure_ports(
    PORT_1=EV3ColorSensor,
    PORT_2=TouchSensor,
    PORT_3=EV3GyroSensor,
    PORT_4=EV3UltrasonicSensor,
    PORT_A=Motor,
    PORT_B=Motor,
    PORT_C=Motor,
    PORT_D=Motor,
)

busy_sleep(3.0)
assert isinstance(TOUCH_SENSOR, TouchSensor), "TOUCH_SENSOR not on PORT_2."

# --------------------------------------------------------------------------
# GYRO STATE
# --------------------------------------------------------------------------
INITIAL_GYRO: float = 0.0

def init_gyro_zero():
    global INITIAL_GYRO
    GYRO_SENSOR.reset_measure()
    busy_sleep(1.0)
    INITIAL_GYRO = GYRO_SENSOR.get_abs_measure() or 0.0
    print(f"[gyro] zero set at raw={INITIAL_GYRO:.1f}")

def _gyro_heading() -> float:
    return (GYRO_SENSOR.get_abs_measure() or 0.0) - INITIAL_GYRO

# --------------------------------------------------------------------------
# EMERGENCY STOP
# --------------------------------------------------------------------------
_emergency_stop = False

def _touch_pressed():
    try:
        val = TOUCH_SENSOR.get_value()
        if val is None:
            return False
        if isinstance(val, (list, tuple)):
            val = val[0] if val else 0
        return bool(val)
    except Exception as e:
        print(f"[emergency] touch read error: {e}")
        return False

def emergency_stop():
    global _emergency_stop
    if _emergency_stop:
        return
    _emergency_stop = True
    print("\n[EMERGENCY STOP] Touch sensor pressed — halting all motors.")
    try:
        LEFT_MOTOR.set_power(0);  RIGHT_MOTOR.set_power(0)
        CONVEYOR.set_power(0)
        rotate_sensor_to(-90)
        ROTATING_MOTOR.set_power(0)
    except Exception as e:
        print(f"[emergency] motor stop error: {e}")
    os._exit(1)

def _emergency_monitor():
    while True:
        if _touch_pressed():
            emergency_stop()
        time.sleep(0.02)

threading.Thread(target=_emergency_monitor, daemon=True).start()
print("[emergency] Touch sensor monitor active.")

# --------------------------------------------------------------------------
# ULTRASONIC HELPERS
# --------------------------------------------------------------------------
def us_distance_cm():
    for _ in range(5):
        val = US_SENSOR.get_value()
        if val is not None:
            return val[0] if isinstance(val, (list, tuple)) else float(val)
        busy_sleep(0.02)
    return None

def _us_avg(n=US_SAMPLES):
    readings = []
    for _ in range(n):
        v = us_distance_cm()
        if v is not None:
            readings.append(v)
    if not readings:
        return None
    if len(readings) >= 3:
        readings = sorted(readings)[1:-1]
    return sum(readings) / len(readings)

# --------------------------------------------------------------------------
# CHECK POSITION X
# --------------------------------------------------------------------------
def check_position_x(target_x: float):
    print(f"[check_position_x] target={target_x:.2f} cm")
    rotate_sensor_to(0)
    busy_sleep(0.2)

    while True:
        x_now = _us_avg()
        if x_now is None:
            print("  [check_position_x] sensor read failed — retrying")
            busy_sleep(0.2)
            continue

        busy_sleep(0.5)
        x_error = x_now - target_x
        print(f"  [check_position_x] x_now={x_now:.2f}  target={target_x:.2f}  error={x_error:+.2f}")

        if abs(x_error) <= X_TOLERANCE:
            print(f"  [check_position_x] reached target ({x_now:.2f} cm)")
            break

        step = min(X_STEP_CM, abs(x_error))
        if x_error > 0:
            busy_sleep(0.3)
            drive_forward(step, us_verify=False)

        else:
            busy_sleep(0.3)
            drive_backward(step, us_verify=False)



# --------------------------------------------------------------------------
# MOTOR HELPERS
# --------------------------------------------------------------------------
def _brake_motors():
    LEFT_MOTOR.set_dps(0)
    RIGHT_MOTOR.set_dps(0)
    busy_sleep(0.05)

def cm_to_degrees(cm: float) -> float:
    return cm * 360.0 / WHEEL_CIRCUMFERENCE_CM

# --------------------------------------------------------------------------
# DRIVE FORWARD — gyro-corrected
# --------------------------------------------------------------------------
def drive_forward(distance_cm, wall_align=False, target_wall_cm=None, us_verify=True):
    if _touch_pressed():
        exit()
    us_before  = us_distance_cm() if us_verify else None
    target_deg = cm_to_degrees(distance_cm)
    right_sign = -1 if RIGHT_MOTOR_FLIPPED else 1
    target_hdg = _gyro_heading()

    LEFT_MOTOR.reset_encoder();  RIGHT_MOTOR.reset_encoder()
    LEFT_MOTOR.set_limits(dps=DRIVE_DPS)
    RIGHT_MOTOR.set_limits(dps=DRIVE_DPS)

    done    = threading.Event()
    dt      = 1.0 / DRIVE_CORRECTION_HZ
    barrier = threading.Barrier(2)

    def distance_watcher():
        barrier.wait()
        while not done.is_set():
            enc = LEFT_MOTOR.get_encoder()
            if enc is not None and abs(enc) >= target_deg:
                done.set(); return
            time.sleep(dt)

    def correction_loop():
        integral = 0.0; prev_error = 0.0
        barrier.wait()
        while not done.is_set():
            error      = _gyro_heading() - target_hdg
            integral  += error * dt
            derivative = (error - prev_error) / dt
            prev_error = error
            corr = DRIVE_FWD_KP * error + DRIVE_FWD_KI * integral + DRIVE_FWD_KD * derivative
            l = max(0, min(DRIVE_DPS, round(DRIVE_DPS - corr)))
            r = max(0, min(DRIVE_DPS, round(DRIVE_DPS + corr)))
            if abs(error) > 0.5:
                print(f"  [fwd] err={error:+.1f} corr={corr:+.1f} L={l} R={r}")
            LEFT_MOTOR.set_dps(l)
            RIGHT_MOTOR.set_dps(r * right_sign)
            time.sleep(dt)

    t_w = threading.Thread(target=distance_watcher)
    t_c = threading.Thread(target=correction_loop)
    t_w.start(); t_c.start()
    t_w.join();  t_c.join()
    _brake_motors()

    if us_verify and us_before is not None:
        _us_correct_and_verify("fwd", us_before, distance_cm, 1, wall_align, target_wall_cm)

# --------------------------------------------------------------------------
# DRIVE BACKWARD — gyro-corrected
# --------------------------------------------------------------------------
def drive_backward(distance_cm, wall_align=False, target_wall_cm=None, us_verify=True):
    if _touch_pressed():
        exit()
    us_before  = us_distance_cm() if us_verify else None
    target_deg = cm_to_degrees(distance_cm)
    right_sign = -1 if RIGHT_MOTOR_FLIPPED else 1
    target_hdg = _gyro_heading()

    LEFT_MOTOR.reset_encoder();  RIGHT_MOTOR.reset_encoder()
    LEFT_MOTOR.set_limits(dps=DRIVE_DPS)
    RIGHT_MOTOR.set_limits(dps=DRIVE_DPS)

    done    = threading.Event()
    dt      = 1.0 / DRIVE_CORRECTION_HZ
    barrier = threading.Barrier(2)

    def distance_watcher():
        barrier.wait()
        while not done.is_set():
            enc = LEFT_MOTOR.get_encoder()
            if enc is not None and abs(enc) >= target_deg:
                done.set(); return
            time.sleep(dt)

    def correction_loop():
        integral = 0.0; prev_error = 0.0
        barrier.wait()
        while not done.is_set():
            error      = _gyro_heading() - target_hdg
            integral  += error * dt
            derivative = (error - prev_error) / dt
            prev_error = error
            corr = DRIVE_BWD_KP * error + DRIVE_BWD_KI * integral + DRIVE_BWD_KD * derivative
            l = min(0, max(-DRIVE_DPS, round(-DRIVE_DPS - corr)))
            r = min(0, max(-DRIVE_DPS, round(-DRIVE_DPS + corr)))
            if abs(error) > 0.5:
                print(f"  [bwd] err={error:+.1f} corr={corr:+.1f} L={l} R={r}")
            LEFT_MOTOR.set_dps(l)
            RIGHT_MOTOR.set_dps(r * right_sign)
            time.sleep(dt)

    t_w = threading.Thread(target=distance_watcher)
    t_c = threading.Thread(target=correction_loop)
    t_w.start(); t_c.start()
    t_w.join();  t_c.join()
    _brake_motors()

    if us_verify and us_before is not None:
        _us_correct_and_verify("bwd", us_before, distance_cm, -1, wall_align, target_wall_cm)

# --------------------------------------------------------------------------
# ULTRASONIC VERIFICATION & CORRECTION
# --------------------------------------------------------------------------
def _us_verify(label, us_before, us_after, distance_cm, sign):
    if us_before is None or us_after is None:
        return True, 0.0
    actual = (us_before - us_after) if sign == 1 else (us_after - us_before)
    diff   = actual - distance_cm
    ok     = abs(diff) <= US_VERIFY_TOLERANCE_CM
    fix    = -diff if not ok else 0.0
    print(f"[{label}] {'OK' if ok else 'ADJUSTING'}  wall={actual:.2f}  exp={distance_cm:.2f}  diff={diff:+.2f}  fix={fix:+.2f}")
    return ok, fix

def _us_correct_and_verify(label, us_before, distance_cm, sign, wall_align, target_wall_cm):
    for attempt in range(US_CORRECT_MAX_RETRIES + 1):
        us_now = us_distance_cm()
        ok, fix = _us_verify(f"{label}[chk{attempt}]", us_before, us_now, distance_cm, sign)
        if ok:
            return True
        if attempt == US_CORRECT_MAX_RETRIES:
            print(f"[{label}] gave up."); return False
        nudge_sign = sign if fix > 0 else -sign
        print(f"[{label}] nudge {attempt+1}: {fix:+.2f} cm")
        if nudge_sign == 1:
            drive_forward(abs(fix), us_verify=False)
        else:
            drive_backward(abs(fix), us_verify=False)
    return False

# --------------------------------------------------------------------------
# ALIGN — PID with anti-windup + min-power floor + consecutive-reads stop
#
# Why tolerance=0 breaks:
#   The gyro returns integers. The robot overshoots by 1 deg, the PID pushes
#   back, overshoots the other way, repeats forever. The integral accumulates
#   during this hunting and then dumps a big kick on the next turn.
#
# Fix — three things together:
#   1. INTEGRAL_CAP: clamps how much integral can build up so windup never
#      causes a big overshoot kick.
#   2. MIN_POWER floor: on a weak battery the PID near the target outputs
#      power 2-3 which doesn't overcome static friction — robot sits still,
#      integral winds up, then lurches. Min floor keeps it moving.
#   3. CONFIRM_READS consecutive-reads stop: instead of stopping the moment
#      error==0 (which the gyro skips over), we require N consecutive reads
#      of error==0 before stopping. This gives you the zero-tolerance
#      behaviour you want without the infinite hunt.
# --------------------------------------------------------------------------
ALIGN_KP           = 2.0
ALIGN_KI           = 0.01
ALIGN_KD           = 0.5
ALIGN_MAX_POWER    = 40
ALIGN_MIN_POWER    = 8
ALIGN_INTEGRAL_CAP = 8.0
ALIGN_CONFIRM_READS = 3

R_ALIGN_KP            = 4.5
R_ALIGN_KI            = 0.47
R_ALIGN_KD            = 0.3
R_ALIGN_MAX_POWER     = 25
R_ALIGN_MIN_POWER     = 8
R_ALIGN_INTEGRAL_CAP  = 12.0
R_ALIGN_CONFIRM_READS = 3


def align(degrees):
    target      = INITIAL_GYRO + degrees
    integral    = 0.0
    prev_error  = 0.0
    dt          = 0.02
    zero_streak = 0

    while True:
        cur   = GYRO_SENSOR.get_abs_measure() or 0.0
        error = cur - target
        print(f"[align]   cur={cur:.1f}  target={target:.1f}  err={error:+.1f}")

        if error == 0:
            zero_streak += 1
            if zero_streak >= ALIGN_CONFIRM_READS:
                LEFT_MOTOR.set_power(0)
                RIGHT_MOTOR.set_power(0)
                break
        else:
            zero_streak = 0

        # reset integral when error crosses zero — prevents windup oscillation
        if error != 0 and prev_error != 0 and (error > 0) != (prev_error > 0):
            integral = 0.0

        integral = max(-ALIGN_INTEGRAL_CAP,
                       min(ALIGN_INTEGRAL_CAP, integral + error * dt))
        derivative = (error - prev_error) / dt
        prev_error = error

        raw_power = ALIGN_KP * error + ALIGN_KI * integral + ALIGN_KD * derivative

        # taper min power: full min at error>=2, scales to 0 at error=0
        # this prevents the motor from hammering at full min power on error=1
        taper     = min(1.0, abs(error) / 2.0)
        min_p     = int(ALIGN_MIN_POWER * taper)

        if raw_power > 0:
            power = max(min_p,  min(ALIGN_MAX_POWER,  int(raw_power)))
        elif raw_power < 0:
            power = min(-min_p, max(-ALIGN_MAX_POWER, int(raw_power)))
        else:
            power = 0

        LEFT_MOTOR.set_power(-power)
        RIGHT_MOTOR.set_power(power)

        if _touch_pressed():
            emergency_stop()
        busy_sleep(dt)


def r_align(degrees):
    target      = INITIAL_GYRO + degrees
    integral    = 0.0
    prev_error  = 0.0
    dt          = 0.02
    zero_streak = 0

    while not _touch_pressed():
        cur   = GYRO_SENSOR.get_abs_measure() or 0.0
        error = cur - target
        print(f"[r_align] cur={cur:.1f}  target={target:.1f}  err={error:+.1f}")

        if error == 0:
            zero_streak += 1
            if zero_streak >= R_ALIGN_CONFIRM_READS:
                LEFT_MOTOR.set_power(0)
                RIGHT_MOTOR.set_power(0)
                break
        else:
            zero_streak = 0

        # reset integral on sign flip — stops the 0/1 oscillation loop
        if error != 0 and prev_error != 0 and (error > 0) != (prev_error > 0):
            integral = 0.0

        integral = max(-R_ALIGN_INTEGRAL_CAP,
                       min(R_ALIGN_INTEGRAL_CAP, integral + error * dt))
        derivative = (error - prev_error) / dt
        prev_error = error

        raw_power = R_ALIGN_KP * error + R_ALIGN_KI * integral + R_ALIGN_KD * derivative

        # adaptive cap from original
        if abs(error) > 7:
            cap = R_ALIGN_MAX_POWER
        elif abs(error) > 2:
            cap = max(int(abs(error) * 4), R_ALIGN_MIN_POWER)
        else:
            cap = max(int(abs(error) * 6), R_ALIGN_MIN_POWER)

        # taper min power near zero
        taper = min(1.0, abs(error) / 2.0)
        min_p = int(R_ALIGN_MIN_POWER * taper)

        if raw_power > 0:
            power = max(min_p,  min(cap,  int(raw_power)))
        elif raw_power < 0:
            power = min(-min_p, max(-cap, int(raw_power)))
        else:
            power = 0

        LEFT_MOTOR.set_power(-power)
        RIGHT_MOTOR.set_power(power)

        if _touch_pressed():
            emergency_stop()
        busy_sleep(dt)

# --------------------------------------------------------------------------
# CONVEYOR & ROTATING SENSOR
# --------------------------------------------------------------------------
def pickup_brick():
    CONVEYOR.set_position_relative(175)

def throw_brick():
    CONVEYOR.set_position_relative(-215)


_sensor_logical_pos = 0

def rotate_sensor_to(logical_position):
    global _sensor_logical_pos
    delta = ((logical_position - _sensor_logical_pos) * SENSOR_TURN_SCALE)
    if abs(delta) < 1:
        return
    ROTATING_MOTOR.set_limits(dps=ROTATING_MOTOR_SPEED)
    ROTATING_MOTOR.set_position(int(delta))
    busy_sleep(0.25)
    ROTATING_MOTOR.wait_is_stopped()
    busy_sleep(0.15)
    _sensor_logical_pos = logical_position


def roomnav_start():
    global _roomnav_active
    _roomnav_active = True
    ROTATING_MOTOR.set_limits(dps=ROTATING_MOTOR_SPEED)
    ROTATING_MOTOR.reset_encoder()
    busy_sleep(0.2)
    ROTATING_MOTOR.set_position(0)
    busy_sleep(0.3)
    ROTATING_MOTOR.wait_is_stopped()
    busy_sleep(0.2)

def roomnav_sensor_to(scan_angle):
    if not _roomnav_active:
        roomnav_start()
    relative_angle = scan_angle - ROOMNAV_CENTER
    motor_target   = relative_angle * SENSOR_TURN_SCALE
    print(f"[roomnav_sensor_to] scan={scan_angle} rel={relative_angle} target={motor_target}")
    ROTATING_MOTOR.set_limits(dps=ROTATING_MOTOR_SPEED)
    ROTATING_MOTOR.set_position(int(motor_target))
    busy_sleep(0.3)
    ROTATING_MOTOR.wait_is_stopped()
    busy_sleep(0.15)

def roomnav_end():
    global _roomnav_active
    ROTATING_MOTOR.set_limits(dps=ROTATING_MOTOR_SPEED)
    ROTATING_MOTOR.set_position(0)
    busy_sleep(0.3)
    ROTATING_MOTOR.wait_is_stopped()
    busy_sleep(0.2)
    _roomnav_active = False

def roomnav_sensor_begin():
    roomnav_sensor_to(0); busy_sleep(0.2)

def roomnav_sensor_end():
    roomnav_sensor_to(0); busy_sleep(0.2)

def roomnav_sync_back_to_normal():
    global _sensor_logical_pos
    ROTATING_MOTOR.set_limits(dps=ROTATING_MOTOR_SPEED)
    motor_target = MOTOR_HOME_OFFSET + 0 * SENSOR_TURN_SCALE
    ROTATING_MOTOR.set_position(int(motor_target))
    busy_sleep(0.3)
    ROTATING_MOTOR.wait_is_stopped()
    busy_sleep(0.15)
    _sensor_logical_pos = 0

def rotate_sensor_relative(delta_degrees):
    ROTATING_MOTOR.set_limits(dps=ROTATING_MOTOR_SPEED)
    ROTATING_MOTOR.set_position_relative(delta_degrees)
    busy_sleep(0.3)
    ROTATING_MOTOR.wait_is_stopped()

# --------------------------------------------------------------------------
# COLOR SAMPLING
# --------------------------------------------------------------------------
def sample_color():
    for _attempt in range(3):
        r_sum = g_sum = b_sum = 0.0; valid = 0
        for _ in range(COLOR_SAMPLES):
            rgb = COLOR_SENSOR.get_rgb()
            if rgb is None or None in rgb: continue
            r_sum += rgb[0]; g_sum += rgb[1]; b_sum += rgb[2]; valid += 1
        if valid == 0: busy_sleep(0.05); continue
        total = (r_sum + g_sum + b_sum) / valid
        if total == 0.0: busy_sleep(0.05); continue
        return [r_sum/valid/total, g_sum/valid/total, b_sum/valid/total]
    return None

def euclidean_distance(r, g, b, centroid):
    cr, cg, cb = centroid
    return math.sqrt((r-cr)**2 + (g-cg)**2 + (b-cb)**2)

def identify_color():
    rgb = sample_color()
    if rgb is None: print("  [color] unresponsive, default yellow"); return "yellow"
    r, g, b = rgb
    best_color, best_dist = None, float("inf")
    for name, centroid in COLOR_CENTROIDS.items():
        dist = euclidean_distance(r, g, b, centroid)
        print(f"  [color] {name:6s}: {dist:.4f}")
        if dist < best_dist: best_dist = dist; best_color = name
    print(f"  [color] -> {best_color}  ({best_dist:.4f})")
    return best_color

def sweep_and_detect_roomnav():
    roomnav_start()
    for angle in ROOMNAV_SWEEP_POSITIONS:
        roomnav_sensor_to(angle)
        busy_sleep(0.2)
        detected = identify_color()
        print(f"[roomnav scan] angle={angle} detected={detected}")
        if detected == "red":
            roomnav_end(); return "red", angle
        if detected == "green":
            roomnav_end(); return "green", angle
    roomnav_end()
    return None, ROOMNAV_CENTER

def _forward_distance_for_angle_roomnav(sensor_angle):
    frac = max(0.0, 1.0 - abs(sensor_angle - ROOMNAV_CENTER) / 90.0)
    return SWEEP_CREEP_MIN_CM + (SWEEP_CREEP_MAX_CM - SWEEP_CREEP_MIN_CM) * frac + 3.0

def _forward_distance_for_angle(sensor_angle):
    frac = max(0.0, 1.0 - abs(sensor_angle) / 90.0)
    return SWEEP_CREEP_MIN_CM + (SWEEP_CREEP_MAX_CM - SWEEP_CREEP_MIN_CM) * frac + 3.0

# --------------------------------------------------------------------------
# ROOM NAVIGATION
# --------------------------------------------------------------------------
def room_navigation(align_deg):
    global GREEN_COUNT
    if GREEN_COUNT >= 2:
        return
    forward_const = 0
    forward_cm    = 5.0

    while forward_cm * forward_const < 32:
        print(f"\n[room_nav] sweep #{forward_const+1}  total_fwd={forward_cm*forward_const:.1f} cm")
        color, sensor_angle = sweep_and_detect_roomnav()

        if color == "green":
            GREEN_COUNT += 1
            approach_cm    = _forward_distance_for_angle_roomnav(sensor_angle)
            POST_CM        = 4.5
            robot_rotation = ROOMNAV_CENTER - sensor_angle
            if abs(robot_rotation) > 0.5:
                print(f"\n[robot_rotation] rotating {robot_rotation:.1f}")
                r_align(align_deg + 0.3 * robot_rotation)
            if approach_cm > 0.01:
                drive_forward(approach_cm + 0.3, us_verify=False)
            drive_forward(POST_CM, us_verify=False)
            throw_brick(); SOUND1.play(); busy_sleep(0.5)
            drive_backward(POST_CM, us_verify=False)
            if approach_cm > 0.01:
                drive_backward(approach_cm + 0.3, us_verify=False)
            if abs(robot_rotation) > 0.5:
                r_align(align_deg)
            total_rev = forward_cm * forward_const
            if total_rev > 0.01:
                drive_backward(total_rev, us_verify=False)
            roomnav_sync_back_to_normal()
            print("  Done."); break

        elif color == "red":
            total_rev = forward_cm * forward_const
            if total_rev > 0.01:
                drive_backward(total_rev, us_verify=False)
            roomnav_sync_back_to_normal()
            print("  Done."); break

        else:
            drive_forward(forward_cm, us_verify=False)
            forward_const += 1

    if forward_cm * forward_const >= 32:
        drive_backward(forward_cm * forward_const, us_verify=False)

# --------------------------------------------------------------------------
# MAIN TASKS
# --------------------------------------------------------------------------
def MoveandCollectBricks():
    drive_forward(10, us_verify=False);    busy_sleep(0.1)
    drive_forward(1.5, us_verify=False);   busy_sleep(0.1)
    r_align(ALIGN_CST);                    busy_sleep(0.2)
    drive_forward(10, us_verify=False);    busy_sleep(0.1)
    drive_forward(2.5, us_verify=False);   busy_sleep(0.1)
    check_position_x(POS_VALUES[0]);       busy_sleep(0.1)
    r_align(ALIGN_CST * 2);                busy_sleep(0.2)
    drive_forward(10, us_verify=False);    busy_sleep(0.1)
    drive_forward(10.8, us_verify=False);  busy_sleep(0.1)
    pickup_brick();                        busy_sleep(1.5)
    drive_forward(6.2, us_verify=False);   busy_sleep(1)
    pickup_brick();                        busy_sleep(0.5)

def GoToRoom1():
    drive_backward(10, us_verify=False);   busy_sleep(0.1)
    drive_backward(10, us_verify=False);   busy_sleep(0.1)
    drive_backward(10, us_verify=False);   busy_sleep(0.1)
    r_align(ALIGN_CST * 3);               busy_sleep(0.2)
    drive_forward(10.2, us_verify=False);  busy_sleep(0.1)
    drive_forward(10.2, us_verify=False);  busy_sleep(0.1)
    drive_forward(6.5, us_verify=False);   busy_sleep(0.1)
    r_align(ALIGN_CST * 4);               busy_sleep(0.2)
    drive_forward(10, us_verify=False);    busy_sleep(0.1)
    drive_forward(10, us_verify=False);    busy_sleep(0.1)
    drive_forward(10, us_verify=False);    busy_sleep(0.1)
    drive_forward(1, us_verify=False);     busy_sleep(0.1)

def GoFromRoom1toRoom2():
    drive_backward(27, us_verify=False);   busy_sleep(0.1)
    r_align(ALIGN_CST * 4.222);           busy_sleep(0.1)
    drive_forward(12, us_verify=False);    busy_sleep(0.1)
    r_align(ALIGN_CST * 4.44444);         busy_sleep(0.1)
    drive_forward(5, us_verify=False);     busy_sleep(0.1)
    r_align(ALIGN_CST * 5);               busy_sleep(0.1)
    drive_forward(38.5, us_verify=False);  busy_sleep(0.1)
    r_align(ALIGN_CST * 4);               busy_sleep(0.1)
    drive_forward(8, us_verify=False);     busy_sleep(0.1)

def GoFromRoom2toRoom3():
    drive_backward(10, us_verify=False);   busy_sleep(0.1)
    r_align(ALIGN_CST * 5);               busy_sleep(0.1)
    drive_forward(21, us_verify=False);    busy_sleep(0.1)
    r_align(ALIGN_CST * 6);               busy_sleep(0.1)
    drive_forward(11, us_verify=False);    busy_sleep(0.1)

def GoFromRoom3toRoom4():
    drive_backward(10, us_verify=False);   busy_sleep(0.1)
    r_align(ALIGN_CST * 5);               busy_sleep(0.2)
    drive_forward(15, us_verify=False);    busy_sleep(0.1)
    r_align(ALIGN_CST * 6);               busy_sleep(0.2)
    drive_forward(6, us_verify=False);     busy_sleep(0.1)

def GoFromRoom4toRoom5():
    drive_backward(6, us_verify=False);    busy_sleep(0.2)
    r_align(ALIGN_CST * 5);               busy_sleep(0.2)
    drive_forward(10.5, us_verify=False);  busy_sleep(0.1)
    r_align(ALIGN_CST * 6);               busy_sleep(0.2)
    drive_forward(8, us_verify=False);     busy_sleep(0.1)

def Room5ToPharmacy():
    drive_backward(19, us_verify=False);   busy_sleep(0.1)
    r_align(ALIGN_CST * 6.222);           busy_sleep(0.2)
    drive_forward(10, us_verify=False);    busy_sleep(0.1)
    r_align(ALIGN_CST * 6.444);           busy_sleep(0.2)
    drive_forward(5, us_verify=False);     busy_sleep(0.1)
    r_align(ALIGN_CST * 7);               busy_sleep(0.2)
    drive_forward(72, us_verify=False);    busy_sleep(0.1)
    r_align(ALIGN_CST * 6);               busy_sleep(0.2)
    drive_forward(53, us_verify=False);    busy_sleep(0.1)

# --------------------------------------------------------------------------
# ENTRY POINT
# --------------------------------------------------------------------------
if __name__ == "__main__":
    init_gyro_zero()
    while not _touch_pressed():
        rotate_sensor_to(-90)
        busy_sleep(0.1)
        MoveandCollectBricks()
        GoToRoom1()
        busy_sleep(0.1)
        rotate_sensor_to(-90)
        busy_sleep(0.1)
        room_navigation(360)
        GoFromRoom1toRoom2()
        rotate_sensor_to(-90)
        room_navigation(360)
        GoFromRoom2toRoom3()
        rotate_sensor_to(-90)
        room_navigation(540)
        GoFromRoom3toRoom4()
        rotate_sensor_to(-90)
        room_navigation(540)
        GoFromRoom4toRoom5()
        rotate_sensor_to(-90)
        room_navigation(540)
        rotate_sensor_to(-90)
        Room5ToPharmacy()