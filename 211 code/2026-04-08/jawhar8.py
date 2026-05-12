"""
Encoder + gyro robot navigation.
- Drive forward/backward with gyro PID correction.
- align() / r_align() with tolerance-based stop (not == 0).
- check_position_xy() reads ultrasonic at 0 and 90 deg for X/Y position.
- check_position_x() drives until side wall matches target distance.
- Touch sensor emergency stop.
"""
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

# --------------------------------------------------------------------------
# DRIVE SPEEDS
# --------------------------------------------------------------------------
DRIVE_DPS = 200
TURN_DPS  = 200

# --------------------------------------------------------------------------
# GYRO DRIVE CORRECTION — FORWARD
# --------------------------------------------------------------------------
DRIVE_FWD_KP = 20.0
DRIVE_FWD_KI = 0.1
DRIVE_FWD_KD = 2.0

# --------------------------------------------------------------------------
# GYRO DRIVE CORRECTION — BACKWARD
# --------------------------------------------------------------------------
DRIVE_BWD_KP = 1.2
DRIVE_BWD_KI = 5.0
DRIVE_BWD_KD = 0.0

DRIVE_CORRECTION_HZ = 50

# --------------------------------------------------------------------------
# ULTRASONIC
# --------------------------------------------------------------------------
US_VERIFY_TOLERANCE_CM = 0.3
US_CORRECT_MAX_RETRIES = 3
US_SAMPLES             = 5

# --------------------------------------------------------------------------
# CHECK POSITION X
# --------------------------------------------------------------------------
X_TOLERANCE = 1.0    # cm — stop when within this band of target_x
X_STEP_CM   = 2.0    # cm — max drive step per iteration

# --------------------------------------------------------------------------
# OTHER
# --------------------------------------------------------------------------
MOTOR_HOME_OFFSET    = -120
MEASUREMENT_NB       = 8
SWEEP_ANGLE          = 30
ROTATING_MOTOR_SPEED = 150
SWEEP_CENTRE_ANGLE   = 90.0
SWEEP_CREEP_MAX_CM   = 5.0
SWEEP_CREEP_MIN_CM   = 1.0
SWEEP_POSITIONS      = [-90, -75, -60, -45, -30, -15, 0, 15, 30, 45, 60, 75, 90]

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
    """Reset gyro hardware so it reads 0 at the current orientation."""
    global INITIAL_GYRO
    GYRO_SENSOR.reset_measure()
    busy_sleep(1.0)
    INITIAL_GYRO = 0.0
    print(f"[gyro] reset — now reads {GYRO_SENSOR.get_abs_measure():.1f} deg")

def _gyro_heading() -> float:
    """Current absolute heading directly from gyro (already 0-based)."""
    return GYRO_SENSOR.get_abs_measure() or 0.0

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
        CONVEYOR.set_power(0);    ROTATING_MOTOR.set_power(0)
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
    """Trimmed mean of n ultrasonic readings."""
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
# CHECK POSITION X Y
# --------------------------------------------------------------------------
def check_position_xy():
    """
    Read the robot's X and Y wall distances using the rotating ultrasonic sensor.
    Returns (y_cm, x_cm):
      y_cm  distance to front wall  (sensor facing 0 deg)
      x_cm  distance to side wall   (sensor facing 90 deg)
    """
    rotate_sensor_to(0)
    busy_sleep(0.2)
    y_cm = _us_avg()
    print(f"[position] Y (front) = {y_cm:.2f} cm" if y_cm is not None
          else "[position] Y read failed")

    rotate_sensor_to(90)
    busy_sleep(0.2)
    x_cm = _us_avg()
    print(f"[position] X (side)  = {x_cm:.2f} cm" if x_cm is not None
          else "[position] X read failed")

    rotate_sensor_to(0)
    return y_cm, x_cm

# --------------------------------------------------------------------------
# CHECK POSITION X
#
# Rotates the sensor to 90 deg to sample the side wall distance.
# Compares the reading to target_x.
# If too far  → drive_forward  (robot moves toward side wall)
# If too close → drive_backward (robot moves away from side wall)
# Repeats until within X_TOLERANCE.
# The robot heading does NOT change — no align() calls.
# --------------------------------------------------------------------------
def check_position_x(target_x: float):
    """
    Drive forward or backward until the side ultrasonic reading matches target_x.

    The sensor rotates to 90 deg to read the side wall.
    The robot drives along its current heading (no turning).

      target_x < current reading  →  drive_forward  (closer to side wall)
      target_x > current reading  →  drive_backward (away from side wall)

    Stops when |reading - target_x| <= X_TOLERANCE.
    Leaves the sensor pointing at 90 deg — rotate_sensor_to(0) after if needed.

    Example:
      check_position_x(15)  # drive until side wall is 15 cm away
    """
    print(f"[check_position_x] target={target_x:.2f} cm")

    while True:
        rotate_sensor_to(90)
        busy_sleep(0.2)
        x_now = _us_avg()

        if x_now is None:
            print("  [check_position_x] sensor read failed — retrying")
            busy_sleep(0.2)
            continue

        x_error = x_now - target_x
        print(f"  [check_position_x] x_now={x_now:.2f}  target={target_x:.2f}  error={x_error:+.2f}")

        if abs(x_error) <= X_TOLERANCE:
            print(f"  [check_position_x] reached target ({x_now:.2f} cm)")
            break

        step = min(X_STEP_CM, abs(x_error))

        if x_error > 0:
            drive_forward(step, us_verify=False)
        else:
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
# ENCODER WAIT
# --------------------------------------------------------------------------
def wait_for_encoders(target_l, target_r, tolerance=5.0, timeout=10.0):
    start = time.time()
    while time.time() - start < timeout:
        l = LEFT_MOTOR.get_encoder()
        r = RIGHT_MOTOR.get_encoder()
        if l is None or r is None:
            time.sleep(0.01); continue
        if abs(l - target_l) < tolerance and abs(r - target_r) < tolerance:
            break
        time.sleep(0.01)
    time.sleep(0.05)

# --------------------------------------------------------------------------
# TURN IN PLACE  (encoder-based)
# --------------------------------------------------------------------------
def turn_in_place(angle_deg):
    """Positive = turn left, negative = turn right."""
    arc_cm    = (abs(angle_deg) / 360.0) * math.pi * AXLE_WIDTH_CM
    motor_deg = (arc_cm / WHEEL_CIRCUMFERENCE_CM) * 360.0
    direction = 1 if angle_deg > 0 else -1
    l_tgt = -direction * motor_deg
    r_tgt =  direction * motor_deg
    LEFT_MOTOR.set_limits(dps=TURN_DPS);  RIGHT_MOTOR.set_limits(dps=TURN_DPS)
    LEFT_MOTOR.reset_encoder();           RIGHT_MOTOR.reset_encoder()
    LEFT_MOTOR.set_position(l_tgt);       RIGHT_MOTOR.set_position(r_tgt)
    wait_for_encoders(l_tgt, r_tgt)
    _brake_motors()

# --------------------------------------------------------------------------
# DRIVE FORWARD  — gyro-corrected
# --------------------------------------------------------------------------
def drive_forward(distance_cm, wall_align=False, target_wall_cm=None, us_verify=True):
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
# DRIVE BACKWARD  — gyro-corrected
# --------------------------------------------------------------------------
def drive_backward(distance_cm, wall_align=False, target_wall_cm=None, us_verify=True):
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
# ALIGN  — PID with anti-windup, deadband, and min-power floor
#
# Problems solved:
#   TOLERANCE=0   → gyro is integer, robot hunts forever skipping the target.
#                   Fixed: DEADBAND (1 deg) cuts motors when close enough.
#   Integral windup → weak battery = slow response = integral keeps growing =
#                   overshoot when power finally kicks in.
#                   Fixed: INTEGRAL_CAP clamps the integral contribution.
#   Battery inconsistency → MIN_POWER ensures the motors always move even
#                   on a weak battery, instead of outputting power too low
#                   to overcome static friction.
#
# Tuning (in order):
#   1. Set KI=0, KD=0. Raise KP until it just starts oscillating, back off 20%.
#   2. Add KD (~0.3) to damp the final oscillation.
#   3. Only add KI if the robot consistently stops 1-2 deg short.
#      Keep KI very small (0.01-0.05) and set INTEGRAL_CAP = 5-10.
# --------------------------------------------------------------------------
ALIGN_KP           = 2.0    # proportional gain
ALIGN_KI           = 0.01   # integral — keep small, use INTEGRAL_CAP
ALIGN_KD           = 0.5    # derivative — damps overshoot
ALIGN_DEADBAND     = 0.5    # deg — motors cut when within this band
ALIGN_MAX_POWER    = 40     # max motor power
ALIGN_MIN_POWER    = 8      # min motor power — overcomes static friction on weak battery
ALIGN_INTEGRAL_CAP = 10.0   # clamps integral term to prevent windup

R_ALIGN_KP           = 4.5
R_ALIGN_KI           = 0.45
R_ALIGN_KD           = 0.3
R_ALIGN_DEADBAND     = 2
R_ALIGN_MAX_POWER    = 72
R_ALIGN_MIN_POWER    = 10
R_ALIGN_INTEGRAL_CAP = 15.0


def align(degrees):
    """
    Rotate to an absolute heading. degrees is the direct gyro target —
    no offset needed since the gyro already reads from physical zero.
    """
    target     = degrees
    integral   = 0.0
    prev_error = 0.0
    dt         = 0.02

    while True:
        cur   = GYRO_SENSOR.get_abs_measure() or 0.0
        error = cur - target
        print(f"[align]   cur={cur:.1f}  target={target:.1f}  err={error:+.1f}")

        # deadband — cut motors and stop when close enough
        if abs(error) <= ALIGN_DEADBAND:
            LEFT_MOTOR.set_power(0)
            RIGHT_MOTOR.set_power(0)
            break

        # integral with anti-windup cap
        integral   = max(-ALIGN_INTEGRAL_CAP, min(ALIGN_INTEGRAL_CAP,
                         integral + error * dt))
        derivative = (error - prev_error) / dt
        prev_error = error

        raw_power = ALIGN_KP * error + ALIGN_KI * integral + ALIGN_KD * derivative
        # clamp to max, then enforce min so weak battery still moves the motors
        if raw_power > 0:
            power = max(ALIGN_MIN_POWER,  min(ALIGN_MAX_POWER,  int(raw_power)))
        else:
            power = min(-ALIGN_MIN_POWER, max(-ALIGN_MAX_POWER, int(raw_power)))

        LEFT_MOTOR.set_power(-power)
        RIGHT_MOTOR.set_power(power)

        if _touch_pressed():
            emergency_stop()
        busy_sleep(dt)


def r_align(degrees):
    """
    Faster, rougher version of align(). degrees is the direct gyro target.
    """
    target     = degrees
    integral   = 0.0
    prev_error = 0.0
    dt         = 0.02

    while True:
        cur   = GYRO_SENSOR.get_abs_measure() or 0.0
        error = cur - target
        print(f"[r_align] cur={cur:.1f}  target={target:.1f}  err={error:+.1f}")

        if abs(error) <= R_ALIGN_DEADBAND:
            LEFT_MOTOR.set_power(0)
            RIGHT_MOTOR.set_power(0)
            break

        integral   = max(-R_ALIGN_INTEGRAL_CAP, min(R_ALIGN_INTEGRAL_CAP,
                         integral + error * dt))
        derivative = (error - prev_error) / dt
        prev_error = error

        raw_power = R_ALIGN_KP * error + R_ALIGN_KI * integral + R_ALIGN_KD * derivative
        if raw_power > 0:
            power = max(R_ALIGN_MIN_POWER,  min(R_ALIGN_MAX_POWER,  int(raw_power)))
        else:
            power = min(-R_ALIGN_MIN_POWER, max(-R_ALIGN_MAX_POWER, int(raw_power)))

        LEFT_MOTOR.set_power(-power)
        RIGHT_MOTOR.set_power(power)

        if _touch_pressed():
            emergency_stop()
        busy_sleep(dt)


# --------------------------------------------------------------------------
# CONVEYOR & ROTATING SENSOR
# --------------------------------------------------------------------------
def pickup_brick():
    CONVEYOR.set_position_relative(185)

def throw_brick():
    CONVEYOR.set_position_relative(-225)

_sensor_logical_pos = 0   # tracks current logical position of the sensor

def _init_sensor_home():
    """
    Drive the sensor to the physical home position (MOTOR_HOME_OFFSET raw).
    Call once at startup so _sensor_logical_pos matches physical reality.
    Uses set_position (absolute) once — valid at startup when encoder = 0.
    """
    global _sensor_logical_pos
    ROTATING_MOTOR.set_limits(dps=ROTATING_MOTOR_SPEED)
    ROTATING_MOTOR.set_position(MOTOR_HOME_OFFSET)
    busy_sleep(0.5)
    ROTATING_MOTOR.wait_is_stopped()
    _sensor_logical_pos = 0


def rotate_sensor_to(logical_position):
    """
    Move the sensor to a logical position using set_position_relative.
    Computes the delta from the tracked current position so the motor
    always physically moves the correct amount regardless of where it is.
    """
    global _sensor_logical_pos
    delta = (logical_position - _sensor_logical_pos) * SENSOR_TURN_SCALE
    if abs(delta) < 1:
        return
    ROTATING_MOTOR.set_limits(dps=ROTATING_MOTOR_SPEED)
    ROTATING_MOTOR.set_position_relative(int(delta))
    busy_sleep(0.3)
    ROTATING_MOTOR.wait_is_stopped()
    busy_sleep(0.15)
    _sensor_logical_pos = logical_position


def rotate_sensor_relative(delta_degrees):
    global _sensor_logical_pos
    ROTATING_MOTOR.set_limits(dps=ROTATING_MOTOR_SPEED)
    ROTATING_MOTOR.set_position_relative(int(delta_degrees * SENSOR_TURN_SCALE))
    busy_sleep(0.3)
    ROTATING_MOTOR.wait_is_stopped()
    _sensor_logical_pos += delta_degrees   # keep tracker in sync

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

# --------------------------------------------------------------------------
# SWEEP AND DETECT
# --------------------------------------------------------------------------
def sweep_and_detect():
    # always drive to the start of the sweep range first regardless of
    # where the sensor was left by the previous call
    rotate_sensor_to(SWEEP_POSITIONS[0])
    busy_sleep(0.3)

    for angle in SWEEP_POSITIONS:
        rotate_sensor_to(angle)
        busy_sleep(0.2)   # doubled settle time — reduces false reads from vibration
        detected = identify_color()
        print(f"  scan at {angle:+}  -> {detected}")
        if detected == "red":   return "red",   angle
        if detected == "green": return "green", angle

    # return to centre so sensor is in a known position for the next call
    rotate_sensor_to(0)
    return None, 0

def _forward_distance_for_angle(sensor_angle):
    frac = max(0.0, 1.0 - abs(sensor_angle) / 90.0)
    return SWEEP_CREEP_MIN_CM + (SWEEP_CREEP_MAX_CM - SWEEP_CREEP_MIN_CM) * frac + 3.0

# --------------------------------------------------------------------------
# ROOM NAVIGATION
# --------------------------------------------------------------------------
def room_navigation():
    global GREEN_COUNT
    if GREEN_COUNT >= 2: return
    forward_const = 0; forward_cm = 3.0
    while True:
        print(f"\n[room_nav] sweep #{forward_const+1}  total_fwd={forward_cm*forward_const:.1f} cm")
        color, sensor_angle = sweep_and_detect()
        rotate_sensor_to(0)
        if color == "green":
            GREEN_COUNT += 1
            approach_cm    = _forward_distance_for_angle(sensor_angle)
            POST_CM        = 2.5
            robot_rotation = sensor_angle
            if abs(robot_rotation) > 0.5: turn_in_place(robot_rotation)
            if approach_cm > 0.01:        drive_forward(approach_cm + 0.3, us_verify=False)
            drive_forward(POST_CM, us_verify=False)
            rotate_sensor_to(0); throw_brick(); SOUND1.play(); busy_sleep(1.0)
            drive_backward(POST_CM, us_verify=False)
            if approach_cm > 0.01:        drive_backward(approach_cm + 0.3, us_verify=False)
            if abs(robot_rotation) > 0.5: turn_in_place(-robot_rotation)
            total_rev = forward_cm * forward_const
            if total_rev > 0.01:          drive_backward(total_rev, us_verify=False)
            print("  Done."); break
        elif color == "red":
            total_rev = forward_cm * forward_const
            if total_rev > 0.01: drive_backward(total_rev, us_verify=False); forward_const = 0
            print("  Done."); break
        else:
            drive_forward(forward_cm, us_verify=False); forward_const += 1

# --------------------------------------------------------------------------
# MAIN TASKS
# --------------------------------------------------------------------------
def MoveandCollectBricks():
    drive_forward(10, us_verify=False);  busy_sleep(0.1)
    drive_forward(1.5, us_verify=False); busy_sleep(0.1)
    r_align(90);                         busy_sleep(0.1)
    drive_forward(10, us_verify=False);  busy_sleep(0.1)
    drive_forward(3.7, us_verify=False); busy_sleep(0.1)
    r_align(180);                        busy_sleep(0.1)
    drive_forward(10, us_verify=False);  busy_sleep(0.1)
    drive_forward(11, us_verify=False);  busy_sleep(0.1)
    pickup_brick();                      busy_sleep(0.1)
    drive_forward(6, us_verify=False);   busy_sleep(0.1)
    pickup_brick();                      busy_sleep(0.1)
    r_align(180);                        busy_sleep(0.1)

def GoToRoom1():
    r_align(180);                         busy_sleep(0.1)
    drive_backward(10, us_verify=False);  busy_sleep(0.1)
    drive_backward(10, us_verify=False);  busy_sleep(0.1)
    drive_backward(10, us_verify=False);  busy_sleep(0.1)
    r_align(270);                         busy_sleep(0.1)
    drive_forward(10, us_verify=False);   busy_sleep(0.1)
    drive_forward(10, us_verify=False);   busy_sleep(0.1)
    drive_forward(7.2, us_verify=False)
    r_align(360);                         busy_sleep(0.1)
    drive_forward(10, us_verify=False);   busy_sleep(0.1)
    drive_forward(10, us_verify=False);   busy_sleep(0.1)
    drive_forward(10, us_verify=False);   busy_sleep(0.1)
    drive_forward(10, us_verify=False);   busy_sleep(0.1)

def GoFromRoom1toRoom2():
    drive_backward(28, us_verify=False); busy_sleep(0.1)
    r_align(380);                        busy_sleep(0.1)
    drive_forward(10, us_verify=False);  busy_sleep(0.1)
    r_align(400);                        busy_sleep(0.1)
    drive_forward(5, us_verify=False);   busy_sleep(0.1)
    r_align(450);                        busy_sleep(0.1)
    drive_forward(40, us_verify=False);  busy_sleep(0.1)
    r_align(360);                        busy_sleep(0.1)
    drive_forward(9, us_verify=False);   busy_sleep(0.1)

def GoFromRoom2toRoom3():
    drive_backward(19, us_verify=False); busy_sleep(0.2)
    turn_in_place(-90);                  busy_sleep(0.2)
    drive_forward(21, us_verify=False);  busy_sleep(0.2)
    turn_in_place(-90);                  busy_sleep(0.2)
    drive_forward(9, us_verify=False);   busy_sleep(0.2)

def GoFromRoom3toRoom4():
    drive_backward(6, us_verify=False);   busy_sleep(0.2)
    turn_in_place(90);                    busy_sleep(0.2)
    drive_forward(15, us_verify=False);   busy_sleep(0.2)
    turn_in_place(-90);                   busy_sleep(0.2)
    drive_forward(6, us_verify=False);    busy_sleep(0.2)

def GoFromRoom4toRoom5():
    drive_backward(6, us_verify=False);   busy_sleep(0.2)
    turn_in_place(90);                    busy_sleep(0.2)
    drive_forward(10.5, us_verify=False); busy_sleep(0.2)
    turn_in_place(-90);                   busy_sleep(0.2)
    drive_forward(6, us_verify=False);    busy_sleep(0.2)

def Room5ToPharmacy():
    drive_backward(19, us_verify=False); busy_sleep(0.1)
    turn_in_place(-30);                  busy_sleep(0.1)
    drive_forward(10, us_verify=False);  busy_sleep(0.1)
    turn_in_place(-30);                  busy_sleep(0.1)
    drive_forward(5, us_verify=False);   busy_sleep(0.1)
    turn_in_place(-30);                  busy_sleep(0.1)
    drive_forward(72, us_verify=False);  busy_sleep(0.1)
    turn_in_place(90);                   busy_sleep(0.1)
    drive_forward(43, us_verify=False);  busy_sleep(0.2)

# --------------------------------------------------------------------------
# ENTRY POINT
# --------------------------------------------------------------------------
if __name__ == "__main__":
    init_gyro_zero()
    _init_sensor_home()   # drive sensor to physical home so tracker is correct
    rotate_sensor_to(0)
    MoveandCollectBricks()
    GoToRoom1()
    room_navigation()
    GoFromRoom1toRoom2()
    room_navigation()
    GoFromRoom2toRoom3()
    room_navigation()
    GoFromRoom3toRoom4()
    room_navigation()
    GoFromRoom4toRoom5()
    room_navigation()
    Room5ToPharmacy()