"""
Simple gyro-aligned robot navigation.
- Drive forward/backward using wheel encoders
- Use gyro to align before/after drive
- Use gyro to correct turns after encoder turn
- Color sensor for brick detection
- Ultrasonic sensor for wall distance verification
"""

from utils.brick import (
    Motor, EV3ColorSensor, EV3UltrasonicSensor, EV3GyroSensor,
    TouchSensor, configure_ports, busy_sleep
)
import math
import threading
import time
import os

# --------------------------------------------------------------------------
# COLOR CALIBRATION
# --------------------------------------------------------------------------
GREEN_R_MEAN  = 0.433900
GREEN_G_MEAN  = 0.520179
GREEN_B_MEAN  = 0.045921

YELLOW_R_MEAN = 0.570138
YELLOW_G_MEAN = 0.368785
YELLOW_B_MEAN = 0.061077

RED_R_MEAN    = 0.896804
RED_G_MEAN    = 0.070061
RED_B_MEAN    = 0.033135

COLOR_CENTROIDS = {
    "red":    (RED_R_MEAN,    RED_G_MEAN,    RED_B_MEAN),
    "yellow": (YELLOW_R_MEAN, YELLOW_G_MEAN, YELLOW_B_MEAN),
    "green":  (GREEN_R_MEAN,  GREEN_G_MEAN,  GREEN_B_MEAN),
}

GREEN_COUNT = 0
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
# DRIVE SPEED
# --------------------------------------------------------------------------
DRIVE_DPS = 300
TURN_DPS  = 300

# --------------------------------------------------------------------------
# GYRO ALIGN SETTINGS
# --------------------------------------------------------------------------
GYRO_ZERO          = 0.0
CURRENT_HEADING    = 0.0
ALIGN_KP           = 2.8
ALIGN_MIN_DPS      = 70
ALIGN_MAX_DPS      = 180
ALIGN_TOL_DEG      = 1.5
ALIGN_TIMEOUT_SEC  = 2.5

# --------------------------------------------------------------------------
# ULTRASONIC
# --------------------------------------------------------------------------
US_VERIFY_TOLERANCE_CM = 0.3
US_CORRECT_MAX_RETRIES = 3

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

SWEEP_POSITIONS = [-90, -60, -30, 0, 30, 60, 90]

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

# Emergency stop using touch sensor on port 2
_emergency_stop = False

busy_sleep(3.0)
assert isinstance(TOUCH_SENSOR, TouchSensor), "TOUCH_SENSOR not on PORT_2."
assert isinstance(GYRO_SENSOR, EV3GyroSensor), "GYRO_SENSOR not on PORT_3."

# --------------------------------------------------------------------------
# BASIC HELPERS
# --------------------------------------------------------------------------
def clamp(x, lo, hi):
    return max(lo, min(hi, x))

def wrap_angle(a):
    while a > 180:
        a -= 360
    while a <= -180:
        a += 360
    return a

# --------------------------------------------------------------------------
# TOUCH / EMERGENCY STOP
# --------------------------------------------------------------------------
def _touch_pressed():
    try:
        val = TOUCH_SENSOR.get_value()
        if val is None:
            return False
        if isinstance(val, (list, tuple)):
            if len(val) == 0:
                return False
            val = val[0]
        return bool(val)
    except Exception as e:
        print(f"[emergency] touch read error: {e}")
        return False

def emergency_stop():
    global _emergency_stop
    if _emergency_stop:
        return
    _emergency_stop = True
    print("\n[EMERGENCY STOP] Touch sensor pressed – halting all motors.")
    try:
        LEFT_MOTOR.set_dps(0)
        RIGHT_MOTOR.set_dps(0)
        CONVEYOR.set_dps(0)
        ROTATING_MOTOR.set_dps(0)
    except Exception as e:
        print(f"[emergency] motor stop error: {e}")
    os._exit(1)

def _emergency_monitor():
    while True:
        if _touch_pressed():
            emergency_stop()
        time.sleep(0.02)

emergency_thread = threading.Thread(target=_emergency_monitor, daemon=True)
emergency_thread.start()
print("[emergency] Touch sensor monitor active – press to stop all motors and exit.")

# --------------------------------------------------------------------------
# GYRO
# --------------------------------------------------------------------------
def _gyro_abs():
    try:
        val = GYRO_SENSOR.get_abs_measure()
        if val is None:
            return 0.0
        if isinstance(val, (list, tuple)):
            if len(val) == 0:
                return 0.0
            val = val[0]
        return float(val)
    except Exception:
        return 0.0

def gyro_heading():
    return wrap_angle(_gyro_abs() - GYRO_ZERO)

def init_gyro():
    global GYRO_ZERO, CURRENT_HEADING

    try:
        GYRO_SENSOR.set_mode("abs")
    except Exception:
        pass

    busy_sleep(0.3)

    try:
        GYRO_SENSOR.reset_measure()
    except Exception:
        pass

    # Keep robot still here
    busy_sleep(1.7)

    samples = []
    for _ in range(10):
        samples.append(_gyro_abs())
        busy_sleep(0.03)

    if len(samples) == 0:
        GYRO_ZERO = 0.0
    else:
        GYRO_ZERO = sum(samples) / len(samples)

    CURRENT_HEADING = 0.0
    print(f"[gyro] zero = {GYRO_ZERO:.2f}")

def align_heading(target, tol=ALIGN_TOL_DEG, kp=ALIGN_KP,
                  min_dps=ALIGN_MIN_DPS, max_dps=ALIGN_MAX_DPS,
                  timeout=ALIGN_TIMEOUT_SEC):
    global CURRENT_HEADING

    target = wrap_angle(target)
    start = time.time()

    while time.time() - start < timeout:
        err = wrap_angle(target - gyro_heading())

        if abs(err) <= tol:
            break

        mag = clamp(abs(err) * kp, min_dps, max_dps)
        cmd = mag if err > 0 else -mag

        LEFT_MOTOR.set_dps(-cmd)
        RIGHT_MOTOR.set_dps(cmd)
        time.sleep(0.01)

    LEFT_MOTOR.set_dps(0)
    RIGHT_MOTOR.set_dps(0)
    busy_sleep(0.08)

    CURRENT_HEADING = gyro_heading()
    print(f"[align] target={target:.2f} actual={CURRENT_HEADING:.2f}")

# --------------------------------------------------------------------------
# ULTRASONIC
# --------------------------------------------------------------------------
def us_distance_cm():
    for _ in range(5):
        val = US_SENSOR.get_value()
        if val is not None:
            return val[0] if isinstance(val, (list, tuple)) else float(val)
        busy_sleep(0.02)
    return None

# --------------------------------------------------------------------------
# MOTOR HELPERS
# --------------------------------------------------------------------------
def _brake_motors():
    LEFT_MOTOR.set_dps(0)
    RIGHT_MOTOR.set_dps(0)
    busy_sleep(0.05)

def cm_to_degrees(cm: float) -> float:
    return (cm * 360.0 / WHEEL_CIRCUMFERENCE_CM)

# --------------------------------------------------------------------------
# ENCODER-BASED MOVEMENT + SIMPLE GYRO ALIGN
# --------------------------------------------------------------------------
def wait_for_encoders(target_l, target_r, tolerance=5.0, timeout=10.0):
    start = time.time()
    while time.time() - start < timeout:
        l = LEFT_MOTOR.get_encoder()
        r = RIGHT_MOTOR.get_encoder()
        if l is None or r is None:
            time.sleep(0.01)
            continue
        if abs(l - target_l) < tolerance and abs(r - target_r) < tolerance:
            break
        time.sleep(0.01)
    time.sleep(0.05)

def turn_in_place(angle_deg):
    """
    Encoder turn first, then gyro align.
    Positive angle = left, negative angle = right.
    """
    global CURRENT_HEADING

    target_heading = wrap_angle(CURRENT_HEADING + angle_deg)

    arc_cm = (abs(angle_deg) / 360.0) * math.pi * AXLE_WIDTH_CM
    motor_deg = (arc_cm / WHEEL_CIRCUMFERENCE_CM) * 360.0
    direction = 1 if angle_deg > 0 else -1
    left_target = -direction * motor_deg
    right_target = direction * motor_deg

    LEFT_MOTOR.set_limits(dps=TURN_DPS)
    RIGHT_MOTOR.set_limits(dps=TURN_DPS)
    LEFT_MOTOR.reset_encoder()
    RIGHT_MOTOR.reset_encoder()
    LEFT_MOTOR.set_position(left_target)
    RIGHT_MOTOR.set_position(right_target)
    wait_for_encoders(left_target, right_target)
    _brake_motors()

    align_heading(target_heading)

def drive_forward(distance_cm, wall_align=False, target_wall_cm=None, us_verify=True):
    """
    Simple method:
    - align to current heading before drive
    - encoder drive
    - align to same heading after drive
    """
    target_heading = CURRENT_HEADING
    align_heading(target_heading)

    us_before = us_distance_cm() if us_verify else None
    deg = cm_to_degrees(distance_cm)

    LEFT_MOTOR.set_limits(dps=DRIVE_DPS)
    RIGHT_MOTOR.set_limits(dps=DRIVE_DPS)
    LEFT_MOTOR.reset_encoder()
    RIGHT_MOTOR.reset_encoder()
    LEFT_MOTOR.set_position(deg)
    RIGHT_MOTOR.set_position(deg)
    wait_for_encoders(deg, deg)
    _brake_motors()

    align_heading(target_heading)

    if us_verify and us_before is not None:
        _us_correct_and_verify("fwd", us_before, distance_cm, 1, wall_align, target_wall_cm, track_xy=True)

def drive_backward(distance_cm, wall_align=False, target_wall_cm=None, us_verify=True):
    target_heading = CURRENT_HEADING
    align_heading(target_heading)

    us_before = us_distance_cm() if us_verify else None
    deg = cm_to_degrees(distance_cm)

    LEFT_MOTOR.set_limits(dps=DRIVE_DPS)
    RIGHT_MOTOR.set_limits(dps=DRIVE_DPS)
    LEFT_MOTOR.reset_encoder()
    RIGHT_MOTOR.reset_encoder()
    LEFT_MOTOR.set_position(-deg)
    RIGHT_MOTOR.set_position(-deg)
    wait_for_encoders(-deg, -deg)
    _brake_motors()

    align_heading(target_heading)

    if us_verify and us_before is not None:
        _us_correct_and_verify("bwd", us_before, distance_cm, -1, wall_align, target_wall_cm, track_xy=True)

# --------------------------------------------------------------------------
# ULTRASONIC VERIFICATION & CORRECTION
# --------------------------------------------------------------------------
def _us_verify(label, us_before, us_after, distance_cm, sign):
    if us_before is None or us_after is None:
        return True, 0.0

    actual = (us_before - us_after) if sign == 1 else (us_after - us_before)
    diff = actual - distance_cm
    ok = abs(diff) <= US_VERIFY_TOLERANCE_CM
    correction_cm = -diff if not ok else 0.0

    print(
        f"[{label}] {'OK' if ok else 'ADJUSTING'}  "
        f"wall={actual:.2f}  exp={distance_cm:.2f}  diff={diff:+.2f}  fix={correction_cm:+.2f}"
    )
    return ok, correction_cm

def _us_correct_and_verify(label, us_before, distance_cm, sign, wall_align, target_wall_cm, track_xy=False):
    total_nudge = 0.0

    for attempt in range(US_CORRECT_MAX_RETRIES + 1):
        us_now = us_distance_cm()
        ok, correction_cm = _us_verify(f"{label}[chk{attempt}]", us_before, us_now, distance_cm, sign)

        if ok:
            if track_xy:
                pass
            return True

        if attempt == US_CORRECT_MAX_RETRIES:
            print(f"[{label}] gave up.")
            return False

        nudge_abs = abs(correction_cm)
        nudge_sign = sign if correction_cm > 0 else -sign

        print(
            f"[{label}] nudge {attempt+1}: {correction_cm:+.2f} cm "
            f"({'fwd' if nudge_sign == 1 else 'bwd'})"
        )

        if nudge_sign == 1:
            drive_forward(nudge_abs, us_verify=False)
        else:
            drive_backward(nudge_abs, us_verify=False)

        total_nudge += nudge_sign * nudge_abs

    return False

# --------------------------------------------------------------------------
# CONVEYOR & ROTATING SENSOR
# --------------------------------------------------------------------------
def pickup_brick():
    CONVEYOR.set_position_relative(185)

def throw_brick():
    CONVEYOR.set_position_relative(-225)

def rotate_sensor_to(logical_position):
    ROTATING_MOTOR.set_limits(dps=ROTATING_MOTOR_SPEED)
    motor_target = MOTOR_HOME_OFFSET + logical_position * SENSOR_TURN_SCALE
    ROTATING_MOTOR.set_position(motor_target)
    busy_sleep(0.3)
    ROTATING_MOTOR.wait_is_stopped()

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
        r_sum = g_sum = b_sum = 0.0
        valid = 0

        for _ in range(COLOR_SAMPLES):
            rgb = COLOR_SENSOR.get_rgb()
            if rgb is None or None in rgb:
                continue
            r_sum += rgb[0]
            g_sum += rgb[1]
            b_sum += rgb[2]
            valid += 1

        if valid == 0:
            busy_sleep(0.05)
            continue

        r_avg = r_sum / valid
        g_avg = g_sum / valid
        b_avg = b_sum / valid
        total = r_avg + g_avg + b_avg

        if total == 0.0:
            busy_sleep(0.05)
            continue

        return [r_avg / total, g_avg / total, b_avg / total]

    return None

def euclidean_distance(r, g, b, centroid):
    cr, cg, cb = centroid
    return math.sqrt((r - cr) ** 2 + (g - cg) ** 2 + (b - cb) ** 2)

def identify_color():
    rgb = sample_color()
    if rgb is None:
        print("  [color] unresponsive, default yellow")
        return "yellow"

    r, g, b = rgb
    best_color = None
    best_distance = float("inf")

    for name, centroid in COLOR_CENTROIDS.items():
        dist = euclidean_distance(r, g, b, centroid)
        print(f"  [color] {name:6s}: {dist:.4f}")
        if dist < best_distance:
            best_distance = dist
            best_color = name

    print(f"  [color] -> {best_color}  ({best_distance:.4f})")
    return best_color

# --------------------------------------------------------------------------
# SWEEP AND DETECT
# --------------------------------------------------------------------------
def sweep_and_detect():
    rotate_sensor_to(-90)
    busy_sleep(0.2)

    for angle in SWEEP_POSITIONS:
        rotate_sensor_to(angle)
        busy_sleep(0.1)

        detected = identify_color()
        print(f"  scan at {angle:+}")

        if detected == "red":
            return "red", angle
        if detected == "green":
            return "green", angle

    rotate_sensor_to(0)
    return None, 0

def _forward_distance_for_angle(sensor_angle):
    frac = max(0.0, 1.0 - abs(sensor_angle) / 90.0)
    return SWEEP_CREEP_MIN_CM + (SWEEP_CREEP_MAX_CM - SWEEP_CREEP_MIN_CM) * frac + 3.0

def _forward_distance_for_angle_old(sensor_angle):
    first_angle = SWEEP_ANGLE
    last_angle = MEASUREMENT_NB * SWEEP_ANGLE
    half_range = min(abs(SWEEP_CENTRE_ANGLE - first_angle), abs(SWEEP_CENTRE_ANGLE - last_angle))
    if half_range == 0:
        return SWEEP_CREEP_MAX_CM
    frac = max(0.0, 1.0 - abs(sensor_angle - SWEEP_CENTRE_ANGLE) / half_range)
    return SWEEP_CREEP_MIN_CM + (SWEEP_CREEP_MAX_CM - SWEEP_CREEP_MIN_CM) * frac + 3.0

# --------------------------------------------------------------------------
# ROOM NAVIGATION
# --------------------------------------------------------------------------
def room_navigation():
    """
    Simple gyro-aligned room navigation.
    """
    global GREEN_COUNT

    if GREEN_COUNT >= 2:
        return

    start_heading = CURRENT_HEADING
    forward_const = 0
    forward_cm = 3.0

    while True:
        print(f"\n[room_nav] sweep #{forward_const + 1}  total_fwd={forward_cm * forward_const:.1f} cm")
        color, sensor_angle = sweep_and_detect()
        rotate_sensor_to(0)

        if color == "green":
            GREEN_COUNT += 1
            robot_rotation = sensor_angle
            approach_cm = _forward_distance_for_angle(sensor_angle)
            POST_CM = 2.5

            if abs(robot_rotation) > 0.5:
                turn_in_place(robot_rotation)

            if approach_cm > 0.01:
                drive_forward(approach_cm + 0.3, us_verify=False)

            drive_forward(POST_CM, us_verify=False)

            rotate_sensor_to(0)
            throw_brick()
            busy_sleep(1.0)

            drive_backward(POST_CM, us_verify=False)

            if approach_cm > 0.01:
                drive_backward(approach_cm + 0.3, us_verify=False)

            # go back to original room-nav heading
            align_heading(start_heading)

            total_rev = forward_cm * forward_const
            if total_rev > 0.01:
                drive_backward(total_rev, us_verify=False)

            align_heading(start_heading)

            print("  Done.")
            break

        elif color == "red":
            total_rev = forward_cm * forward_const
            if total_rev > 0.01:
                drive_backward(total_rev, us_verify=False)
                forward_const = 0

            align_heading(start_heading)

            print("  Done.")
            break

        else:
            drive_forward(forward_cm, us_verify=False)
            forward_const += 1

# --------------------------------------------------------------------------
# MAIN TASKS
# --------------------------------------------------------------------------
def MoveAndCollectBricks():
    drive_forward(11.5, us_verify=False)
    busy_sleep(0.1)
    turn_in_place(-90)

    drive_forward(13.7, us_verify=False)
    busy_sleep(0.1)
    turn_in_place(-90)
    busy_sleep(0.1)

    drive_forward(21, us_verify=False)
    busy_sleep(0.5)
    pickup_brick()
    busy_sleep(1)

    drive_forward(6.5, us_verify=False)
    busy_sleep(0.1)
    pickup_brick()
    busy_sleep(1)

def GoToRoom1():
    drive_backward(30, us_verify=False)
    busy_sleep(0.3)
    turn_in_place(-90)
    busy_sleep(0.1)

    drive_forward(27.2, us_verify=False)
    busy_sleep(0.1)
    turn_in_place(-90)
    busy_sleep(0.1)

    drive_forward(38, us_verify=False)

def GoFromRoom1toRoom2():
    drive_backward(19, us_verify=False)
    busy_sleep(0.1)
    turn_in_place(-30)
    busy_sleep(0.1)

    drive_forward(10, us_verify=False)
    busy_sleep(0.1)
    turn_in_place(-30)
    busy_sleep(0.1)

    drive_forward(5, us_verify=False)
    busy_sleep(0.1)
    turn_in_place(-30)
    busy_sleep(0.1)

    drive_forward(35, us_verify=False)
    busy_sleep(0.1)
    turn_in_place(90)
    busy_sleep(0.1)

    drive_forward(9, us_verify=False)
    busy_sleep(0.2)

def GoFromRoom2toRoom3():
    drive_backward(19, us_verify=False)
    busy_sleep(0.2)
    turn_in_place(-90)
    busy_sleep(0.2)

    drive_forward(21, us_verify=False)
    busy_sleep(0.2)
    turn_in_place(-90)
    busy_sleep(0.2)

    drive_forward(9, us_verify=False)
    busy_sleep(0.2)

def GoFromRoom3toRoom4():
    drive_backward(6, us_verify=False)
    busy_sleep(0.2)
    turn_in_place(90)
    busy_sleep(0.2)

    drive_forward(15, us_verify=False)
    busy_sleep(0.2)
    turn_in_place(-90)
    busy_sleep(0.2)

    drive_forward(6, us_verify=False)
    busy_sleep(0.2)

def GoFromRoom4toRoom5():
    drive_backward(6, us_verify=False)
    busy_sleep(0.2)
    turn_in_place(90)
    busy_sleep(0.2)

    drive_forward(10.5, us_verify=False)
    busy_sleep(0.2)
    turn_in_place(-90)
    busy_sleep(0.2)

    drive_forward(6, us_verify=False)
    busy_sleep(0.2)

def Room5ToPharmacy():
    drive_backward(19, us_verify=False)
    busy_sleep(0.1)
    turn_in_place(-30)
    busy_sleep(0.1)

    drive_forward(10, us_verify=False)
    busy_sleep(0.1)
    turn_in_place(-30)
    busy_sleep(0.1)

    drive_forward(5, us_verify=False)
    busy_sleep(0.1)
    turn_in_place(-30)
    busy_sleep(0.1)

    drive_forward(72, us_verify=False)
    busy_sleep(0.1)
    turn_in_place(90)
    busy_sleep(0.1)

    drive_forward(43, us_verify=False)
    busy_sleep(0.2)

# --------------------------------------------------------------------------
# MAIN
# --------------------------------------------------------------------------
if __name__ == "__main__":
    init_gyro()

    rotate_sensor_to(-90)
    busy_sleep(0.1)

    MoveAndCollectBricks()
    GoToRoom1()

    rotate_sensor_to(0)
    busy_sleep(0.1)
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