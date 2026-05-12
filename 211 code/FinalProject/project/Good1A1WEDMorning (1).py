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
DRIVE_DPS = 500
TURN_DPS  = 300

# --------------------------------------------------------------------------
# GYRO DRIVE CORRECTION — FORWARD
# --------------------------------------------------------------------------
DRIVE_FWD_KP = 40.0
DRIVE_FWD_KI = 10
DRIVE_FWD_KD = 4.0

# --------------------------------------------------------------------------
# GYRO DRIVE CORRECTION — BACKWARD
# --------------------------------------------------------------------------
DRIVE_BWD_KP = 2.4
DRIVE_BWD_KI = 15.0
DRIVE_BWD_KD = 0.0

DRIVE_CORRECTION_HZ = 50

# --------------------------------------------------------------------------
# ULTRASONIC
# --------------------------------------------------------------------------
US_VERIFY_TOLERANCE_CM = 0.5
US_CORRECT_MAX_RETRIES = 3
US_SAMPLES             = 5

# --------------------------------------------------------------------------
# CHECK POSITION X
# --------------------------------------------------------------------------
X_TOLERANCE = 0.5   # cm — stop when within this band of target_x
X_STEP_CM   = 0.3  # cm — max drive step per iteration
POS_VALUES  = [79.5, 12.9, 47.1, 60.8, 57.9, 48.3, 60.3, 39.3, 48.3, 60.4, 
               22.0, 48.3, 60.4, 14.4, 48.3, 60.5, 11.3]     
               # cm - list of positions to check
# --------------------------------------------------------------------------
# OTHER
# --------------------------------------------------------------------------
MOTOR_HOME_OFFSET    = -120
MEASUREMENT_NB       = 8
SWEEP_ANGLE          = 15
ROTATING_MOTOR_SPEED = 300
SWEEP_CENTRE_ANGLE   = 90.0
SWEEP_CREEP_MAX_CM   = 5.0
SWEEP_CREEP_MIN_CM   = 1.0
SWEEP_POSITIONS      = [75, 60, 45, 30, 15,180,165,150,135,120]

ROOMNAV_CENTER = -90

ROOMNAV_SWEEP_POSITIONS = [-75,-60,-45,-30,-15,0]
_roomnav_active = False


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
    """Snapshot the current gyro reading as the zero reference."""
    global INITIAL_GYRO
    GYRO_SENSOR.reset_measure()
    busy_sleep(1.0)
    INITIAL_GYRO = GYRO_SENSOR.get_abs_measure() or 0.0
    print(f"[gyro] zero set at raw={INITIAL_GYRO:.1f}")

def _gyro_heading() -> float:
    """Current heading relative to INITIAL_GYRO."""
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
    x_now = _us_avg()
    
    while x_now is None:
        print("  [check_position_x] sensor read failed — retrying")
        busy_sleep(0.2)
        x_now = _us_avg()

    rotate_sensor_to(0)
    busy_sleep(0.2)
    x_error = x_now - target_x
    while abs(x_error) >= X_TOLERANCE:
        x_now = _us_avg()
        busy_sleep(1.5)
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
            busy_sleep(0.5)
            drive_forward(step, us_verify=False)
        else:
            busy_sleep(0.5)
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
# ALIGN  — PID-based, fine
# --------------------------------------------------------------------------
ALIGN_KP        = 2.0
ALIGN_KI        = 0.01
ALIGN_KD        = 0.5
ALIGN_TOLERANCE = 0
ALIGN_MAX_POWER = 40

R_ALIGN_KP        = 4.5
R_ALIGN_KI        = 0.47
R_ALIGN_KD        = 0.3
R_ALIGN_TOLERANCE = 0.8
R_ALIGN_MAX_POWER = 20


def align(degrees):
    target     = INITIAL_GYRO + degrees
    integral   = 0.0
    prev_error = 0.0
    dt         = 0.02
    while True:
        cur   = GYRO_SENSOR.get_abs_measure() or 0.0
        error = cur - target
        print(f"[align]   cur={cur:.1f}  target={target:.1f}  err={error:+.1f}")
        if abs(error) <= ALIGN_TOLERANCE:
            LEFT_MOTOR.set_power(0); RIGHT_MOTOR.set_power(0)
            break
        integral  += error * dt
        derivative = (error - prev_error) / dt
        prev_error = error
        raw_power  = ALIGN_KP * error + ALIGN_KI * integral + ALIGN_KD * derivative
        power      = max(-ALIGN_MAX_POWER, min(ALIGN_MAX_POWER, int(raw_power)))
        LEFT_MOTOR.set_power(-power); RIGHT_MOTOR.set_power(power)
        if _touch_pressed():
            emergency_stop()
        busy_sleep(dt)


def r_align(degrees):
    target     = INITIAL_GYRO + degrees
    integral   = 0.0
    prev_error = 0.0
    dt         = 0.02
    while True:
        cur   = GYRO_SENSOR.get_abs_measure() or 0.0
        error = cur - target
        print(f"[r_align] cur={cur:.1f}  target={target:.1f}  err={error:+.1f}")
        if abs(error) <= R_ALIGN_TOLERANCE:
            LEFT_MOTOR.set_power(0); RIGHT_MOTOR.set_power(0)
            break
        integral  += error * dt
        derivative = (error - prev_error) / dt
        prev_error = error
        raw_power  = R_ALIGN_KP * error + R_ALIGN_KI * integral + R_ALIGN_KD * derivative
        power      = max(-R_ALIGN_MAX_POWER, min(R_ALIGN_MAX_POWER, int(raw_power)))
        LEFT_MOTOR.set_power(-power); RIGHT_MOTOR.set_power(power)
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

    # put roomnav center at encoder 0
    ROTATING_MOTOR.set_position(0)
    busy_sleep(0.3)
    ROTATING_MOTOR.wait_is_stopped()
    busy_sleep(0.2)

def roomnav_sensor_to(scan_angle):
    """
    Independent RoomNav system:
      90  = center/front
      <90 = one side
      >90 = other side

    Encoder 0 = ROOMNAV_CENTER
    """
    if not _roomnav_active:
        roomnav_start()

    relative_angle = scan_angle - ROOMNAV_CENTER
    motor_target = relative_angle * SENSOR_TURN_SCALE

    print(f"[roomnav_sensor_to] scan={scan_angle} rel={relative_angle} target={motor_target}")

    ROTATING_MOTOR.set_limits(dps=ROTATING_MOTOR_SPEED)
    ROTATING_MOTOR.set_position(int(motor_target))
    busy_sleep(0.3)
    ROTATING_MOTOR.wait_is_stopped()
    busy_sleep(0.15)

def roomnav_end():
    global _roomnav_active
    ROTATING_MOTOR.set_limits(dps=ROTATING_MOTOR_SPEED)
    ROTATING_MOTOR.set_position(0)   # back to roomnav center
    busy_sleep(0.3)
    ROTATING_MOTOR.wait_is_stopped()
    busy_sleep(0.2)
    _roomnav_active = False
   
    
def roomnav_sensor_begin():
    roomnav_sensor_to(0)
    busy_sleep(0.2)

def roomnav_sensor_end():
    roomnav_sensor_to(0)
    busy_sleep(0.2)

def roomnav_sync_back_to_normal():
    global _sensor_logical_pos

    # RoomNav center (90) corresponds to normal front (0)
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
            roomnav_end()
            return "red", angle

        if detected == "green":
            roomnav_end()
            return "green", angle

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
def room_navigation(align):
    return
    global GREEN_COUNT

    if GREEN_COUNT >= 2:
        return

    forward_const = 0
    forward_cm = 5.0

    while forward_cm * forward_const < 35:
        print(f"\n[room_nav] sweep #{forward_const+1}  total_fwd={forward_cm*forward_const:.1f} cm")

        color, sensor_angle = sweep_and_detect_roomnav()

        if color == "green":
            GREEN_COUNT += 1

            approach_cm = _forward_distance_for_angle_roomnav(sensor_angle)
            POST_CM = 4.5
            robot_rotation = ROOMNAV_CENTER - sensor_angle

            if abs(robot_rotation) > 0.5:
                r_align(align + 0.3*robot_rotation)

            if approach_cm > 0.01:
                drive_forward(approach_cm + 0.3, us_verify=False)

            drive_forward(POST_CM, us_verify=False)

            throw_brick()
            SOUND1.play()
            busy_sleep(0.5)

            drive_backward(POST_CM, us_verify=False)

            if approach_cm > 0.01:
                drive_backward(approach_cm + 0.3, us_verify=False)

            if abs(robot_rotation) > 0.5:
                r_align(align)

            total_rev = forward_cm * forward_const
            if total_rev > 0.01:
                drive_backward(total_rev, us_verify=False)

            roomnav_sync_back_to_normal()
            print("  Done.")
            break

        elif color == "red":
            total_rev = forward_cm * forward_const
            if total_rev > 0.01:
                drive_backward(total_rev, us_verify=False)

            roomnav_sync_back_to_normal()
            print("  Done.")
            break

        else:
            drive_forward(forward_cm, us_verify=False)
            forward_const += 1

# --------------------------------------------------------------------------
# MAIN TASKS
# --------------------------------------------------------------------------
def MoveandCollectBricks():
    drive_forward(10, us_verify=False);  busy_sleep(0.1)
    drive_forward(1.5, us_verify=False); busy_sleep(0.1)
    r_align(90);                         busy_sleep(0.2)
    drive_forward(10, us_verify=False);  busy_sleep(0.1)
    drive_forward(2, us_verify=False); busy_sleep(0.1)
    #check_position_x(POS_VALUES[0]);     busy_sleep(0.1)
    r_align(180);                        busy_sleep(0.2)
    drive_forward(10, us_verify=False);  busy_sleep(0.1)
    drive_forward(11, us_verify=False);  busy_sleep(0.1)
    pickup_brick();                      busy_sleep(1.5)
    drive_forward(6, us_verify=False);   busy_sleep(1)
    pickup_brick();                      busy_sleep(0.5)

def GoToRoom1():
    drive_backward(10, us_verify=False);  busy_sleep(0.1)
    drive_backward(10, us_verify=False);  busy_sleep(0.1)
    drive_backward(10, us_verify=False);  busy_sleep(0.1)
    r_align(270);                         busy_sleep(0.2)
    drive_forward(10, us_verify=False);   busy_sleep(0.1)
    drive_forward(10, us_verify=False);   busy_sleep(0.1)
    drive_forward(6.5, us_verify=False);  busy_sleep(0.1)
    #check_position_x(POS_VALUES[1]);      busy_sleep(0.1)
    r_align(360);                         busy_sleep(0.2)
    drive_forward(10, us_verify=False);   busy_sleep(0.1)
    drive_forward(10, us_verify=False);   busy_sleep(0.1)
    drive_forward(10, us_verify=False);   busy_sleep(0.1)
    drive_forward(5, us_verify=False);   busy_sleep(0.1)
    #check_position_x(POS_VALUES[2]);      busy_sleep(0.1)

def GoFromRoom1toRoom2():
    drive_backward(27, us_verify=False); busy_sleep(0.1)
    r_align(380);                        busy_sleep(0.1)
    drive_forward(12, us_verify=False);  busy_sleep(0.1)
    r_align(400);                        busy_sleep(0.1)
    drive_forward(5, us_verify=False);   busy_sleep(0.1)
    r_align(450);                        busy_sleep(0.1)
    drive_forward(38.5, us_verify=False);  busy_sleep(0.1)
    check_position_x(POS_VALUES[4]);     busy_sleep(0.1)
    r_align(360);                        busy_sleep(0.1)
    drive_forward(8, us_verify=False);   busy_sleep(0.1)
    """check_position_x(POS_VALUES[5]);     busy_sleep(0.1)"""

def GoFromRoom2toRoom3():
    drive_backward(10, us_verify=False); busy_sleep(0.1)
    """check_position_x(POS_VALUES[6]);     busy_sleep(0.1)"""
    r_align(450);                        busy_sleep(0.1)
    drive_forward(21, us_verify=False);  busy_sleep(0.1)
    #check_position_x(POS_VALUES[7]);     busy_sleep(0.1)
    r_align(540);                        busy_sleep(0.1)
    drive_forward(11, us_verify=False);   busy_sleep(0.1)
    #check_position_x(POS_VALUES[8]);     busy_sleep(0.1)

def GoFromRoom3toRoom4():
    drive_backward(10, us_verify=False);   busy_sleep(0.1)
    """check_position_x(POS_VALUES[9]);     busy_sleep(0.1)"""
    r_align(450);                         busy_sleep(0.2)
    drive_forward(15, us_verify=False);   busy_sleep(0.1)
    #check_position_x(POS_VALUES[10]);     busy_sleep(0.1)
    r_align(540);                         busy_sleep(0.2)
    drive_forward(6, us_verify=False);    busy_sleep(0.1)
    """check_position_x(POS_VALUES[11]);     busy_sleep(0.1)"""

def GoFromRoom4toRoom5():
    drive_backward(6, us_verify=False);   busy_sleep(0.2)
    """check_position_x(POS_VALUES[12]);     busy_sleep(0.1)"""
    r_align(450);                         busy_sleep(0.2)
    drive_forward(10.5, us_verify=False); busy_sleep(0.1)
    #check_position_x(POS_VALUES[13]);     busy_sleep(0.1)
    r_align(540);                         busy_sleep(0.2)
    drive_forward(8, us_verify=False);    busy_sleep(0.1)
    """check_position_x(POS_VALUES[14]);     busy_sleep(0.1)"""

def Room5ToPharmacy():
    drive_backward(19, us_verify=False); busy_sleep(0.1)
    r_align(570);                        busy_sleep(0.2)
    drive_forward(10, us_verify=False);  busy_sleep(0.1)
    r_align(600);                        busy_sleep(0.2)
    drive_forward(5, us_verify=False);   busy_sleep(0.1)
    r_align(630);                        busy_sleep(0.2)
    drive_forward(72, us_verify=False);  busy_sleep(0.1)
    """check_position_x(POS_VALUES[15]);    busy_sleep(0.1)"""
    r_align(540);                        busy_sleep(0.2)
    drive_forward(43, us_verify=False);  busy_sleep(0.1)

# --------------------------------------------------------------------------
# ENTRY POINT
# --------------------------------------------------------------------------
if __name__ == "__main__":
        
    init_gyro_zero()
    rotate_sensor_to(-90)
    busy_sleep(0.1)
    MoveandCollectBricks()
    
    """
    GoToRoom1()
    busy_sleep(0.1)
    rotate_sensor_to(-90)
    busy_sleep(0.1)
    room_navigation(360)
    GoFromRoom1toRoom2()
    room_navigation(360)
    GoFromRoom2toRoom3()
    room_navigation(540)
    GoFromRoom3toRoom4()
    room_navigation(540)
    GoFromRoom4toRoom5()
    room_navigation(540)
    Room5ToPharmacy()
    """