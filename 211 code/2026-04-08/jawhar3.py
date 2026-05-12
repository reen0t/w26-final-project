"""
Encoder + gyro robot navigation.
- Drive forward/backward with gyro PID correction.
- align() / r_align() with tolerance-based stop (not == 0).
- check_position_xy() reads ultrasonic at 0 and 90 deg for X/Y position.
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
# Corrects drive_forward using gyro heading.
# Start with KP = 0.5 and increase if the robot still drifts forward.
# --------------------------------------------------------------------------
DRIVE_FWD_KP = 20.0  # tune this — raise if drifting, lower if oscillating
DRIVE_FWD_KI = 0.1   # leave 0 unless steady-state drift remains
DRIVE_FWD_KD = 2.0   # leave 0 unless oscillating

# --------------------------------------------------------------------------
# GYRO DRIVE CORRECTION — BACKWARD
# Separate constants because backward drift is usually different in magnitude
# and direction due to motor asymmetry and center-of-mass shift.
# --------------------------------------------------------------------------
DRIVE_BWD_KP = 1.2   # tune independently from forward
DRIVE_BWD_KI = 5.0
DRIVE_BWD_KD = 0.0

DRIVE_CORRECTION_HZ = 50

# --------------------------------------------------------------------------
# ULTRASONIC
# --------------------------------------------------------------------------
US_VERIFY_TOLERANCE_CM = 0.3
US_CORRECT_MAX_RETRIES = 3
US_SAMPLES             = 5   # readings averaged per check_position_xy call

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
#
# Rotates the sensor arm to face forward (Y, 0 deg) and sideways (X, 90 deg)
# and reads the ultrasonic distance at each position.
# The robot body does NOT move — only the sensor arm rotates.
#
# Returns (y_cm, x_cm):
#   y_cm = distance to the wall directly in front  (sensor at 0 deg)
#   x_cm = distance to the wall on the right side  (sensor at 90 deg)
# --------------------------------------------------------------------------
def check_position_xy():
    """
    Read the robot's X and Y wall distances using the rotating ultrasonic sensor.

    Returns (y_cm, x_cm):
      y_cm  distance to front wall  (sensor facing 0 deg)
      x_cm  distance to side wall   (sensor facing 90 deg)

    Example:
      y, x = check_position_xy()
      print(f"Front wall: {y:.1f} cm   Side wall: {x:.1f} cm")
    """
    # Y — sensor faces forward
    rotate_sensor_to(0)
    busy_sleep(0.2)
    y_cm = _us_avg()
    print(f"[position] Y (front) = {y_cm:.2f} cm" if y_cm is not None
          else "[position] Y read failed")

    # X — sensor faces right
    rotate_sensor_to(90)
    busy_sleep(0.2)
    x_cm = _us_avg()
    print(f"[position] X (side)  = {x_cm:.2f} cm" if x_cm is not None
          else "[position] X read failed")

    rotate_sensor_to(0)
    return y_cm, x_cm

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
#
# Snapshot heading at the start of the drive (target_hdg).
# correction_loop adjusts motor speeds each cycle to maintain that heading.
# distance_watcher signals done when the encoder reaches target_deg.
# --------------------------------------------------------------------------
def drive_forward(distance_cm, wall_align=False, target_wall_cm=None, us_verify=True):
    us_before  = us_distance_cm() if us_verify else None
    target_deg = cm_to_degrees(distance_cm)
    right_sign = -1 if RIGHT_MOTOR_FLIPPED else 1
    target_hdg = _gyro_heading()   # hold this heading for the whole drive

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
            corr       = DRIVE_FWD_KP * error + DRIVE_FWD_KI * integral + DRIVE_FWD_KD * derivative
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
            corr       = DRIVE_BWD_KP * error + DRIVE_BWD_KI * integral + DRIVE_BWD_KD * derivative
            # sign flips for reverse: drift right → left more negative, right less negative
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
# ALIGN  — PID-based, fine  (stops within ALIGN_TOLERANCE)
#
# align()   uses ALIGN_KP/KI/KD  — tune for smooth accurate settling
# r_align() uses R_ALIGN_KP/KI/KD — can be more aggressive for fast turns
#
# Both use set_power (not set_dps) to match the BrickPi motor API.
# Power is clamped to ALIGN_MAX_POWER so the robot never spins too fast.
#
# Tuning guide:
#   Start with KI=0, KD=0 and raise KP until it oscillates, then back off.
#   Add a small KD to damp the oscillation.
#   Only add KI if there is a consistent steady-state offset near the target.
# --------------------------------------------------------------------------
ALIGN_KP        = 2.0    # proportional — main correction strength
ALIGN_KI        = 0.01   # integral     — corrects lingering offset
ALIGN_KD        = 0.5    # derivative   — damps overshoot
ALIGN_TOLERANCE = 1      # deg — stop band
ALIGN_MAX_POWER = 40     # cap motor power so it never spins full speed

R_ALIGN_KP        = 4.5  # more aggressive for r_align (faster turns)
R_ALIGN_KI        = 0.45
R_ALIGN_KD        = 0.3
R_ALIGN_TOLERANCE = 2   # deg — wider stop band (faster, rougher)
R_ALIGN_MAX_POWER = 72


def align(degrees):
    """
    Rotate to an absolute heading using PID.
    degrees is measured from INITIAL_GYRO (set by init_gyro_zero).

      align(90)  -> 90 deg clockwise from startup zero
      align(180) -> 180 deg from startup zero
    """
    target     = INITIAL_GYRO + degrees
    integral   = 0.0
    prev_error = 0.0
    dt         = 0.02   # 50 Hz

    while True:
        cur   = GYRO_SENSOR.get_abs_measure() or 0.0
        error = cur - target   # positive = overshot right, negative = need to go right

        print(f"[align]   cur={cur:.1f}  target={target:.1f}  err={error:+.1f}")

        if abs(error) <= ALIGN_TOLERANCE:
            LEFT_MOTOR.set_power(0)
            RIGHT_MOTOR.set_power(0)
            break

        integral  += error * dt
        derivative = (error - prev_error) / dt
        prev_error = error

        raw_power = ALIGN_KP * error + ALIGN_KI * integral + ALIGN_KD * derivative
        power     = max(-ALIGN_MAX_POWER, min(ALIGN_MAX_POWER, int(raw_power)))

        # positive power = turn left (correct overshoot right)
        # negative power = turn right (correct undershoot)
        LEFT_MOTOR.set_power(-power)
        RIGHT_MOTOR.set_power(power)

        if _touch_pressed():
            emergency_stop()
        busy_sleep(dt)


def r_align(degrees):
    """
    Rotate to an absolute heading using PID — faster, rougher than align().
    Uses R_ALIGN_KP/KI/KD which can be tuned more aggressively.
    """
    target     = INITIAL_GYRO + degrees
    integral   = 0.0
    prev_error = 0.0
    dt         = 0.02

    while True:
        cur   = GYRO_SENSOR.get_abs_measure() or 0.0
        error = cur - target
        print(f"[r_align] cur={cur:.1f}  target={target:.1f}  err={error:+.1f}")

        if abs(error) <= R_ALIGN_TOLERANCE:
            LEFT_MOTOR.set_power(0)
            RIGHT_MOTOR.set_power(0)
            break

        integral  += error * dt
        derivative = (error - prev_error) / dt
        prev_error = error

        raw_power = R_ALIGN_KP * error + R_ALIGN_KI * integral + R_ALIGN_KD * derivative
        power     = max(-R_ALIGN_MAX_POWER, min(R_ALIGN_MAX_POWER, int(raw_power)))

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

def rotate_sensor_to(logical_position):
    ROTATING_MOTOR.set_limits(dps=ROTATING_MOTOR_SPEED)
    ROTATING_MOTOR.set_position(MOTOR_HOME_OFFSET + logical_position * SENSOR_TURN_SCALE)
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
    rotate_sensor_to(-90); busy_sleep(0.2)
    for angle in SWEEP_POSITIONS:
        rotate_sensor_to(angle); busy_sleep(0.1)
        detected = identify_color()
        print(f"  scan at {angle:+}")
        if detected == "red":   return "red",   angle
        if detected == "green": return "green", angle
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
            approach_cm = _forward_distance_for_angle(sensor_angle)
            POST_CM = 2.5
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
    r_align(380);                          busy_sleep(0.1)
    drive_forward(10, us_verify=False);  busy_sleep(0.1)
    r_align(400);                          busy_sleep(0.1)
    drive_forward(5, us_verify=False);   busy_sleep(0.1)
    r_align(450);                          busy_sleep(0.1)
    drive_forward(40, us_verify=False);  busy_sleep(0.1)
    r_align(360);                          busy_sleep(0.1)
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
    rotate_sensor_to(0)
    MoveandCollectBricks()
    GoToRoom1()
    #room_navigation()
    GoFromRoom1toRoom2()
    room_navigation()
    GoFromRoom2toRoom3()
    room_navigation()
    GoFromRoom3toRoom4()
    room_navigation()
    GoFromRoom4toRoom5()
    room_navigation()
    Room5ToPharmacy()