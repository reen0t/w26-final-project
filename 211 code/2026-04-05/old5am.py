"""
Drive forward/backward a set distance, and rotate 90 or 180 degrees.
Motors on port A (left wheel), port B (right wheel), port C (conveyor).
Gyro sensor on port 3 provides heading correction during drive and rotate.
Color sensor on port 1 identifies colors using Euclidean distance.

HOW TO TUNE MOTOR TRIM:
  1. Place the robot on a flat surface with a straight line or ruler alongside it.
  2. Call drive_forward(100) (a long drive amplifies any imbalance).
  3. If the robot drifts RIGHT  → increase MOTOR_TRIM (positive values slow the right motor).
     If the robot drifts LEFT   → decrease MOTOR_TRIM (negative values slow the left motor).
  4. Start with steps of 5, then narrow down. A value of ±10–20 is typical for EV3 motors.
  5. Re-run until the robot tracks straight over the full distance with PID logging silent.

DRIFT FIXES IN THIS VERSION:
  [DRIFT-1] Motor HOLD braking: after set_dps(0) we issue set_position_relative(0)
            which engages the EV3 motor's internal position-hold mode and prevents
            coasting asymmetry that was causing ~0.5 cm endpoint lurch.
  [DRIFT-2] Race-free stop: distance_watcher now sets done FIRST, then the
            correction_loop exits cleanly, and ONLY THEN do we issue the
            final brake. This prevents the watcher and correction threads
            from issuing conflicting dps commands in the same millisecond.
  [DRIFT-3] Correction clamp lower bound raised from -50 to 0 (forward) and
            from +50 to 0 (backward). Allowing a negative speed on one motor
            mid-drive caused the encoder to count phantom forward ticks,
            making the robot stop early and lurch sideways.
  [DRIFT-4] gyro_angle_avg() in post-rotate re-sync reduced to 5 samples
            (was 15). 15 samples × busy_sleep(0.05) worst-case = 750 ms of
            sensor reads after each turn — long enough for vibration to bias
            the snapshot. 5 samples settle faster and are still noise-free.
  [DRIFT-5] init_gyro_zero() indentation fixed. In the submitted code the
            function body was partially at module scope, so GLOBAL_ZERO was
            never set from the gyro reading and PID corrected against 0.0.
"""

# --------------------------------------------------------------------------
# IMPORTS
# --------------------------------------------------------------------------
from utils.brick import Motor, EV3GyroSensor, EV3ColorSensor, TouchSensor, configure_ports, busy_sleep
import math
import threading

# --------------------------------------------------------------------------
# COLOR SENSOR CALIBRATION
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

# --------------------------------------------------------------------------
# ROBOT CONFIGURATION
# --------------------------------------------------------------------------
WHEEL_DIAMETER_CM   = 4
AXLE_WIDTH_CM       = 12.875
DRIVE_SPEED         = 500
TURN_SPEED          = 300
COLOR_SAMPLES       = 20
RIGHT_MOTOR_FLIPPED = False

# --------------------------------------------------------------------------
# MOTOR TRIM
#
# Compensates for mechanical imbalance between the two drive motors.
# The PID corrects heading errors reactively; trim corrects the baseline
# speed difference proactively so the PID has less work to do.
#
# MOTOR_TRIM is subtracted from the RIGHT motor speed and added to the
# LEFT motor speed — a positive value slows the right wheel relative to
# the left, nudging the robot to the right; negative does the opposite.
#
#   +value  → robot was drifting LEFT  (right motor was stronger)
#   -value  → robot was drifting RIGHT (left motor was stronger)
#
# Tune in steps of 5 dps using a long straight drive (≥ 100 cm).
# Typical EV3 motors need ±5–20 dps of trim.
# --------------------------------------------------------------------------
MOTOR_TRIM = 0    # start here again
DRIVE_KP = 2.0
DRIVE_KI = 0.0
DRIVE_KD = 0.3

# [DRIFT-4] Reduced from 15 to 5 — used only for stable snapshots, not PID loop.
GYRO_SAMPLES_PER_CYCLE = 5

TURN_KP            = 8.0
TURN_KI            = 0.03
TURN_KD            = 2.5
TURN_TOLERANCE_DEG = 0.5

DRIVE_CORRECTION_HZ    = 50
WHEEL_CIRCUMFERENCE_CM = math.pi * WHEEL_DIAMETER_CM

MOTOR_HOME_OFFSET    = -120
MEASUREMENT_NB       = 8
SWEEP_ANGLE          = 30
ROTATING_MOTOR_SPEED = 150
SWEEP_CENTRE_ANGLE   = 90.0
SWEEP_CREEP_MAX_CM   = 5.0
SWEEP_CREEP_MIN_CM   = 1.0

# --------------------------------------------------------------------------
# HARDWARE SETUP
# --------------------------------------------------------------------------
COLOR_SENSOR, TOUCH_SENSOR, GYRO, LEFT_MOTOR, RIGHT_MOTOR, CONVEYOR, ROTATING_MOTOR = configure_ports(
    PORT_1=EV3ColorSensor,
    PORT_2=TouchSensor,
    PORT_3=EV3GyroSensor,
    PORT_A=Motor,
    PORT_B=Motor,
    PORT_C=Motor,
    PORT_D=Motor,
)
busy_sleep(3.0)
assert isinstance(COLOR_SENSOR, EV3ColorSensor), "COLOR_SENSOR not on PORT_1."
assert isinstance(GYRO,         EV3GyroSensor),  "GYRO not on PORT_3."
assert isinstance(LEFT_MOTOR,   Motor),          "LEFT_MOTOR (PORT_A) is not a Motor."
assert isinstance(RIGHT_MOTOR,  Motor),          "RIGHT_MOTOR (PORT_B) is not a Motor."
assert isinstance(CONVEYOR,     Motor),          "CONVEYOR (PORT_C) is not a Motor."

# ==========================================================================
# GLOBAL HEADING STATE
# ==========================================================================
GLOBAL_ZERO:     float = 0.0
CURRENT_HEADING: float = 0.0


def init_gyro_zero():
    # [DRIFT-5] Entire body is correctly indented inside the function.
    global GLOBAL_ZERO, CURRENT_HEADING
    reset_gyro()
    busy_sleep(1.0)
    GLOBAL_ZERO     = gyro_angle_avg()
    CURRENT_HEADING = 0.0
    print(f"[gyro] Global zero set at raw={GLOBAL_ZERO:.2f}°")


def absolute_heading() -> float:
    return gyro_angle() - GLOBAL_ZERO


# ==========================================================================
# GYRO HELPERS
# ==========================================================================
def gyro_angle() -> float:
    """Single gyro read — used inside all PID loops."""
    for _ in range(10):
        reading = GYRO.get_value()
        if reading is not None:
            return reading[0]
        busy_sleep(0.05)
    raise RuntimeError("Gyro returned None 10 times in a row.")


def gyro_angle_avg(n: int = GYRO_SAMPLES_PER_CYCLE) -> float:
    """
    Trimmed mean — for stable snapshots only (init, post-rotate re-sync).
    NOT used inside the 50 Hz PID loop.
    """
    readings = [gyro_angle() for _ in range(n)]
    if n < 4:
        return sum(readings) / n
    readings.sort()
    trim    = max(1, n // 4)
    trimmed = readings[trim:-trim]
    return sum(trimmed) / len(trimmed)


def reset_gyro():
    GYRO.set_mode(EV3GyroSensor.Mode.BOTH)
    busy_sleep(2.0)
    for _ in range(100):
        if GYRO.get_value() is not None:
            return
        busy_sleep(0.05)
    GYRO.set_mode(EV3GyroSensor.Mode.DPS)
    busy_sleep(1.0)
    GYRO.set_mode(EV3GyroSensor.Mode.BOTH)
    busy_sleep(2.0)
    for _ in range(100):
        if GYRO.get_value() is not None:
            return
        busy_sleep(0.05)
    raise RuntimeError("Gyro did not initialize after reset.")


# ==========================================================================
# [DRIFT-1]  MOTOR BRAKE HELPER
#
#  set_dps(0) removes power but lets motors coast — the two wheels never
#  coast to a stop at exactly the same moment, causing a sideways lurch.
#  set_position_relative(0) engages the EV3 motor controller's internal
#  position-hold loop, which actively fights any residual rotation.
#  Call _brake_motors() instead of set_dps(0) at the end of every move.
# ==========================================================================
def _brake_motors():
    LEFT_MOTOR.set_dps(0)
    RIGHT_MOTOR.set_dps(0)
    busy_sleep(0.02)               # let speed settle before engaging hold
    LEFT_MOTOR.set_position_relative(0)
    RIGHT_MOTOR.set_position_relative(0)


# ==========================================================================
# UNIT CONVERSION
# ==========================================================================
def cm_to_degrees(cm: float) -> float:
    return (cm / WHEEL_CIRCUMFERENCE_CM) * 360


# ==========================================================================
# LOW-LEVEL MOTOR HELPERS
# ==========================================================================
def _run_motor(motor: Motor, degrees: float, speed: int):
    motor.reset_encoder()
    motor.set_limits(dps=speed)
    motor.set_position(degrees)
    busy_sleep(0.1)
    motor.wait_is_moving()
    motor.wait_is_stopped()


def _run_motors_parallel(left_deg: float, right_deg: float, speed: int):
    t_l = threading.Thread(target=_run_motor, args=(LEFT_MOTOR,  left_deg,  speed))
    t_r = threading.Thread(target=_run_motor, args=(RIGHT_MOTOR, right_deg, speed))
    t_l.start(); t_r.start()
    t_l.join();  t_r.join()


# ==========================================================================
# ROTATING MOTOR HELPERS
# ==========================================================================
def rotate_sensor_to(logical_position: int):
    """logical 0 = home (raw -120), logical 90 = centre (raw -30)."""
    raw_position = MOTOR_HOME_OFFSET + logical_position
    ROTATING_MOTOR.set_limits(dps=ROTATING_MOTOR_SPEED)
    ROTATING_MOTOR.set_position(raw_position)
    busy_sleep(0.3)
    ROTATING_MOTOR.wait_is_stopped()


def rotate_sensor_relative(delta_degrees: int):
    ROTATING_MOTOR.set_limits(dps=ROTATING_MOTOR_SPEED)
    ROTATING_MOTOR.set_position_relative(delta_degrees)
    busy_sleep(0.3)
    ROTATING_MOTOR.wait_is_stopped()


# ==========================================================================
# GYRO-CORRECTED FORWARD DRIVE
#
# [DRIFT-2] Race-free stop: distance_watcher sets done, correction_loop
#           exits on its own, then _brake_motors() is called once from the
#           main thread — no competing set_dps() calls.
# [DRIFT-3] Lower clamp is 0, not -50. Negative speed on one motor caused
#           phantom encoder ticks and early/asymmetric stops.
# ==========================================================================
def drive_forward(distance_cm: float):
    target_deg = cm_to_degrees(distance_cm)
    right_sign = -1 if RIGHT_MOTOR_FLIPPED else 1

    LEFT_MOTOR.reset_encoder()
    RIGHT_MOTOR.reset_encoder()

    done    = threading.Event()
    dt      = 1.0 / DRIVE_CORRECTION_HZ
    barrier = threading.Barrier(2)

    def distance_watcher():
        barrier.wait()
        while not done.is_set():
            left_deg = abs(LEFT_MOTOR.get_encoder())
            right_deg = abs(RIGHT_MOTOR.get_encoder())
            avg_deg = (left_deg + right_deg) / 2

            if avg_deg >= target_deg:
                done.set()
                return

            busy_sleep(dt)

    def correction_loop():
        
        BASE_SPEED = 300
        MAX_SPEED = 500
        integral   = 0.0
        prev_error = 0.0
        barrier.wait()
        while not done.is_set():
            error      = (gyro_angle() - GLOBAL_ZERO) - CURRENT_HEADING
            integral  += error * dt
            derivative = (error - prev_error) / dt
            prev_error = error

            # Trim corrects baseline motor imbalance; PID corrects heading error.
            # Trim is applied first, then the PID correction is layered on top.


            correction = (DRIVE_KP * error) + (DRIVE_KI * integral) + (DRIVE_KD * derivative)
            correction = max(-80, min(80, correction))


            left_speed  = max(0, min(MAX_SPEED, round(BASE_SPEED + MOTOR_TRIM - correction)))
            right_speed = max(0, min(MAX_SPEED, round(BASE_SPEED - MOTOR_TRIM + correction)))

            LEFT_MOTOR.set_dps(left_speed)
            RIGHT_MOTOR.set_dps(right_speed * right_sign)
            busy_sleep(dt)

    t_watcher = threading.Thread(target=distance_watcher)
    t_corr    = threading.Thread(target=correction_loop)
    t_watcher.start(); t_corr.start()
    t_watcher.join();  t_corr.join()
    _brake_motors()    # [DRIFT-1] hold-brake after both threads finish


# ==========================================================================
# GYRO-CORRECTED REVERSE DRIVE
#
# [DRIFT-2] Same race-free stop pattern as drive_forward.
# [DRIFT-3] Upper clamp is 0, not +50.
# ==========================================================================
def drive_backward(distance_cm: float):
    target_deg = cm_to_degrees(distance_cm)
    right_sign = -1 if RIGHT_MOTOR_FLIPPED else 1

    LEFT_MOTOR.reset_encoder()
    RIGHT_MOTOR.reset_encoder()

    done    = threading.Event()
    dt      = 1.0 / DRIVE_CORRECTION_HZ
    barrier = threading.Barrier(2)

    def distance_watcher():
        barrier.wait()
        while not done.is_set():
            left_deg = abs(LEFT_MOTOR.get_encoder())
            right_deg = abs(RIGHT_MOTOR.get_encoder())
            avg_deg = (left_deg + right_deg) / 2

            if avg_deg >= target_deg:
                done.set()
                return

            busy_sleep(dt)

    def correction_loop():
        integral   = 0.0
        prev_error = 0.0
        barrier.wait()
        while not done.is_set():
            error      = (gyro_angle() - GLOBAL_ZERO) - CURRENT_HEADING
            integral  += error * dt
            derivative = (error - prev_error) / dt
            prev_error = error
            correction = (DRIVE_KP * error) + (DRIVE_KI * integral) + (DRIVE_KD * derivative)
            # [DRIFT-3] clamp to [-DRIVE_SPEED, 0] — no positive speed allowed
            # Trim sign flips for reverse: slowing the right wheel backward
            # still means adding to its (negative) speed magnitude.
            left_speed  = min(0, max(-DRIVE_SPEED, round(-DRIVE_SPEED - MOTOR_TRIM - correction)))
            right_speed = min(0, max(-DRIVE_SPEED, round(-DRIVE_SPEED + MOTOR_TRIM + correction)))
            if abs(error) > 0.3:
                direction = "RIGHT" if error > 0 else "LEFT"
                print(f"  [bwd] drift {direction} | err={error:+.2f}° "
                      f"corr={correction:+.1f} L={left_speed} R={right_speed}")
            LEFT_MOTOR.set_dps(left_speed)
            RIGHT_MOTOR.set_dps(right_speed * right_sign)
            busy_sleep(dt)

    t_watcher = threading.Thread(target=distance_watcher)
    t_corr    = threading.Thread(target=correction_loop)
    t_watcher.start(); t_corr.start()
    t_watcher.join();  t_corr.join()
    _brake_motors()    # [DRIFT-1]


# ==========================================================================
# GYRO-CORRECTED IN-PLACE ROTATION
# [DRIFT-1] Uses _brake_motors() for hold-braking after settling.
# [DRIFT-4] Post-rotate re-sync uses reduced GYRO_SAMPLES_PER_CYCLE (5).
# ==========================================================================
def rotate(angle_deg: float):
    global CURRENT_HEADING, GLOBAL_ZERO
    CURRENT_HEADING += angle_deg
    target     = CURRENT_HEADING
    integral   = 0.0
    prev_error = 0.0
    dt         = 1.0 / DRIVE_CORRECTION_HZ

    while True:
        error      = target - (gyro_angle() - GLOBAL_ZERO)
        integral  += error * dt
        derivative = (error - prev_error) / dt
        prev_error = error
        output     = (TURN_KP * error) + (TURN_KI * integral) + (TURN_KD * derivative)
        speed      = max(-TURN_SPEED, min(TURN_SPEED, int(output)))
        LEFT_MOTOR.set_dps(speed)
        RIGHT_MOTOR.set_dps(-speed if not RIGHT_MOTOR_FLIPPED else speed)
        if abs(error) <= TURN_TOLERANCE_DEG:
            break
        busy_sleep(dt)

    _brake_motors()    # [DRIFT-1]

    # Re-sync GLOBAL_ZERO so drives after this turn correct against the
    # right reference. Uses 5-sample average (reduced from 15).
    raw_now     = gyro_angle_avg()          # [DRIFT-4] faster snapshot
    GLOBAL_ZERO = raw_now - CURRENT_HEADING
    print(f"[gyro] re-sync: raw={raw_now:.2f}° "
          f"GLOBAL_ZERO={GLOBAL_ZERO:.2f}° heading={CURRENT_HEADING:.2f}°")


# ==========================================================================
# CONVEYOR HELPERS
# ==========================================================================
def pickup_brick():
    CONVEYOR.set_position_relative(220)


def throw_brick():
    CONVEYOR.set_dps(200)
    CONVEYOR.set_position_relative(-250)


# ==========================================================================
# NAMED MOVEMENT SHORTCUTS
# ==========================================================================
def turn_90_right():  rotate(90)
def turn_90_left():   rotate(-90)
def turn_180():       rotate(180)
def stop():           _brake_motors()


# ==========================================================================
# COLOR SAMPLING, NORMALIZATION, AND IDENTIFICATION
# ==========================================================================
def sample_color():
    for _attempt in range(3):
        r_sum = g_sum = b_sum = 0.0
        valid = 0
        for _ in range(COLOR_SAMPLES):
            rgb = COLOR_SENSOR.get_rgb()
            if rgb is None or None in rgb:
                continue
            r_sum += rgb[0]; g_sum += rgb[1]; b_sum += rgb[2]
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
    return math.sqrt((r - cr) * 2 + (g - cg) * 2 + (b - cb) ** 2)


def identify_color():
    rgb = sample_color()
    if rgb is None:
        print("  [color] sensor unresponsive, defaulting to yellow")
        return "yellow"
    r, g, b = rgb
    best_color    = None
    best_distance = float("inf")
    for color_name, centroid in COLOR_CENTROIDS.items():
        dist = euclidean_distance(r, g, b, centroid)
        print(f"  [color] dist to {color_name:6s}: {dist:.4f}")
        if dist < best_distance:
            best_distance = dist
            best_color    = color_name
    print(f"  [color] identified as: {best_color}  (dist={best_distance:.4f})")
    return best_color


# ==========================================================================
# FORWARD DISTANCE PROFILE
# ==========================================================================
def _forward_distance_for_angle(sensor_angle: float) -> float:
    first_angle = SWEEP_ANGLE
    last_angle  = MEASUREMENT_NB * SWEEP_ANGLE
    half_range  = min(
        abs(SWEEP_CENTRE_ANGLE - first_angle),
        abs(SWEEP_CENTRE_ANGLE - last_angle),
    )
    if half_range == 0:
        return SWEEP_CREEP_MAX_CM
    angular_distance = abs(sensor_angle - SWEEP_CENTRE_ANGLE)
    fraction = max(0.0, 1.0 - angular_distance / half_range)
    return SWEEP_CREEP_MIN_CM + (SWEEP_CREEP_MAX_CM - SWEEP_CREEP_MIN_CM) * fraction + 3.0


# ==========================================================================
# SWEEP AND DETECT
# ==========================================================================
def sweep_and_detect():
    cumulative_angle = 0
    for _ in range(MEASUREMENT_NB):
        rotate_sensor_relative(SWEEP_ANGLE)
        cumulative_angle += SWEEP_ANGLE
        detected = identify_color()
        if detected == "yellow":
            print(f"  Yellow at {cumulative_angle}° — skipping.")
            continue
        if detected == "red":
            print(f"  Red confirmed at {cumulative_angle}°.")
            return "red", cumulative_angle
        if detected == "green":
            print(f"  Green confirmed at {cumulative_angle}°.")
            return "green", cumulative_angle
    return None, 0


# ==========================================================================
# HARDCODED NAVIGATION ROUTINES
# ==========================================================================
def go_pickup_blocks():
    block_picked_up = False
    while not block_picked_up:
        drive_forward(14.5);  busy_sleep(0.1)
        rotate(90);           busy_sleep(0.1)
        drive_forward(22);    busy_sleep(0.1)
        rotate(90);           busy_sleep(0.1)
        drive_forward(22.5);  busy_sleep(0.5)
        pickup_brick();       busy_sleep(3)
        drive_forward(4.4);   busy_sleep(0.1)
        pickup_brick()
        block_picked_up = True


def main_hardcode_brick_to_first_room():
    drive_forward(34)


def hardcode_first_room_to_second_room():
    drive_backward(16)
    rotate(30);  drive_forward(5)
    rotate(30);  drive_forward(5)
    rotate(30);  drive_forward(36)
    busy_sleep(0.1)
    rotate(-90); busy_sleep(0.1)
    drive_forward(12); busy_sleep(0.1)


def hardcode_second_room_to_third_room():
    drive_backward(12); busy_sleep(0.1)
    rotate(90);         busy_sleep(0.1)
    drive_forward(24.5);busy_sleep(0.1)
    rotate(90);         busy_sleep(0.1)
    drive_forward(12)


def hardcode_third_room_to_mid():
    drive_backward(12); busy_sleep(0.1)
    rotate(-90);        busy_sleep(0.1)
    drive_forward(12.25);busy_sleep(0.1)
    rotate(90);         busy_sleep(0.1)
    drive_forward(12)


def hardcode_mid_room_to_end():
    drive_backward(12); busy_sleep(0.1)
    rotate(-90);        busy_sleep(0.1)
    drive_forward(12.25);busy_sleep(0.1)
    rotate(90);         busy_sleep(0.1)
    drive_forward(12)


# ==========================================================================
# ROOM NAVIGATION
# ==========================================================================
def room_navigation():
    forward_const = 0
    forward_cm    = 3.0

    while True:
        print(f"\n[room_navigation] sweep #{forward_const + 1} "
              f"(total forward: {forward_cm * forward_const:.1f} cm)")

        color, sensor_angle = sweep_and_detect()
        print(f"  Returning sensor to logical 0° (raw {MOTOR_HOME_OFFSET})...")
        rotate_sensor_to(0)

        # ── GREEN ──────────────────────────────────────────────────────────
        if color == "green":
            approach_cm = _forward_distance_for_angle(sensor_angle)
            print(f"  GREEN at {sensor_angle}° → approach {approach_cm:.2f} cm")

            if approach_cm > 0.01:
                drive_forward(approach_cm)

            robot_rotation = -(sensor_angle - SWEEP_CENTRE_ANGLE)
            if abs(robot_rotation) > 0.5:
                print(f"  Rotating {robot_rotation:+.1f}° to face target...")
                rotate(robot_rotation)
                busy_sleep(0.1)
            else:
                print("  Target is straight ahead.")

            POST_ROTATION_CM = 2.5
            drive_forward(POST_ROTATION_CM)

            print("  Throwing brick...")
            rotate_sensor_to(0)
            throw_brick()
            busy_sleep(1.0)

            THROW_BACKUP_CM = 2.0
            drive_backward(THROW_BACKUP_CM)

            remaining = POST_ROTATION_CM - THROW_BACKUP_CM
            if remaining > 0.01:
                drive_backward(remaining)

            if abs(robot_rotation) > 0.5:
                rotate(-robot_rotation)
                busy_sleep(0.1)

            if approach_cm > 0.01:
                drive_backward(approach_cm)

            total_reverse = forward_cm * forward_const
            if total_reverse > 0.01:
                drive_backward(total_reverse)

            print("  Done — room navigation complete.")
            break

        # ── RED ────────────────────────────────────────────────────────────
        elif color == "red":
            print(f"  RED at {sensor_angle}°.")
            total_reverse = forward_cm * forward_const
            if total_reverse > 0:
                drive_backward(total_reverse)
                forward_const = 0
            print("  Done — room navigation complete.")
            break

        # ── ALL YELLOW ─────────────────────────────────────────────────────
        else:
            print(f"  Nothing actionable — driving forward {forward_cm} cm.")
            drive_forward(forward_cm)
            forward_const += 1


# ==========================================================================
# ENTRY POINT
# ==========================================================================
if __name__ == "__main__":
    init_gyro_zero()
    go_pickup_blocks(100)