"""
Drive forward/backward a set distance, and rotate 90 or 180 degrees.
Motors on port A (left wheel), port B (right wheel), port C (conveyor).
Gyro sensor on port 3 provides heading correction during drive and rotate.
Color sensor on port 1 identifies colors using Euclidean distance.
Ultrasonic sensor on port 4 faces forward.

DEAD-RECKONING (X/Y POSITION):
  ROBOT_X, ROBOT_Y track the robot's position in cm from the starting point.
  After every drive the displacement is projected onto the X/Y axes using
  the gyro heading at the time of the move:
      ROBOT_X += distance * sin(heading_rad)
      ROBOT_Y += distance * cos(heading_rad)
  Heading 0° = forward (positive Y). 90° = right (positive X).

  drive_forward_xy(d) / drive_backward_xy(d):
      Same as drive_forward/drive_backward but also update ROBOT_X/ROBOT_Y
      and print the new coordinates after every move.

  drive_forward(d) / drive_backward(d):
      Unchanged — no X/Y tracking, for moves where position doesn't matter.

ULTRASONIC VERIFY:
  Tolerance tightened to ±0.3 cm. The wall reading must change by
  distance_cm ± 0.3 cm to be considered a clean move.
  Both drive functions return True (OK) or False (blocked/off).

ALIGN:
  align(target) reads the live gyro, computes the exact delta needed,
  and calls rotate() once. rotate() re-syncs GLOBAL_ZERO afterwards.
  The tolerance guard uses TURN_TOLERANCE_DEG (0.2°) so align never
  exits with more than 0.2° of residual error.
"""

# --------------------------------------------------------------------------
# IMPORTS
# --------------------------------------------------------------------------
from utils.brick import (Motor, EV3GyroSensor, EV3ColorSensor,
                         EV3UltrasonicSensor, TouchSensor,
                         configure_ports, busy_sleep)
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
# MOTOR TRIM & PID
# --------------------------------------------------------------------------
MOTOR_TRIM = 0
DRIVE_KP   = 2.3
DRIVE_KI   = 0.005
DRIVE_KD   = 0.3

GYRO_SAMPLES_PER_CYCLE = 5

TURN_KP            = 15.0
TURN_KI            = 0.01
TURN_KD            = 2.5
TURN_TOLERANCE_DEG = 0.2

DRIVE_CORRECTION_HZ    = 50
WHEEL_CIRCUMFERENCE_CM = math.pi * WHEEL_DIAMETER_CM

# --------------------------------------------------------------------------
# ULTRASONIC CONFIG
# --------------------------------------------------------------------------
# Wall must change by distance_cm ± US_VERIFY_TOLERANCE_CM to pass.
US_VERIFY_TOLERANCE_CM = 0.3

# Speed trim per cm of wall-distance error during wall_align drives.
US_ALIGN_KP = 3.0

# --------------------------------------------------------------------------
# OTHER CONFIG
# --------------------------------------------------------------------------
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
(COLOR_SENSOR, TOUCH_SENSOR, GYRO, US_SENSOR,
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
assert isinstance(COLOR_SENSOR, EV3ColorSensor),      "COLOR_SENSOR not on PORT_1."
assert isinstance(GYRO,         EV3GyroSensor),       "GYRO not on PORT_3."
assert isinstance(US_SENSOR,    EV3UltrasonicSensor), "US_SENSOR not on PORT_4."
assert isinstance(LEFT_MOTOR,   Motor),               "LEFT_MOTOR (PORT_A) is not a Motor."
assert isinstance(RIGHT_MOTOR,  Motor),               "RIGHT_MOTOR (PORT_B) is not a Motor."
assert isinstance(CONVEYOR,     Motor),               "CONVEYOR (PORT_C) is not a Motor."

# ==========================================================================
# GLOBAL HEADING STATE
# ==========================================================================
GLOBAL_ZERO:     float = 0.0
CURRENT_HEADING: float = 0.0

# ==========================================================================
# DEAD-RECKONING POSITION STATE
#
# Origin (0, 0) is where init_gyro_zero() is called.
# Heading 0°  → moving in +Y direction.
# Heading 90° → moving in +X direction.
# Updated by drive_forward_xy() and drive_backward_xy() only.
# ==========================================================================
ROBOT_X: float = 0.0
ROBOT_Y: float = 0.0


def init_gyro_zero():
    global GLOBAL_ZERO, CURRENT_HEADING, ROBOT_X, ROBOT_Y
    reset_gyro()
    busy_sleep(1.0)
    GLOBAL_ZERO     = gyro_angle_avg()
    CURRENT_HEADING = 0.0
    ROBOT_X         = 0.0
    ROBOT_Y         = 0.0
    print(f"[gyro] Global zero set at raw={GLOBAL_ZERO:.2f}°")
    print(f"[pos]  Origin set to (0.00, 0.00)")


def absolute_heading() -> float:
    return gyro_angle() - GLOBAL_ZERO


def _update_position(distance_cm: float):
    """
    Project distance_cm onto X/Y using the current heading.
    Call AFTER a drive completes so CURRENT_HEADING is settled.
    Positive distance = forward, negative = backward.
    """
    global ROBOT_X, ROBOT_Y
    heading_rad = math.radians(CURRENT_HEADING)
    ROBOT_X    += distance_cm * math.sin(heading_rad)
    ROBOT_Y    += distance_cm * math.cos(heading_rad)
    print(f"[pos]  X={ROBOT_X:+.2f} cm  Y={ROBOT_Y:+.2f} cm  "
          f"(heading={CURRENT_HEADING:.1f}°, moved={distance_cm:+.1f} cm)")


# ==========================================================================
# GYRO HELPERS
# ==========================================================================
def gyro_angle() -> float:
    for _ in range(10):
        reading = GYRO.get_value()
        if reading is not None:
            return reading[0]
        busy_sleep(0.05)
    raise RuntimeError("Gyro returned None 10 times in a row.")


def gyro_angle_avg(n: int = GYRO_SAMPLES_PER_CYCLE) -> float:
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
# ULTRASONIC HELPER
# ==========================================================================
def us_distance_cm():
    """
    Read the front ultrasonic sensor.
    Returns distance in cm (float), or None if unreadable after 5 attempts.
    """
    for _ in range(5):
        val = US_SENSOR.get_value()
        if val is not None:
            return val[0] if isinstance(val, (list, tuple)) else float(val)
        busy_sleep(0.02)
    return None


# ==========================================================================
# MOTOR BRAKE HELPER
# ==========================================================================
def _brake_motors():
    LEFT_MOTOR.set_dps(0)
    RIGHT_MOTOR.set_dps(0)
    busy_sleep(0.02)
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
# SHARED DRIVE CORE
#
# Both drive_forward/_xy and drive_backward/_xy call this so the PID,
# threading, and braking logic live in exactly one place.
#
# sign =  1 → forward
# sign = -1 → backward
# Returns the average encoder distance actually driven (degrees).
# ==========================================================================
def _drive_core(distance_cm: float, sign: int,
                wall_align: bool, target_wall_cm: float) -> None:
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
            avg_deg = (abs(LEFT_MOTOR.get_encoder()) +
                       abs(RIGHT_MOTOR.get_encoder())) / 2
            if avg_deg >= target_deg:
                done.set()
                return
            busy_sleep(dt)

    def correction_loop():
        BASE_SPEED = 300
        MAX_SPEED  = 500
        integral   = 0.0
        prev_error = 0.0
        barrier.wait()
        while not done.is_set():
            # Gyro heading correction
            gyro_error  = (gyro_angle() - GLOBAL_ZERO) - CURRENT_HEADING
            integral   += gyro_error * dt
            derivative  = (gyro_error - prev_error) / dt
            prev_error  = gyro_error
            gyro_corr   = ((DRIVE_KP * gyro_error) +
                           (DRIVE_KI * integral) +
                           (DRIVE_KD * derivative))
            gyro_corr   = max(-80, min(80, gyro_corr))

            # Ultrasonic wall-align speed trim
            us_trim = 0.0
            if wall_align and target_wall_cm is not None:
                us_val = us_distance_cm()
                if us_val is not None:
                    us_error = us_val - target_wall_cm
                    # forward: closer → slow down; backward: farther → slow down
                    us_trim = max(-50, min(50, US_ALIGN_KP * us_error * sign))

            eff_base = max(50, BASE_SPEED - us_trim)

            if sign == 1:   # forward
                l = max(0, min(MAX_SPEED,
                               round(eff_base + MOTOR_TRIM - gyro_corr)))
                r = max(0, min(MAX_SPEED,
                               round(eff_base - MOTOR_TRIM + gyro_corr)))
                LEFT_MOTOR.set_dps(l)
                RIGHT_MOTOR.set_dps(r * right_sign)
            else:           # backward
                l = min(0, max(-eff_base,
                               round(-eff_base - MOTOR_TRIM - gyro_corr)))
                r = min(0, max(-eff_base,
                               round(-eff_base + MOTOR_TRIM + gyro_corr)))
                if abs(gyro_error) > 0.3:
                    direction = "RIGHT" if gyro_error > 0 else "LEFT"
                    print(f"  [bwd] drift {direction} | "
                          f"err={gyro_error:+.2f}° corr={gyro_corr:+.1f} "
                          f"L={l} R={r}")
                LEFT_MOTOR.set_dps(l)
                RIGHT_MOTOR.set_dps(r * right_sign)

            busy_sleep(dt)

    t_w = threading.Thread(target=distance_watcher)
    t_c = threading.Thread(target=correction_loop)
    t_w.start(); t_c.start()
    t_w.join();  t_c.join()
    _brake_motors()


def _us_verify(label: str, us_before, us_after,
               distance_cm: float, sign: int) -> bool:
    """
    Verify the ultrasonic wall changed by distance_cm ± US_VERIFY_TOLERANCE_CM.
    sign =  1 → forward  (wall should get closer → us_before - us_after > 0)
    sign = -1 → backward (wall should get farther → us_after - us_before > 0)
    """
    print(f"[{label}] us_after={us_after} cm")
    if us_before is None or us_after is None:
        print(f"[{label}] WARNING: ultrasonic unreadable — skipping verification.")
        return True
    actual   = (us_before - us_after) if sign == 1 else (us_after - us_before)
    ok       = abs(actual - distance_cm) <= US_VERIFY_TOLERANCE_CM
    print(f"[{label}] {'OK' if ok else 'BLOCKED'} — "
          f"wall changed {actual:.2f} cm "
          f"(expected {distance_cm:.2f} cm, "
          f"diff={actual - distance_cm:+.2f} cm)")
    return ok


# ==========================================================================
# DRIVE FORWARD — no position tracking
# ==========================================================================
def drive_forward(distance_cm: float,
                  wall_align: bool = False,
                  target_wall_cm: float = None) -> bool:

    us_before = us_distance_cm()
    print(f"[fwd] us_before={us_before} cm  target_dist={distance_cm} cm")

    if wall_align and target_wall_cm is None and us_before is not None:
        target_wall_cm = us_before
        print(f"[fwd] wall_align target locked to {target_wall_cm:.2f} cm")

    _drive_core(distance_cm, sign=1,
                wall_align=wall_align, target_wall_cm=target_wall_cm)
    return _us_verify("fwd", us_before, us_distance_cm(), distance_cm, sign=1)


# ==========================================================================
# DRIVE FORWARD XY — same as above + dead-reckoning position update
# ==========================================================================
def drive_forward_xy(distance_cm: float,
                     wall_align: bool = False,
                     target_wall_cm: float = None) -> bool:

    us_before = us_distance_cm()
    print(f"[fwd_xy] us_before={us_before} cm  target_dist={distance_cm} cm")

    if wall_align and target_wall_cm is None and us_before is not None:
        target_wall_cm = us_before
        print(f"[fwd_xy] wall_align target locked to {target_wall_cm:.2f} cm")

    _drive_core(distance_cm, sign=1,
                wall_align=wall_align, target_wall_cm=target_wall_cm)

    us_after = us_distance_cm()
    ok       = _us_verify("fwd_xy", us_before, us_after, distance_cm, sign=1)
    _update_position(distance_cm)   # always update position even if verify warns
    return ok


# ==========================================================================
# DRIVE BACKWARD — no position tracking
# ==========================================================================
def drive_backward(distance_cm: float,
                   wall_align: bool = False,
                   target_wall_cm: float = None) -> bool:

    us_before = us_distance_cm()
    print(f"[bwd] us_before={us_before} cm  target_dist={distance_cm} cm")

    if wall_align and target_wall_cm is None and us_before is not None:
        target_wall_cm = us_before
        print(f"[bwd] wall_align target locked to {target_wall_cm:.2f} cm")

    _drive_core(distance_cm, sign=-1,
                wall_align=wall_align, target_wall_cm=target_wall_cm)
    return _us_verify("bwd", us_before, us_distance_cm(), distance_cm, sign=-1)


# ==========================================================================
# DRIVE BACKWARD XY — same as above + dead-reckoning position update
# ==========================================================================
def drive_backward_xy(distance_cm: float,
                      wall_align: bool = False,
                      target_wall_cm: float = None) -> bool:

    us_before = us_distance_cm()
    print(f"[bwd_xy] us_before={us_before} cm  target_dist={distance_cm} cm")

    if wall_align and target_wall_cm is None and us_before is not None:
        target_wall_cm = us_before
        print(f"[bwd_xy] wall_align target locked to {target_wall_cm:.2f} cm")

    _drive_core(distance_cm, sign=-1,
                wall_align=wall_align, target_wall_cm=target_wall_cm)

    us_after = us_distance_cm()
    ok       = _us_verify("bwd_xy", us_before, us_after, distance_cm, sign=-1)
    _update_position(-distance_cm)  # negative: moving backward
    return ok


# ==========================================================================
# GYRO-CORRECTED IN-PLACE ROTATION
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

    _brake_motors()

    raw_now     = gyro_angle_avg()
    GLOBAL_ZERO = raw_now - CURRENT_HEADING
    print(f"[gyro] re-sync: raw={raw_now:.2f}° "
          f"GLOBAL_ZERO={GLOBAL_ZERO:.2f}° heading={CURRENT_HEADING:.2f}°")


# ==========================================================================
# ALIGN — rotate to an absolute heading relative to GLOBAL_ZERO
#
# Reads the live gyro directly so any CURRENT_HEADING float drift is
# irrelevant. If the delta is larger than TURN_TOLERANCE_DEG, rotate()
# is called which re-syncs GLOBAL_ZERO afterwards.
# If already within tolerance, state is cleaned up without moving.
# ==========================================================================
def align(target_angle: float = 0.0):
    global CURRENT_HEADING, GLOBAL_ZERO

    # Read live physical heading — not CURRENT_HEADING software counter
    current_abs = gyro_angle() - GLOBAL_ZERO
    delta       = target_angle - current_abs

    print(f"[align] current={current_abs:.2f}° target={target_angle:.2f}° "
          f"delta={delta:+.2f}°")

    if abs(delta) > TURN_TOLERANCE_DEG:
        # rotate() adds delta to CURRENT_HEADING and re-syncs GLOBAL_ZERO
        rotate(delta)
        # Confirm final position
        final_abs = gyro_angle() - GLOBAL_ZERO
        print(f"[align] settled at {final_abs:.2f}° "
              f"(residual={final_abs - target_angle:+.2f}°)")
    else:
        # Already on target — sync state without moving
        CURRENT_HEADING = target_angle
        raw_now         = gyro_angle_avg()
        GLOBAL_ZERO     = raw_now - CURRENT_HEADING
        print(f"[align] on target — GLOBAL_ZERO re-synced to {GLOBAL_ZERO:.2f}°")


# ==========================================================================
# CONVEYOR HELPERS
# ==========================================================================
def pickup_brick():
    CONVEYOR.set_position_relative(180)


def throw_brick():
    CONVEYOR.set_dps(200)
    CONVEYOR.set_position_relative(-220)


# ==========================================================================
# NAMED MOVEMENT SHORTCUTS
# ==========================================================================
def turn_90_right():  rotate(90);  align(90)
def turn_90_left():   rotate(-90); align(-90)
def turn_180():       rotate(180); align(180)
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
    return math.sqrt((r - cr) ** 2 + (g - cg) ** 2 + (b - cb) ** 2)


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
        rotate(90);           align(90);   busy_sleep(0.1)
        drive_forward(12);    busy_sleep(0.1)
        rotate(90);           align(180);  busy_sleep(0.1)
        drive_forward(24);    busy_sleep(0.5)
        pickup_brick();       busy_sleep(3)
        drive_forward(8);     busy_sleep(0.1)
        pickup_brick()
        busy_sleep(2)
        drive_backward(35);   busy_sleep(0.1)
        rotate(90);           align(270);  busy_sleep(0.1)
        drive_forward(29);    busy_sleep(0.1)
        rotate(90);           align(0);    busy_sleep(0.1)
        drive_forward(32)
        block_picked_up = True


def main_hardcode_brick_to_first_room():
    drive_forward(34)


def hardcode_first_room_to_second_room():
    drive_backward(16)
    rotate(30);   align(30);   drive_forward(5)
    rotate(30);   align(60);   drive_forward(5)
    rotate(30);   align(90);   drive_forward(36)
    busy_sleep(0.1)
    rotate(-90);  align(0);    busy_sleep(0.1)
    drive_forward(12);         busy_sleep(0.1)


def hardcode_second_room_to_third_room():
    drive_backward(12); busy_sleep(0.1)
    rotate(90);  align(90);   busy_sleep(0.1)
    drive_forward(24.5); busy_sleep(0.1)
    rotate(90);  align(180);  busy_sleep(0.1)
    drive_forward(12)


def hardcode_third_room_to_mid():
    drive_backward(12); busy_sleep(0.1)
    rotate(-90); align(90);   busy_sleep(0.1)
    drive_forward(12.25); busy_sleep(0.1)
    rotate(90);  align(180);  busy_sleep(0.1)
    drive_forward(12)


def hardcode_mid_room_to_end():
    drive_backward(12); busy_sleep(0.1)
    rotate(-90); align(90);   busy_sleep(0.1)
    drive_forward(12.25); busy_sleep(0.1)
    rotate(90);  align(180);  busy_sleep(0.1)
    drive_forward(12)


# ==========================================================================
# ROOM NAVIGATION
# ==========================================================================
def room_navigation():
    forward_const = 0
    forward_cm    = 3.0
    entry_heading = CURRENT_HEADING

    while True:
        print(f"\n[room_navigation] sweep #{forward_const + 1} "
              f"(total forward: {forward_cm * forward_const:.1f} cm)")

        color, sensor_angle = sweep_and_detect()
        print(f"  Returning sensor to logical 0° (raw {MOTOR_HOME_OFFSET})...")
        rotate_sensor_to(0)

        if color == "green":
            approach_cm = _forward_distance_for_angle(sensor_angle)
            print(f"  GREEN at {sensor_angle}° → approach {approach_cm:.2f} cm")

            if approach_cm > 0.01:
                drive_forward(approach_cm)

            robot_rotation = -(sensor_angle - SWEEP_CENTRE_ANGLE)
            if abs(robot_rotation) > 0.5:
                print(f"  Rotating {robot_rotation:+.1f}° to face target...")
                rotate(robot_rotation)
                align(entry_heading + robot_rotation)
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
                align(entry_heading)
                busy_sleep(0.1)

            if approach_cm > 0.01:
                drive_backward(approach_cm)

            total_reverse = forward_cm * forward_const
            if total_reverse > 0.01:
                drive_backward(total_reverse)

            print("  Done — room navigation complete.")
            break

        elif color == "red":
            print(f"  RED at {sensor_angle}°.")
            total_reverse = forward_cm * forward_const
            if total_reverse > 0:
                drive_backward(total_reverse)
                forward_const = 0
            print("  Done — room navigation complete.")
            break

        else:
            print(f"  Nothing actionable — driving forward {forward_cm} cm.")
            drive_forward(forward_cm)
            forward_const += 1


# ==========================================================================
# ENTRY POINT
# ==========================================================================
if __name__ == "__main__":
    init_gyro_zero()
    go_pickup_blocks()