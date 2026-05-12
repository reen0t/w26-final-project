# movement.py
from utils.brick import EV3GyroSensor, TouchSensor, EV3UltrasonicSensor, Motor, busy_sleep
import threading
import math

# ---------------------------------------------------------------------------
# Ports
# ---------------------------------------------------------------------------
LEFT_MOTOR        = Motor("A")
RIGHT_MOTOR       = Motor("B")
TOUCH_SENSOR      = TouchSensor(2)
GYRO_SENSOR       = EV3GyroSensor(3)
ULTRASONIC_SENSOR = EV3UltrasonicSensor(4)

# ---------------------------------------------------------------------------
# Physical constants
# ---------------------------------------------------------------------------
WHEEL_DIAMETER          = 4
DISTANCE_BETWEEN_WHEELS = 12.9
WHEEL_CIRCUMFERENCE     = math.pi * WHEEL_DIAMETER
DEGREES_PER_CM          = 360 / WHEEL_CIRCUMFERENCE

# ---------------------------------------------------------------------------
# Speed / tuning
# ---------------------------------------------------------------------------
DRIVING_SPEED      = 400
ALIGN_INTERVAL_CM  = 5.0

FORWARD_KP  = 4.0
FORWARD_KI  = 0.1
FORWARD_KD  = 0.5

BACKWARD_KP = 3.5
BACKWARD_KI = 0.1
BACKWARD_KD = 0.5

DRIVE_TO_TOLERANCE = 0.5   # cm — stop when within this of target
DRIVE_TO_TIMEOUT   = 15.0  # seconds before giving up

# ---------------------------------------------------------------------------
# Gyro — absolute zero
# ---------------------------------------------------------------------------
# The EV3 gyro accumulates angle forever. The raw value at startup could be
# anything (47, -312, 2000...). We snapshot it ONCE at startup and subtract
# it from every single read. Everything in this file is relative to that
# snapshot — it is the permanent absolute zero for this run.

_GYRO_ZERO = 0.0   # set once by init_gyro_zero(), never changed again

# If the robot consistently stops a few degrees to the right of the target,
# increase GYRO_TRIM (positive = shift left, negative = shift right).
# Start with 0. Tune in steps of 0.5 until drift is gone.
GYRO_TRIM  = 0.0


def _raw_read() -> float:
    """Read the raw accumulated angle from the sensor (no offset applied)."""
    for _ in range(20):
        val = GYRO_SENSOR.get_value()
        if val is not None:
            if isinstance(val, (list, tuple)):
                return float(val[0])
            return float(val)
        busy_sleep(0.05)
    raise RuntimeError("Gyro returned None 20 times in a row.")


def init_gyro_zero():
    """
    Capture the absolute zero.

    Whatever the gyro reads RIGHT NOW becomes 0 degrees.
    Every get_heading() call for the rest of the program is relative to
    this moment. It does not matter what the raw sensor value is.

    - Called automatically when this file is imported.
    - Robot must be STILL and facing its intended forward direction.
    - Do not call again unless you want to redefine what "forward" means.
    """
    global _GYRO_ZERO
    GYRO_SENSOR.set_mode(EV3GyroSensor.Mode.ABS)
    busy_sleep(1.5)                            # let sensor settle
    samples = [_raw_read() for _ in range(10)]
    _GYRO_ZERO = sum(samples) / len(samples)   # average 10 reads
    print(f"[gyro] Absolute zero locked. Raw={_GYRO_ZERO:.2f} -> get_heading()=0")


def get_heading() -> float:
    """
    Current heading in degrees, always relative to the absolute zero.

      0   = forward  (direction robot faced when init_gyro_zero ran)
      90  = 90 degrees clockwise from forward
     -90  = 90 degrees counter-clockwise from forward
      180 = turned completely around
    """
    return _raw_read() - _GYRO_ZERO - GYRO_TRIM


# ---------------------------------------------------------------------------
# Motor helpers
# ---------------------------------------------------------------------------

def _brake_motors():
    # set_dps(0) cuts power but motors still coast.
    # set_position_relative(0) immediately holds the current position,
    # creating active resistance that kills momentum instantly.
    LEFT_MOTOR.set_power(0)
    RIGHT_MOTOR.set_power(0)
    busy_sleep(0.01)
    LEFT_MOTOR.set_position_relative(0)
    RIGHT_MOTOR.set_position_relative(0)
    busy_sleep(0.05)   # let the hold engage before we read the gyro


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


# ---------------------------------------------------------------------------
# Align — rotate to an angle relative to the absolute zero
# ---------------------------------------------------------------------------

ALIGN_TOLERANCE = 0.5   # degrees — stop when within ±0.5° of target

def align(x: float):
    """
    Rotate in place until get_heading() is within ALIGN_TOLERANCE of x.

    x is ALWAYS relative to the absolute zero set at import time:
      align(0)    -> face original forward direction
      align(90)   -> face 90 degrees clockwise from forward
      align(-90)  -> face 90 degrees counter-clockwise from forward
      align(180)  -> face completely backward

    3 power levels for smooth approach:
      |error| >= 20  -> power 20  (fast sweep)
      |error| >= 5   -> power 13  (slow approach)
      |error| >  0   -> power 9   (final creep)

    After each stop, waits 0.3 s for the gyro to settle, rechecks,
    and corrects if still outside tolerance. Loops until within ±1°.
    """
    while True:
        busy_sleep(0.1)
        cur   = get_heading()
        error = x - cur
        print(f"[align] target={x}  cur={cur:.2f}  error={error:.2f}")

        if abs(error) <= ALIGN_TOLERANCE:
            _brake_motors()
            print(f"[align] Done. heading={get_heading():.2f}")
            break

        sign  = 1 if error > 0 else -1

        # Pick power based on current error — re-evaluated every outer loop pass
        abs_err = abs(error)
        power   = 20 if abs_err >= 20 else (13 if abs_err >= 5 else 7)  # 7 = less coasting on final creep

        LEFT_MOTOR.set_power( sign * power)
        RIGHT_MOTOR.set_power(-sign * power)

        while True:
            busy_sleep(0.01)
            cur       = get_heading()
            remaining = x - cur
            print(f"[align]   cur={cur:.2f}  remaining={remaining:.2f}")

            if error > 0 and remaining <= 0:   break  # crossed going right
            if error < 0 and remaining >= 0:   break  # crossed going left
            if abs(remaining) > abs_err + 2:   break  # growing — overshot

        _brake_motors()
        # Wait for gyro to fully settle — read until 3 consecutive readings
        # agree within 0.5 degrees (gyro still integrates briefly after motors stop)
        busy_sleep(0.3)
        prev = get_heading()
        stable_count = 0
        for _ in range(40):
            busy_sleep(0.05)
            cur_check = get_heading()
            if abs(cur_check - prev) <= 0.5:
                stable_count += 1
                if stable_count >= 3:
                    break
            else:
                stable_count = 0
            prev = cur_check


# ---------------------------------------------------------------------------
# Drive straight with periodic re-alignment
# ---------------------------------------------------------------------------

def _drive(distance_cm: float, direction: int, target_angle: float,
           kp: float, ki: float, kd: float):
    """
    Drive straight for exactly distance_cm centimetres.

    Key fix: encoders are NEVER reset mid-drive. We track a cumulative
    total_driven that keeps adding up even across alignment pauses, so
    the robot always drives the exact requested distance end-to-end.
    """
    target_deg     = abs(distance_cm) * DEGREES_PER_CM  # total degrees to drive
    total_driven   = 0.0   # cumulative degrees driven (never reset)
    last_align_at  = 0.0   # total_driven value when we last aligned
    integral       = 0.0
    prev_remaining = 0.0

    LEFT_MOTOR.reset_encoder()
    RIGHT_MOTOR.reset_encoder()
    left_base  = 0.0   # encoder value at last resume point
    right_base = 0.0

    while True:
        # How far have we gone since the last encoder snapshot?
        left_now  = abs(LEFT_MOTOR.get_encoder())
        right_now = abs(RIGHT_MOTOR.get_encoder())
        segment   = ((left_now - left_base) + (right_now - right_base)) / 2.0
        total_driven_now = total_driven + segment

        if total_driven_now >= target_deg:
            break

        # Re-align every ALIGN_INTERVAL_CM — but preserve cumulative total
        if (total_driven_now - last_align_at) >= (ALIGN_INTERVAL_CM * DEGREES_PER_CM):
            _brake_motors()
            # Commit the segment we just drove into total_driven
            total_driven = total_driven_now
            last_align_at = total_driven
            align(target_angle)
            # Snapshot new encoder baselines so the next segment starts at 0
            left_base  = abs(LEFT_MOTOR.get_encoder())
            right_base = abs(RIGHT_MOTOR.get_encoder())
            continue

        remaining  = target_deg - total_driven_now
        integral   = max(-50.0, min(50.0, integral + remaining))
        derivative = remaining - prev_remaining
        prev_remaining = remaining

        raw_power = kp * remaining + ki * integral + kd * derivative
        power     = max(10, min(DRIVING_SPEED, abs(raw_power))) * direction

        LEFT_MOTOR.set_dps(power)
        RIGHT_MOTOR.set_dps(power)
        busy_sleep(0.02)

    _brake_motors()
    align(target_angle)


def drive_forward(cm: float, target_angle: float = 0.0):
    """
    Drive forward cm centimetres.
    target_angle is relative to the absolute zero (0 = original forward).
    """
    print(f"[drive_forward] {cm:.1f} cm @ {target_angle}deg")
    _drive(cm, +1, target_angle, FORWARD_KP, FORWARD_KI, FORWARD_KD)


def drive_backward(cm: float, target_angle: float = 0.0):
    """
    Drive backward cm centimetres.
    target_angle is relative to the absolute zero (0 = original forward).
    """
    print(f"[drive_backward] {cm:.1f} cm @ {target_angle}deg")
    _drive(cm, -1, target_angle, BACKWARD_KP, BACKWARD_KI, BACKWARD_KD)


# ---------------------------------------------------------------------------
# Drive to a wall distance using the ultrasonic sensor
# ---------------------------------------------------------------------------

def drive_to(target_cm: float, target_angle: float = 0.0):
    """
    Drive until the ultrasonic sensor reads target_cm from the wall.

    Direction is automatic:
      dist > target_cm  ->  too far   -> drive forward  (toward wall)
      dist < target_cm  ->  too close -> drive backward (away from wall)

    3 speed levels:
      gap >= 10 cm  ->  300 dps  (fast)
      gap >=  3 cm  ->  150 dps  (medium)
      gap >   0 cm  ->   80 dps  (creep)

    Re-aligns heading every ALIGN_INTERVAL_CM.
    target_angle is relative to the absolute zero.
    """
    print(f"[drive_to] target={target_cm:.1f} cm @ {target_angle}deg")

    elapsed        = 0.0
    step           = 0.05
    last_align_deg = 0.0

    LEFT_MOTOR.reset_encoder()
    RIGHT_MOTOR.reset_encoder()

    while elapsed < DRIVE_TO_TIMEOUT:
        dist = ULTRASONIC_SENSOR.get_cm()
        if dist is None:
            busy_sleep(step); elapsed += step
            continue

        error = dist - target_cm   # + = too far, - = too close
        print(f"[drive_to] dist={dist:.1f}  error={error:.1f}")

        if abs(error) <= DRIVE_TO_TOLERANCE:
            print(f"[drive_to] Reached {dist:.1f} cm.")
            break

        # Re-align every ALIGN_INTERVAL_CM
        avg_enc = (abs(LEFT_MOTOR.get_encoder()) + abs(RIGHT_MOTOR.get_encoder())) / 2.0
        if (avg_enc - last_align_deg) >= (ALIGN_INTERVAL_CM * DEGREES_PER_CM):
            _brake_motors()
            align(target_angle)
            last_align_deg = avg_enc

        # 3 power levels based on gap size
        abs_error = abs(error)
        if abs_error >= 10:
            power = 300
        elif abs_error >= 3:
            power = 150
        else:
            power = 80

        direction = 1 if error > 0 else -1
        LEFT_MOTOR.set_dps(power * direction)
        RIGHT_MOTOR.set_dps(power * direction)

        busy_sleep(step)
        elapsed += step

    _brake_motors()
    align(target_angle)


# ---------------------------------------------------------------------------
# Lock absolute zero the moment this module is imported
# ---------------------------------------------------------------------------
init_gyro_zero()