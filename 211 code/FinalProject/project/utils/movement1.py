# movement.py
from utils.brick import EV3GyroSensor, TouchSensor, EV3UltrasonicSensor, Motor, configure_ports, busy_sleep
import threading
import math

# ---------------------------------------------------------------------------
# Ports
# ---------------------------------------------------------------------------
LEFT_MOTOR        = Motor(Port="A")
RIGHT_MOTOR       = Motor(Port="B")
GYRO_SENSOR       = EV3GyroSensor(Port=3)
ULTRASONIC_SENSOR = EV3UltrasonicSensor(Port=4)
TOUCH_SENSOR      = TouchSensor(Port=2)

# ---------------------------------------------------------------------------
# Physical constants
# ---------------------------------------------------------------------------
WHEEL_DIAMETER          = 4          # cm
DISTANCE_BETWEEN_WHEELS = 12.9       # cm
WHEEL_CIRCUMFERENCE     = math.pi * WHEEL_DIAMETER
DEGREES_PER_CM          = 360 / WHEEL_CIRCUMFERENCE

# ---------------------------------------------------------------------------
# Speed / tuning
# ---------------------------------------------------------------------------
DRIVING_SPEED        = 400   # dps for straight driving
ALIGNING_SPEED       = 200   # dps for alignment turns
GYRO_SAMPLES_PER_CYCLE = 15

ALIGN_INTERVAL_CM    = 5.0   # re-align every N cm during a drive
ALIGN_TOLERANCE_DEG  = 1.0   # stop aligning when error is within ±1°

# ---------------------------------------------------------------------------
# Gyro helpers
# ---------------------------------------------------------------------------

_GYRO_OFFSET = 0.0   # safety-net offset in case hardware zero isn't perfect


def _raw_read() -> float:
    """Read raw ABS degrees directly from sensor. No offset applied."""
    for _ in range(20):
        val = GYRO_SENSOR.get_value()
        if val is not None:
            # ABS mode -> single int.  BOTH mode -> [abs, dps].  Handle both.
            if isinstance(val, (list, tuple)):
                return float(val[0])
            return float(val)
        busy_sleep(0.05)
    raise RuntimeError("Gyro returned None 20 times in a row.")


def init_gyro_zero():
    """
    Zeros the gyro so get_heading() returns 0 right now.

    Strategy:
      1. Use ABS mode (single integer, no list confusion).
      2. Toggle DPS -> ABS to hardware-reset the accumulator.
      3. Repeat until the raw reading is 0.
      4. Take 20 readings to confirm stable at 0.
      5. Store whatever mean remains as _GYRO_OFFSET (safety net).

    Do NOT move the robot while this runs (~5-10 s).
    """
    global _GYRO_OFFSET

    print("[gyro] Zeroing — do not move the robot...")

    for attempt in range(15):
        # Hardware reset: DPS clears ABS accumulator, ABS restarts from 0
        GYRO_SENSOR.set_mode(EV3GyroSensor.Mode.DPS)
        busy_sleep(1.0)
        GYRO_SENSOR.set_mode(EV3GyroSensor.Mode.ABS)
        busy_sleep(2.0)

        # Wait for valid reading
        reading = None
        for _ in range(50):
            try:
                reading = _raw_read()
                break
            except RuntimeError:
                busy_sleep(0.1)

        if reading is None:
            print(f"[gyro] Attempt {attempt+1}: no reading, retrying...")
            continue

        print(f"[gyro] Attempt {attempt+1}: raw = {reading}")

        if reading != 0:
            print(f"[gyro] Not zero yet, toggling again...")
            continue

        # Reading is 0 — confirm it stays stable for 20 samples
        samples = []
        for _ in range(20):
            samples.append(_raw_read())
            busy_sleep(0.05)

        drift = max(samples) - min(samples)
        mean  = sum(samples) / len(samples)
        print(f"[gyro] Stability check: mean={mean:.2f}  drift={drift:.2f}")

        if drift <= 1.0:
            _GYRO_OFFSET = mean
            print(f"[gyro] Zeroed. Offset={_GYRO_OFFSET:.2f} -> get_heading() = 0")
            return

        print(f"[gyro] Unstable (drift={drift:.2f}), retrying...")

    raise RuntimeError("[gyro] Could not zero gyro after 15 attempts.")


def gyro_angle_avg(n: int = GYRO_SAMPLES_PER_CYCLE) -> float:
    """Trimmed mean of n samples — for stable snapshots only, not inside PID loops."""
    readings = [get_heading() for _ in range(n)]
    if n < 4:
        return sum(readings) / n
    readings.sort()
    trim    = max(1, n // 4)
    trimmed = readings[trim:-trim]
    return sum(trimmed) / len(trimmed)


def get_heading() -> float:
    """Current heading in degrees. 0 = direction robot faced at init_gyro_zero()."""
    return _raw_read() - _GYRO_OFFSET


# ---------------------------------------------------------------------------
# Motor helpers
# ---------------------------------------------------------------------------

def _brake_motors():
    LEFT_MOTOR.set_dps(0)
    RIGHT_MOTOR.set_dps(0)
    busy_sleep(0.02)
    LEFT_MOTOR.set_position_relative(0)
    RIGHT_MOTOR.set_position_relative(0)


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
# Align
# ---------------------------------------------------------------------------

def align(x: float):
    """
    Rotate to exactly x degrees (relative to gyro zero at startup).

    3 power levels:
      error >= 20  → power 20  (fast approach)
      error >= 5   → power 13  (slow approach)
      error >  0   → power 9   (creep)

    After stopping, waits for gyro to settle, then re-checks and corrects
    in a tight loop until the reading is exactly on target.
    """
    while True:
        busy_sleep(0.1)                  # let gyro settle before each pass
        cur_angle = get_heading()
        error = x - cur_angle            # signed: + means need to go right

        print(f"[align] target={x}  current={cur_angle:.1f}  error={error:.1f}")

        if error == 0:
            LEFT_MOTOR.set_power(0)
            RIGHT_MOTOR.set_power(0)
            break

        # Determine direction
        if error > 0:
            sign = 1    # turn right: left+, right-
        else:
            sign = -1   # turn left:  left-, right+

        abs_error = abs(error)

        if abs_error >= 20:
            power = 20
        elif abs_error >= 5:
            power = 13
        else:
            power = 9

        LEFT_MOTOR.set_power( sign * power)
        RIGHT_MOTOR.set_power(-sign * power)

        # Drive until we hit or pass the target
        while True:
            busy_sleep(0.01)
            cur_angle = get_heading()
            remaining = x - cur_angle
            print(f"[align]   cur={cur_angle:.1f}  remaining={remaining:.1f}")

            # Stop if we reached or crossed the target
            if error > 0 and remaining <= 0:
                break
            if error < 0 and remaining >= 0:
                break
            # Also stop if error flipped sign (overshot)
            if abs(remaining) > abs_error:
                break

        LEFT_MOTOR.set_power(0)
        RIGHT_MOTOR.set_power(0)
        busy_sleep(0.3)                  # wait for gyro to settle

        # Check if we landed exactly — if not, loop corrects
        cur_angle = get_heading()
        if cur_angle == x:
            print(f"[align] Done. Final={cur_angle:.1f}°")
            break


# ---------------------------------------------------------------------------
# Drive forward / backward  (re-aligns every ALIGN_INTERVAL_CM)
# ---------------------------------------------------------------------------

FORWARD_KP  = 4.0
FORWARD_KI  = 0.1
FORWARD_KD  = 0.5

BACKWARD_KP = 3.5
BACKWARD_KI = 0.1
BACKWARD_KD = 0.5


def _drive(distance_cm: float, direction: int, target_angle: float,
           kp: float, ki: float, kd: float):
    """
    Internal straight-line drive.

    direction = +1 for forward, -1 for backward.
    Calls align(target_angle) every ALIGN_INTERVAL_CM.
    Uses a PID on remaining distance to ramp power down smoothly.
    """
    total_deg    = abs(distance_cm) * DEGREES_PER_CM
    driven_deg   = 0.0
    last_align   = 0.0

    integral     = 0.0
    prev_error   = 0.0

    LEFT_MOTOR.reset_encoder()
    RIGHT_MOTOR.reset_encoder()

    while True:
        left_enc  = abs(LEFT_MOTOR.get_encoder())
        right_enc = abs(RIGHT_MOTOR.get_encoder())
        driven_deg = (left_enc + right_enc) / 2.0

        if driven_deg >= total_deg:
            break

        # Re-align every ALIGN_INTERVAL_CM
        if (driven_deg - last_align) >= (ALIGN_INTERVAL_CM * DEGREES_PER_CM):
            _brake_motors()
            align(target_angle)
            last_align = driven_deg
            LEFT_MOTOR.reset_encoder()
            RIGHT_MOTOR.reset_encoder()
            driven_deg = 0.0   # encoders were reset; outer total_deg still valid

        # PID on remaining distance
        remaining  = total_deg - driven_deg
        error      = remaining
        integral   = max(-50.0, min(50.0, integral + error))
        derivative = error - prev_error
        prev_error = error

        raw_power  = kp * error + ki * integral + kd * derivative
        power      = max(10, min(DRIVING_SPEED, abs(raw_power))) * direction

        LEFT_MOTOR.set_dps(power)
        RIGHT_MOTOR.set_dps(power)

        busy_sleep(0.02)

    _brake_motors()
    align(target_angle)


def drive_forward(cm: float, target_angle: float = 0.0):
    """Drive forward cm centimetres, re-aligning to target_angle every 5 cm."""
    print(f"[drive_forward] {cm:.1f} cm @ {target_angle}°")
    _drive(cm, +1, target_angle, FORWARD_KP, FORWARD_KI, FORWARD_KD)


def drive_backward(cm: float, target_angle: float = 0.0):
    """Drive backward cm centimetres, re-aligning to target_angle every 5 cm."""
    print(f"[drive_backward] {cm:.1f} cm @ {target_angle}°")
    _drive(cm, -1, target_angle, BACKWARD_KP, BACKWARD_KI, BACKWARD_KD)


# ---------------------------------------------------------------------------
# Drive to a distance from the wall (ultrasonic)
# ---------------------------------------------------------------------------

DRIVE_TO_KP        = 6.0
DRIVE_TO_KI        = 0.05
DRIVE_TO_KD        = 1.0
DRIVE_TO_TOLERANCE = 0.5    # cm
DRIVE_TO_MAX_POWER = 300    # dps
DRIVE_TO_MIN_POWER = 80     # dps — floor so robot doesn't stall
DRIVE_TO_TIMEOUT   = 15.0   # seconds


def drive_to(target_cm: float, target_angle: float = 0.0):
    """
    Drive toward or away from a wall until the ultrasonic sensor reads target_cm.
    Direction is chosen automatically:
      current > target → drive forward (toward wall)
      current < target → drive backward (away from wall)
    Re-aligns every ALIGN_INTERVAL_CM.
    """
    print(f"[drive_to] target={target_cm:.1f} cm from wall @ {target_angle}°")

    integral    = 0.0
    prev_error  = 0.0
    start       = 0.0   # we use busy_sleep so track manually
    elapsed     = 0.0
    step        = 0.05  # seconds per loop tick

    LEFT_MOTOR.reset_encoder()
    RIGHT_MOTOR.reset_encoder()
    last_align_deg = 0.0

    while elapsed < DRIVE_TO_TIMEOUT:
        dist = ULTRASONIC_SENSOR.get_cm()
        if dist is None:
            busy_sleep(step)
            elapsed += step
            continue

        error = dist - target_cm   # positive → too far → go forward
                                   # negative → too close → go backward

        if abs(error) <= DRIVE_TO_TOLERANCE:
            print(f"[drive_to] Reached {dist:.1f} cm (target {target_cm:.1f} cm).")
            break

        # Re-align check
        avg_enc = (abs(LEFT_MOTOR.get_encoder()) + abs(RIGHT_MOTOR.get_encoder())) / 2.0
        if (avg_enc - last_align_deg) >= (ALIGN_INTERVAL_CM * DEGREES_PER_CM):
            _brake_motors()
            align(target_angle)
            last_align_deg = avg_enc

        # PID
        integral   = max(-100.0, min(100.0, integral + error))
        derivative = error - prev_error
        prev_error = error

        power = DRIVE_TO_KP * error + DRIVE_TO_KI * integral + DRIVE_TO_KD * derivative

        # Enforce minimum so robot doesn't stall near target
        if abs(power) < DRIVE_TO_MIN_POWER:
            power = math.copysign(DRIVE_TO_MIN_POWER, power)
        power = max(-DRIVE_TO_MAX_POWER, min(DRIVE_TO_MAX_POWER, power))

        LEFT_MOTOR.set_dps(power)
        RIGHT_MOTOR.set_dps(power)

        busy_sleep(step)
        elapsed += step

    _brake_motors()
    align(target_angle)


# ---------------------------------------------------------------------------
# Entry point — initialise gyro zero on import
# ---------------------------------------------------------------------------
init_gyro_zero()