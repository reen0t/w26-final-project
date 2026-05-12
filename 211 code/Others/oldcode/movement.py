"""
Robot control module.

Configures all motors and sensors, provides gyro-based alignment,
PID-controlled forward/backward driving, and ultrasonic distance driving.

Port layout:
  Motors  - A: left, B: right, C: conveyor, D: rotating
  Sensors - 1: color, 2: touch, 3: gyro, 4: ultrasonic
"""

from __future__ import annotations

import time
import math

from utils.brick import (
    configure_ports,
    Motor,
    TouchSensor,
    EV3ColorSensor,
    EV3GyroSensor,
    EV3UltrasonicSensor,
)

# ---------------------------------------------------------------------------
# Port configuration
# ---------------------------------------------------------------------------

(
    COLOR_SENSOR,
    TOUCH_SENSOR,
    GYRO_SENSOR,
    ULTRASONIC_SENSOR,
    LEFT_MOTOR,
    RIGHT_MOTOR,
    CONVEYOR_MOTOR,
    ROTATING_MOTOR,
) = configure_ports(
    PORT_1=EV3ColorSensor,
    PORT_2=TouchSensor,
    PORT_3=EV3GyroSensor,
    PORT_4=EV3UltrasonicSensor,
    PORT_A=Motor,
    PORT_B=Motor,
    PORT_C=Motor,
    PORT_D=Motor,
)

# ---------------------------------------------------------------------------
# Physical constants
# ---------------------------------------------------------------------------

WHEEL_DIAMETER_CM   = 5.6          # adjust to your wheel size
WHEEL_CIRCUMFERENCE = math.pi * WHEEL_DIAMETER_CM
DEGREES_PER_CM      = 360.0 / WHEEL_CIRCUMFERENCE

ALIGN_INTERVAL_CM   = 5.0          # re-align every N centimetres driven

# ---------------------------------------------------------------------------
# Gyro – establish global zero
# ---------------------------------------------------------------------------

_GYRO_OFFSET: float = 0.0   # raw gyro value that corresponds to "our" 0°


def _raw_heading() -> float:
    """Read the raw absolute heading directly from the sensor."""
    val = GYRO_SENSOR.get_both_measure()
    if val is None:
        return _GYRO_OFFSET   # return offset so net heading stays 0 on error
    return float(val[0])


def reset_gyro() -> None:
    """
    Zero the gyro by recording the current raw reading as the offset.
    All subsequent get_heading() calls subtract this offset, so the
    heading right after reset_gyro() is always 0°.

    Call this whenever you want to re-establish a new global zero.
    """
    global _GYRO_OFFSET
    GYRO_SENSOR.wait_ready()
    _GYRO_OFFSET = _raw_heading()
    print(f"Gyro zeroed (raw offset = {_GYRO_OFFSET:.1f}°). Current heading: 0°.")


def get_heading() -> float:
    """Return the heading in degrees relative to the last reset_gyro() call."""
    return _raw_heading() - _GYRO_OFFSET


# Establish zero at program start
reset_gyro()

# ---------------------------------------------------------------------------
# Alignment
# ---------------------------------------------------------------------------

# PID constants for alignment
ALIGN_KP   = 2.5
ALIGN_KI   = 0.0
ALIGN_KD   = 1.0

ALIGN_TOLERANCE_DEG = 0.5   # stop aligning when error is within this range
ALIGN_MAX_POWER     = 40    # cap motor power used during alignment
ALIGN_TIMEOUT       = 3.0   # seconds before giving up


def align(target_angle: float) -> None:
    """
    Rotate the robot in place until the gyro reads *target_angle* degrees
    (relative to the gyro zero established at startup).

    Uses a PD controller driving LEFT and RIGHT motors with set_power().

    Parameters
    ----------
    target_angle : float
        Desired heading in degrees (e.g. 0 = forward, 90 = left turn).
    """
    integral   = 0.0
    prev_error = 0.0
    start_time = time.time()

    while True:
        heading = get_heading()
        error   = target_angle - heading

        # Normalise error to [-180, 180]
        error = (error + 180) % 360 - 180

        if abs(error) <= ALIGN_TOLERANCE_DEG:
            break
        if (time.time() - start_time) > ALIGN_TIMEOUT:
            print(f"[align] Timeout reaching {target_angle}° (current: {heading:.1f}°)")
            break

        integral  += error
        derivative = error - prev_error
        prev_error = error

        correction = (ALIGN_KP * error
                      + ALIGN_KI * integral
                      + ALIGN_KD * derivative)

        # Clamp correction
        correction = max(-ALIGN_MAX_POWER, min(ALIGN_MAX_POWER, correction))

        # Positive correction → rotate left (left motor backward, right forward)
        LEFT_MOTOR.set_power(-correction)
        RIGHT_MOTOR.set_power(correction)

        time.sleep(0.02)

    # Stop motors after alignment
    LEFT_MOTOR.set_power(0)
    RIGHT_MOTOR.set_power(0)


# ---------------------------------------------------------------------------
# Internal drive helpers
# ---------------------------------------------------------------------------

def _drive_distance(
    distance_cm: float,
    base_power: int,
    target_angle: float,
    kp: float,
    ki: float,
    kd: float,
) -> None:
    """
    Drive straight for *distance_cm* centimetres using a PID loop on the
    motor encoders for speed control and calling align() every
    ALIGN_INTERVAL_CM to keep the heading true.

    Parameters
    ----------
    distance_cm   : total distance to travel (positive value)
    base_power    : base motor power (positive = forward, negative = backward)
    target_angle  : heading the robot must maintain
    kp, ki, kd    : PID constants for the speed / distance controller
    """
    total_degrees = distance_cm * DEGREES_PER_CM

    # Reset encoders so we measure from 0
    LEFT_MOTOR.reset_encoder()
    RIGHT_MOTOR.reset_encoder()

    integral         = 0.0
    prev_error       = 0.0
    driven_cm        = 0.0
    last_align_cm    = 0.0

    sign = 1 if base_power >= 0 else -1

    while True:
        left_enc  = abs(LEFT_MOTOR.get_encoder())
        right_enc = abs(RIGHT_MOTOR.get_encoder())
        avg_enc   = (left_enc + right_enc) / 2.0

        driven_cm = avg_enc / DEGREES_PER_CM

        if driven_cm >= distance_cm:
            break

        # --- Re-align every ALIGN_INTERVAL_CM ---
        if (driven_cm - last_align_cm) >= ALIGN_INTERVAL_CM:
            LEFT_MOTOR.set_power(0)
            RIGHT_MOTOR.set_power(0)
            align(target_angle)
            last_align_cm = driven_cm
            # Re-reset encoders to avoid drift accumulation (offset by already driven)
            # We keep a running total via driven_cm, so just continue.

        # --- PID on remaining distance ---
        remaining_cm = distance_cm - driven_cm
        error        = remaining_cm  # error shrinks to 0 as we approach target

        integral     = max(-50, min(50, integral + error))   # anti-windup
        derivative   = error - prev_error
        prev_error   = error

        power_output = kp * error + ki * integral + kd * derivative
        power_output = max(10, min(abs(base_power), abs(power_output)))  # floor/cap
        power_output *= sign

        LEFT_MOTOR.set_power(power_output)
        RIGHT_MOTOR.set_power(power_output)

        time.sleep(0.02)

    # Stop
    LEFT_MOTOR.set_power(0)
    RIGHT_MOTOR.set_power(0)

    # Final alignment after driving
    align(target_angle)


# ---------------------------------------------------------------------------
# Public drive functions
# ---------------------------------------------------------------------------

# PID constants for driving forward
FORWARD_KP = 4.0
FORWARD_KI = 0.1
FORWARD_KD = 0.5

# PID constants for driving backward (can differ from forward)
BACKWARD_KP = 3.5
BACKWARD_KI = 0.1
BACKWARD_KD = 0.5

DRIVE_BASE_POWER = 50   # default power percentage for driving


def drive_forward(
    distance_cm: float,
    target_angle: float = 0.0,
    base_power: int = DRIVE_BASE_POWER,
) -> None:
    """
    Drive forward *distance_cm* centimetres while keeping the heading
    *target_angle* (uses the gyro PID alignment every ALIGN_INTERVAL_CM).

    Parameters
    ----------
    distance_cm  : distance to drive forward (positive)
    target_angle : heading to maintain in degrees (default 0 = straight ahead)
    base_power   : motor power percentage (default DRIVE_BASE_POWER)
    """
    print(f"[drive_forward] {distance_cm:.1f} cm @ {target_angle}°")
    _drive_distance(
        distance_cm=abs(distance_cm),
        base_power=abs(base_power),
        target_angle=target_angle,
        kp=FORWARD_KP,
        ki=FORWARD_KI,
        kd=FORWARD_KD,
    )


def drive_backward(
    distance_cm: float,
    target_angle: float = 0.0,
    base_power: int = DRIVE_BASE_POWER,
) -> None:
    """
    Drive backward *distance_cm* centimetres while keeping the heading
    *target_angle* (uses the gyro PID alignment every ALIGN_INTERVAL_CM).

    Parameters
    ----------
    distance_cm  : distance to drive backward (positive value)
    target_angle : heading to maintain in degrees (default 0)
    base_power   : motor power percentage (default DRIVE_BASE_POWER)
    """
    print(f"[drive_backward] {distance_cm:.1f} cm @ {target_angle}°")
    _drive_distance(
        distance_cm=abs(distance_cm),
        base_power=-abs(base_power),   # negative → backward
        target_angle=target_angle,
        kp=BACKWARD_KP,
        ki=BACKWARD_KI,
        kd=BACKWARD_KD,
    )


# ---------------------------------------------------------------------------
# drive_to – ultrasonic distance control
# ---------------------------------------------------------------------------

DRIVE_TO_KP        = 6.0
DRIVE_TO_KI        = 0.05
DRIVE_TO_KD        = 1.0
DRIVE_TO_TOLERANCE = 0.5   # cm – stop when within this distance of target
DRIVE_TO_MAX_POWER = 60
DRIVE_TO_MIN_POWER = 10
DRIVE_TO_TIMEOUT   = 15.0  # seconds


def drive_to(
    target_distance_cm: float,
    target_angle: float = 0.0,
) -> None:
    """
    Drive toward (or away from) a wall until the ultrasonic sensor reads
    *target_distance_cm*.  The direction (forward / backward) is chosen
    automatically based on whether the current reading is greater or less
    than the target.

    A PID loop controls the motor power.  The robot realigns to
    *target_angle* every ALIGN_INTERVAL_CM.

    Parameters
    ----------
    target_distance_cm : desired distance from the wall in centimetres
    target_angle       : heading to maintain while driving (default 0)
    """
    print(f"[drive_to] target={target_distance_cm:.1f} cm from wall @ {target_angle}°")

    integral    = 0.0
    prev_error  = 0.0
    start_time  = time.time()

    LEFT_MOTOR.reset_encoder()
    RIGHT_MOTOR.reset_encoder()
    last_align_enc = 0.0

    while True:
        current_dist = ULTRASONIC_SENSOR.get_cm()
        if current_dist is None:
            time.sleep(0.05)
            continue

        error = current_dist - target_distance_cm   # positive → too far, drive forward
                                                     # negative → too close, drive backward

        if abs(error) <= DRIVE_TO_TOLERANCE:
            print(f"[drive_to] Reached target ({current_dist:.1f} cm).")
            break

        if (time.time() - start_time) > DRIVE_TO_TIMEOUT:
            print(f"[drive_to] Timeout. Current distance: {current_dist:.1f} cm")
            break

        # --- Re-align check ---
        avg_enc = (abs(LEFT_MOTOR.get_encoder()) + abs(RIGHT_MOTOR.get_encoder())) / 2.0
        if (avg_enc - last_align_enc) >= (ALIGN_INTERVAL_CM * DEGREES_PER_CM):
            LEFT_MOTOR.set_power(0)
            RIGHT_MOTOR.set_power(0)
            align(target_angle)
            last_align_enc = avg_enc

        # --- PID ---
        integral   = max(-100, min(100, integral + error))
        derivative = error - prev_error
        prev_error = error

        power = (DRIVE_TO_KP * error
                 + DRIVE_TO_KI * integral
                 + DRIVE_TO_KD * derivative)

        # Enforce minimum power so the robot actually moves
        if abs(power) < DRIVE_TO_MIN_POWER:
            power = math.copysign(DRIVE_TO_MIN_POWER, power)
        power = max(-DRIVE_TO_MAX_POWER, min(DRIVE_TO_MAX_POWER, power))

        LEFT_MOTOR.set_power(power)
        RIGHT_MOTOR.set_power(power)

        time.sleep(0.05)

    LEFT_MOTOR.set_power(0)
    RIGHT_MOTOR.set_power(0)
    align(target_angle)


# ---------------------------------------------------------------------------
# Quick self-test (run this file directly)
# ---------------------------------------------------------------------------

if __name__ == "__main__":
    print("=== Robot Control Self-Test ===")
    print(f"Initial heading: {get_heading():.1f}°")

    print("\n1. Align to 0°")
    align(0)

    print("\n2. Drive forward 20 cm at 0°")
    drive_forward(20, target_angle=0)

    print("\n3. Drive backward 20 cm at 0°")
    drive_backward(20, target_angle=0)

    print("\n4. Drive to 15 cm from wall")
    drive_to(15, target_angle=0)

    print("\nDone.")