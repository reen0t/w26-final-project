from utils.brick import Motor, EV3GyroSensor, EV3ColorSensor, TouchSensor, configure_ports, busy_sleep
import math
import threading
import color_detector
from config_ports import COLOR_SENSOR, TOUCH_SENSOR, GYRO, LEFT_MOTOR, RIGHT_MOTOR, CONVEYOR, ROTATING_MOTOR as COLOR_SENSOR, TOUCH_SENSOR, GYRO, LEFT_MOTOR, RIGHT_MOTOR, CONVEYOR, ROTATING_MOTOR
from color_detector import identify_color

MEASUREMENT_NB       = 8
SWEEP_ANGLE          = -30
ROTATING_MOTOR_SPEED = 150
# The sensor angle (cumulative degrees) that is directly in front of the
# robot — green found here means drive forward the most before rotating.
SWEEP_CENTRE_ANGLE = -60.0
# Maximum forward distance driven when green is at SWEEP_CENTRE_ANGLE.
# Tapers linearly to 0 cm as the angle moves away from centre.
SWEEP_CREEP_MAX_CM = 5.0


# ==========================================================================
# ROTATING MOTOR HELPERS
# ==========================================================================
def rotate_sensor_to(absolute_position: int):
    """
    Move the rotating sensor motor to an absolute position.
    Speed-capped and fully blocking — caller is guaranteed the motor
    has reached its target before this function returns.
    """
    ROTATING_MOTOR.set_limits(dps=ROTATING_MOTOR_SPEED)
    ROTATING_MOTOR.set_position(absolute_position)
    busy_sleep(0.3)
    ROTATING_MOTOR.wait_is_stopped()

def rotate_sensor_relative(delta_degrees: int):
    """
    Move the rotating sensor motor by a relative amount.
    Same reliability guarantees as rotate_sensor_to().
    """
    ROTATING_MOTOR.set_limits(dps=ROTATING_MOTOR_SPEED)
    ROTATING_MOTOR.set_position_relative(delta_degrees)
    busy_sleep(0.3)
    ROTATING_MOTOR.wait_is_stopped()

def sweep_and_detect():
    """
    Sweep the rotating sensor motor MEASUREMENT_NB steps of SWEEP_ANGLE
    degrees each. At each step, identify the color using Euclidean distance.
    The robot does NOT move during the sweep.
    Skips yellow (not actionable), acts on red or green immediately.
    Returns (color, cumulative_angle) for red/green, or (None, 0) if the
    full sweep completes with only yellow readings.
    """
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
