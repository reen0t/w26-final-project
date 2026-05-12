"""
Color-Guided Robot Navigation — Continuous Loop
================================================
The robot continuously sweeps a color sensor by rotating motor D in
15-degree steps. At each step it takes 5 measurements and classifies
the color. Based on the result it acts, then immediately starts the
next sweep.
 
Behavior (repeats forever until Ctrl+C)
-----------------------------------------
GREEN detected:
    - Return sensor to 0°
    - Turn the robot IN PLACE toward the angle where green was found
    - Drive FORWARD by (found_step × CM_PER_STEP) cm
 
RED detected:
    - Return sensor to 0°
    - Drive REVERSE by the total distance driven forward so far
 
YELLOW detected:
    - Stop and hold — no movement, then resume next sweep
 
NOTHING found after full sweep:
    - Drive FORWARD NO_FIND_DISTANCE_CM cm, then sweep again
 
Turning formula
---------------
To turn the robot by `angle` degrees in place (differential drive):
    arc = (angle / 360) × π × AXLE_WIDTH_CM   [cm each wheel travels]
    motor_deg = (arc / WHEEL_CIRCUMFERENCE) × 360
 
Left wheel goes FORWARD, right wheel goes BACKWARD (or vice versa)
depending on which side the color was found.
 
Ports
-----
    A : Left drive motor
    B : Right drive motor
    D : Color sensor rotation motor
    1 : Color sensor
 
Configuration
-------------
SENSOR_PORT         : color sensor port (1–4)
SIGMA_THRESHOLD     : SD window for color match (default 3)
SAMPLES_PER_STEP    : readings per angle step (default 5)
TWIST_DEGREES       : degrees per sensor sweep step (default 15)
MAX_STEPS           : maximum sweep steps (default 10 = 150 degrees)
DRIVE_DPS           : drive motor speed (deg/sec)
SENSOR_DPS          : sensor rotation motor speed (deg/sec)
CM_PER_STEP         : cm to drive forward per sweep step when green found
WHEEL_CIRCUMFERENCE : wheel circumference in cm (π × wheel diameter)
AXLE_WIDTH_CM       : distance between the two drive wheels in cm
NO_FIND_DISTANCE_CM : cm to drive forward if nothing detected
DELAY_BETWEEN_READS : pause between color readings (seconds)
"""
 
import math
import time
 
# ── User-configurable settings ────────────────────────────────────────────────
SENSOR_PORT          = 1        # color sensor port
SIGMA_THRESHOLD      = 3        # SD window for color matching
SAMPLES_PER_STEP     = 5        # color readings per sweep step
TWIST_DEGREES        = 15       # degrees per sensor sweep step
MAX_STEPS            = 10       # maximum sweep steps (10 × 15 = 150 deg)
DRIVE_DPS            = 300      # drive motor speed (deg/sec)
SENSOR_DPS           = 150      # sensor rotation motor speed (deg/sec)
CM_PER_STEP          = 1.0      # cm forward per sweep step when green found
WHEEL_CIRCUMFERENCE  = 17.6     # cm — π × wheel diameter (adjust to your wheel)
AXLE_WIDTH_CM        = 19.4     # cm — distance between left and right wheels
NO_FIND_DISTANCE_CM  = 3.0      # cm forward if nothing detected
DELAY_BETWEEN_READS  = 0.05     # seconds between color readings
# ─────────────────────────────────────────────────────────────────────────────
 
from utils.brick import EV3ColorSensor, Motor, configure_ports, wait_ready_sensors
 
# ── Calibrated color profiles ─────────────────────────────────────────────────
PROFILES = {
    "RED": {
        "R": {"mean": 0.876345, "sd": 0.018387},
        "G": {"mean": 0.077330, "sd": 0.010433},
        "B": {"mean": 0.046325, "sd": 0.009757},
    },
    "GREEN": {
        "R": {"mean": 0.430096, "sd": 0.004411},
        "G": {"mean": 0.504994, "sd": 0.009111},
        "B": {"mean": 0.064910, "sd": 0.010301},
    },
    "YELLOW": {
        "R": {"mean": 0.582855, "sd": 0.003498},
        "G": {"mean": 0.354495, "sd": 0.002306},
        "B": {"mean": 0.062649, "sd": 0.003167},
    },
}
# ─────────────────────────────────────────────────────────────────────────────
 
 
# ── Normalization ─────────────────────────────────────────────────────────────
def normalize_rgb(r, g, b):
    if any(v is None for v in (r, g, b)):
        return None, None, None
    total = r + g + b
    if total == 0:
        return None, None, None
    return r / total, g / total, b / total
 
 
# ── Color classification ──────────────────────────────────────────────────────
def match_score(nr, ng, nb, profile):
    total_z = 0.0
    for value, ch in zip((nr, ng, nb), ("R", "G", "B")):
        z = abs(value - profile[ch]["mean"]) / profile[ch]["sd"]
        if z > SIGMA_THRESHOLD:
            return None
        total_z += z
    return total_z
 
 
def classify(nr, ng, nb):
    if any(v is None for v in (nr, ng, nb)):
        return "UNKNOWN"
    best_color = "UNKNOWN"
    best_score = float("inf")
    for color_name, profile in PROFILES.items():
        score = match_score(nr, ng, nb, profile)
        if score is not None and score < best_score:
            best_score = score
            best_color = color_name
    return best_color
 
 
def read_color(color_sensor):
    """Take SAMPLES_PER_STEP readings and return the majority-vote color."""
    votes = {}
    for _ in range(SAMPLES_PER_STEP):
        rgb = color_sensor.get_rgb()
        r, g, b = rgb[0], rgb[1], rgb[2]
        nr, ng, nb = normalize_rgb(r, g, b)
        color = classify(nr, ng, nb)
        votes[color] = votes.get(color, 0) + 1
        time.sleep(DELAY_BETWEEN_READS)
    return max(votes, key=votes.get)
 
 
# ── Motor helpers ─────────────────────────────────────────────────────────────
def cm_to_motor_deg(cm):
    """Convert cm of wheel travel to motor encoder degrees."""
    return (cm / WHEEL_CIRCUMFERENCE) * 360.0
 
 
def turn_angle_to_motor_deg(robot_angle_deg):
    """
    Convert a desired robot turn angle (degrees) to motor encoder degrees.
    Each wheel travels an arc = (angle/360) × π × AXLE_WIDTH_CM.
    Motor degrees = (arc / WHEEL_CIRCUMFERENCE) × 360
    """
    arc_cm = (abs(robot_angle_deg) / 360.0) * math.pi * AXLE_WIDTH_CM
    return cm_to_motor_deg(arc_cm)
 
 
def wait_drive(motor_left, motor_right, target_deg, tolerance=5.0, timeout=10.0):
    """Wait until both drive motors reach their target position."""
    start = time.time()
    while time.time() - start < timeout:
        le = motor_left.get_encoder()
        re = motor_right.get_encoder()
        if le is None or re is None:
            time.sleep(0.01)
            continue
        if abs(le - target_deg) < tolerance and abs(re - target_deg) < tolerance:
            break
        time.sleep(0.01)
    time.sleep(0.1)
 
 
def wait_drive_two_targets(motor_left, motor_right, target_l, target_r,
                           tolerance=5.0, timeout=10.0):
    """Wait until each drive motor reaches its own target (used for turns)."""
    start = time.time()
    while time.time() - start < timeout:
        le = motor_left.get_encoder()
        re = motor_right.get_encoder()
        if le is None or re is None:
            time.sleep(0.01)
            continue
        if abs(le - target_l) < tolerance and abs(re - target_r) < tolerance:
            break
        time.sleep(0.01)
    time.sleep(0.1)
 
 
def drive_forward(motor_left, motor_right, cm):
    if cm <= 0:
        return
    deg = cm_to_motor_deg(cm)
    print(f"  >> FORWARD {cm:.2f} cm ({deg:.1f}°)...")
    motor_left.set_limits(dps=DRIVE_DPS)
    motor_right.set_limits(dps=DRIVE_DPS)
    motor_left.reset_encoder()
    motor_right.reset_encoder()
    motor_left.set_position(deg)
    motor_right.set_position(deg)
    wait_drive(motor_left, motor_right, deg)
 
 
def drive_reverse(motor_left, motor_right, cm):
    if cm <= 0:
        return
    deg = cm_to_motor_deg(cm)
    print(f"  >> REVERSE {cm:.2f} cm ({deg:.1f}°)...")
    motor_left.set_limits(dps=DRIVE_DPS)
    motor_right.set_limits(dps=DRIVE_DPS)
    motor_left.reset_encoder()
    motor_right.reset_encoder()
    motor_left.set_position(-deg)
    motor_right.set_position(-deg)
    wait_drive(motor_left, motor_right, -deg)
 
 
def turn_in_place(motor_left, motor_right, robot_angle_deg):
    """
    Rotate the robot in place by robot_angle_deg degrees.
    Positive = turn LEFT (left wheel back, right wheel forward).
    Negative = turn RIGHT (left wheel forward, right wheel back).
 
    Formula:
        arc per wheel = (|angle| / 360) × π × AXLE_WIDTH_CM
        motor_deg     = (arc / WHEEL_CIRCUMFERENCE) × 360
    """
    motor_deg = turn_angle_to_motor_deg(robot_angle_deg)
    direction = 1 if robot_angle_deg > 0 else -1
 
    left_target  = -direction * motor_deg   # left goes back for left turn
    right_target =  direction * motor_deg   # right goes forward for left turn
 
    print(f"  >> TURNING {robot_angle_deg:+.1f}° in place "
          f"(L={left_target:.1f}°, R={right_target:.1f}° motor deg)...")
 
    motor_left.set_limits(dps=DRIVE_DPS)
    motor_right.set_limits(dps=DRIVE_DPS)
    motor_left.reset_encoder()
    motor_right.reset_encoder()
    motor_left.set_position(left_target)
    motor_right.set_position(right_target)
    wait_drive_two_targets(motor_left, motor_right, left_target, right_target)
 
 
def rotate_sensor_to(sensor_motor, degrees):
    """Rotate sensor motor D to an absolute position and wait."""
    sensor_motor.set_limits(dps=SENSOR_DPS)
    sensor_motor.set_position(degrees)
    time.sleep(0.1)
    sensor_motor.wait_is_stopped()
    time.sleep(0.1)
 
 
# ── Sweep helper ──────────────────────────────────────────────────────────────
def do_sweep(color_sensor, sensor_motor):
    """
    Sweep the sensor from 0 to MAX_STEPS × TWIST_DEGREES.
    Returns (found_color, found_step) or ("NONE", None) if nothing found.
    """
    for step in range(1, MAX_STEPS + 1):
        target_angle = step * TWIST_DEGREES
        print(f"  Sweep step {step}/{MAX_STEPS} → {target_angle}°", end="  ")
        rotate_sensor_to(sensor_motor, target_angle)
 
        color = read_color(color_sensor)
        print(f"detected: {color}")
 
        if color in ("GREEN", "RED", "YELLOW"):
            return color, step
 
    return "NONE", None
 
 
# ── Main continuous loop ──────────────────────────────────────────────────────
def main():
    print("Initializing devices, please wait...")
    color_sensor = configure_ports(**{f"PORT_{SENSOR_PORT}": EV3ColorSensor})
    motor_left   = Motor("A")
    motor_right  = Motor("B")
    sensor_motor = Motor("D")
    wait_ready_sensors(debug=True)
 
    motor_left.reset_encoder()
    motor_right.reset_encoder()
    sensor_motor.reset_encoder()
 
    print("All devices ready.")
    print(f"Axle width: {AXLE_WIDTH_CM} cm  |  Wheel circumference: {WHEEL_CIRCUMFERENCE} cm")
    print("Running continuously — press Ctrl+C to stop.\n")
    print("=" * 55)
 
    total_forward_cm = 0.0
    iteration = 0
 
    try:
        while True:
            iteration += 1
            print(f"\n[Iteration {iteration}] Starting sweep...")
 
            found_color, found_step = do_sweep(color_sensor, sensor_motor)
 
            # Always return sensor to 0 before acting
            print("  Returning sensor to 0°...")
            rotate_sensor_to(sensor_motor, 0)
 
            print(f"  Result: {found_color}" +
                  (f" at step {found_step} ({found_step * TWIST_DEGREES}°)"
                   if found_step else ""))
            print("-" * 40)
 
            # ── Act on result ─────────────────────────────────────────────
            if found_color == "GREEN":
                found_angle = found_step * TWIST_DEGREES
                # Turn robot to face the direction where green was found
                # Sensor sweeps to the left (positive = left turn)
                turn_in_place(motor_left, motor_right, found_angle)
                # Drive forward proportional to how far along the sweep it was
                drive_cm = found_step * CM_PER_STEP
                drive_forward(motor_left, motor_right, drive_cm)
                total_forward_cm += drive_cm
                print(f"  Total forward: {total_forward_cm:.2f} cm")
 
            elif found_color == "RED":
                print(f"  RED — reversing {total_forward_cm:.2f} cm...")
                if total_forward_cm > 0:
                    drive_reverse(motor_left, motor_right, total_forward_cm)
                    total_forward_cm = 0.0
                else:
                    print("  No forward distance to reverse.")
 
            elif found_color == "YELLOW":
                print("  YELLOW — holding position.")
                # No movement, just continue to next sweep
 
            else:  # NONE found
                print(f"  Nothing found — driving forward {NO_FIND_DISTANCE_CM} cm.")
                drive_forward(motor_left, motor_right, NO_FIND_DISTANCE_CM)
                total_forward_cm += NO_FIND_DISTANCE_CM
                print(f"  Total forward: {total_forward_cm:.2f} cm")
 
    except KeyboardInterrupt:
        print("\n\nStopped by user.")
        print(f"Total forward distance at stop: {total_forward_cm:.2f} cm")
 
 
if __name__ == "__main__":
    motor_left   = Motor("A")
    motor_right  = Motor("B")
    drive_forward(motor_left, motor_right, 15)
