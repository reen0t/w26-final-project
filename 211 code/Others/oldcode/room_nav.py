from utils.brick import Motor, EV3GyroSensor, EV3ColorSensor, TouchSensor, configure_ports, busy_sleep
import math
import threading
from config_ports import COLOR_SENSOR, TOUCH_SENSOR, GYRO, LEFT_MOTOR, RIGHT_MOTOR, CONVEYOR, ROTATING_MOTOR as COLOR_SENSOR, TOUCH_SENSOR, GYRO, LEFT_MOTOR, RIGHT_MOTOR, CONVEYOR, ROTATING_MOTOR
from movement import drive_backward, drive_forward, rotate
from color_sweeping import sweep_and_detect, rotate_sensor_to, SWEEP_CENTRE_ANGLE, _forward_distance_for_angle
from conveyor import throw_brick

def room_navigation():
    """
    Continuously sweep for colors and drive accordingly.

    GREEN detected — sequence:
        1. Sensor returns to 0°.
        2. Robot drives STRAIGHT FORWARD by the tent-function amount based
           on where green was found (peak at SWEEP_CENTRE_ANGLE, min at edges).
        3. Robot rotates to face the green target.
        4. Robot drives 2.5 cm forward (post-rotation approach toward target).
        5. Robot drops the brick.
        6. Robot drives 2 cm backward after throwing.
        7. Robot drives backward the remaining 0.5 cm to fully undo step 4.
        8. Robot rotates back to original heading.
        9. Robot drives backward to undo the initial straight approach (step 2).
        10. Robot reverses all room_navigation forward progress exactly.

    RED detected:
        - Robot reverses all accumulated forward distance back to start.
        - Loop ends.

    Full sweep with only yellow / nothing actionable:
        - Robot drives forward 3 cm and sweeps again.
    """
    forward_const = 0
    forward_cm    = 3.0

    while True:
        print(f"\n[room_navigation] sweep #{forward_const + 1} "
              f"(total forward so far: {forward_cm * forward_const:.1f} cm)")

        color, sensor_angle = sweep_and_detect()

        print("  Returning sensor to 0°...")
        rotate_sensor_to(0)

        # ── GREEN ──────────────────────────────────────────────────────────
        if color == "green":
            approach_cm = _forward_distance_for_angle(sensor_angle)
            print(f"  GREEN at sensor angle {sensor_angle}° → "
                  f"approach distance {approach_cm:.2f} cm.")

            # 1. Drive straight forward based on how central the angle is
            if approach_cm > 0.01:
                print(f"  Driving forward {approach_cm:.2f} cm (straight, before rotating)...")
                drive_forward(approach_cm)

            # 2. Rotate to face the green target
            robot_rotation = -(sensor_angle - SWEEP_CENTRE_ANGLE)
            if abs(robot_rotation) > 0.5:
                print(f"  Rotating {robot_rotation:+.1f}° to face target...")
                rotate(robot_rotation)
                busy_sleep(0.1)
            else:
                print("  Target is straight ahead — no rotation needed.")

            # 3. Drive 2.5 cm forward (post-rotation approach toward target)
            POST_ROTATION_CM = 2.5
            print(f"  Driving {POST_ROTATION_CM} cm forward to approach target...")
            drive_forward(POST_ROTATION_CM)

            # 4. Drop the brick
            print("  Throwing brick...")
            rotate_sensor_to(0)
            throw_brick()
            busy_sleep(1.0)

            # 5. Drive 2 cm backward after throwing
            THROW_BACKUP_CM = 2.0
            print(f"  Reversing {THROW_BACKUP_CM} cm after throw...")
            drive_backward(THROW_BACKUP_CM)

            # 6. Drive backward to fully undo the post-rotation approach (step 3)
            #    We already reversed THROW_BACKUP_CM, so only the remainder is left.
            remaining_post_rotation = POST_ROTATION_CM - THROW_BACKUP_CM
            if remaining_post_rotation > 0.01:
                print(f"  Reversing remaining {remaining_post_rotation:.2f} cm "
                      f"to fully undo post-rotation advance...")
                drive_backward(remaining_post_rotation)

            # 7. Rotate back to original heading BEFORE reversing the straight approach
            if abs(robot_rotation) > 0.5:
                print(f"  Rotating back {-robot_rotation:+.1f}°...")
                rotate(-robot_rotation)
                busy_sleep(0.1)

            # 8. Drive backward to undo the initial straight approach (before rotation)
            if approach_cm > 0.01:
                print(f"  Reversing straight approach distance {approach_cm:.2f} cm...")
                drive_backward(approach_cm)

            # 9. Reverse all room_navigation forward progress exactly
            total_reverse = forward_cm * forward_const
            if total_reverse > 0.01:
                print(f"  Reversing {total_reverse:.1f} cm back to start...")
                drive_backward(total_reverse)

            print("  Done — room navigation complete.")
            break

        # ── RED ────────────────────────────────────────────────────────────
        elif color == "red":
            print(f"  RED at sensor angle {sensor_angle}°.")
            total_reverse = forward_cm * forward_const
            if total_reverse > 0:
                print(f"  Reversing {total_reverse:.1f} cm back to start...")
                drive_backward(total_reverse)
                forward_const = 0
            else:
                print("  No forward distance to reverse.")
            print("  Done — room navigation complete.")
            break

        # ── ALL YELLOW / NOTHING ACTIONABLE ────────────────────────────────
        else:
            print(f"  No red/green found — driving forward {forward_cm} cm.")
            drive_forward(forward_cm)
            forward_const += 1
