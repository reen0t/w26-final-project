"""
Drive forward/backward a set distance, and rotate 90 or 180 degrees.
Motors on port A (left wheel), port B (right wheel), port C (conveyor).
Gyro sensor on port 3 — rate channel integrated by us for drift-free heading.
Color sensor on port 1 identifies colors using Euclidean distance.
Ultrasonic sensor on port 4 faces forward.

HEADING DESIGN:
  We read the RATE channel (deg/s), subtract the measured resting bias,
  and integrate ourselves in a background thread (HEADING_INTEGRATOR).
  All PID loops read heading() — never the raw gyro angle channel.
  After every rotate()/align(), bias is re-measured and integrator snapped.

  align(target): PID targeting heading() == target, short arc always.
  drive_forward/backward(heading=X): align before, every 10 cm, and after.
"""

from utils.brick import (Motor, EV3GyroSensor, EV3ColorSensor,
                         EV3UltrasonicSensor, TouchSensor,
                         configure_ports, busy_sleep)
import math
import threading
import time
import os
import sys


# Emergency stop using touch sensor on port 2
_emergency_stop = False

def emergency_stop():
    global _emergency_stop
    if _emergency_stop:
        return
    _emergency_stop = True
    print("\n[EMERGENCY STOP] Touch sensor pressed – halting all motors.")
    try:
        LEFT_MOTOR.set_dps(0)
        RIGHT_MOTOR.set_dps(0)
        CONVEYOR.set_dps(0)
        ROTATING_MOTOR.set_dps(0)
    except:
        pass
    busy_sleep(0.1)
    os._exit(1)

def _emergency_monitor():
    while True:
        val = TOUCH_SENSOR.get_value()
        if val is not None and val == 1:  # or val > 0
            emergency_stop()
        time.sleep(0.05)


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

# --------------------------------------------------------------------------
# ROBOT CONFIG
# --------------------------------------------------------------------------
WHEEL_DIAMETER_CM      = 4
AXLE_WIDTH_CM          = 12.875
COLOR_SAMPLES          = 20
RIGHT_MOTOR_FLIPPED    = False
WHEEL_CIRCUMFERENCE_CM = math.pi * WHEEL_DIAMETER_CM

# --------------------------------------------------------------------------
# DRIVE PID
# --------------------------------------------------------------------------
MOTOR_TRIM       = 0
DRIVE_KP         = 5.0
DRIVE_KI         = 0.01
DRIVE_KD         = 0.5
DRIVE_BASE_SPEED = 200
DRIVE_CORR_CLAMP = 150

# --------------------------------------------------------------------------
# TURN / ALIGN PID
# --------------------------------------------------------------------------
TURN_KP             = 9.0
TURN_KI             = 0.005
TURN_KD             = 1.2
TURN_TRIM           = 0
TURN_SPEED_MAX      = 220
TURN_SPEED_MIN      = 15
TURN_TOLERANCE_DEG  = 0.3
ALIGN_STABLE_COUNTS = 3
TURN_SCALE = 1

# --------------------------------------------------------------------------
# GYRO INTEGRATOR
# --------------------------------------------------------------------------
INTEGRATOR_HZ       = 100
BIAS_SAMPLES        = 150
DRIVE_CORRECTION_HZ = 50

# --------------------------------------------------------------------------
# ULTRASONIC
# --------------------------------------------------------------------------
US_VERIFY_TOLERANCE_CM = 0.3
US_ALIGN_KP            = 3.0
US_CORRECT_MAX_RETRIES = 3

# --------------------------------------------------------------------------
# DRIVE ALIGN INTERVAL
# --------------------------------------------------------------------------
DRIVE_ALIGN_INTERVAL_CM = 10.0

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

# --------------------------------------------------------------------------
# HARDWARE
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
assert isinstance(LEFT_MOTOR,   Motor),               "LEFT_MOTOR (PORT_A)."
assert isinstance(RIGHT_MOTOR,  Motor),               "RIGHT_MOTOR (PORT_B)."
assert isinstance(CONVEYOR,     Motor),               "CONVEYOR (PORT_C)."


# Start emergency stop monitor
emergency_thread = threading.Thread(target=_emergency_monitor, daemon=True)
emergency_thread.start()
print("[emergency] Touch sensor monitor active – press to stop all motors and exit.")


# ==========================================================================
# HEADING INTEGRATOR
# ==========================================================================
INTEGRATED_HEADING: float = 0.0
GYRO_BIAS:          float = 0.0
_integrator_lock          = threading.Lock()
_integrator_running       = False




def _get_rate() -> float:
    for _ in range(5):
        val = GYRO.get_value()
        if val is not None and len(val) >= 2:
            return float(val[1])
        busy_sleep(0.005)
    return 0.0


def _integrator_thread():
    global INTEGRATED_HEADING
    dt     = 1.0 / INTEGRATOR_HZ
    last_t = time.time()
    while _integrator_running:
        now    = time.time()
        dt_act = now - last_t
        last_t = now
        rate   = _get_rate() - GYRO_BIAS
        with _integrator_lock:
            INTEGRATED_HEADING += rate * dt_act
        elapsed   = time.time() - now
        remaining = dt - elapsed
        if remaining > 0:
            time.sleep(remaining)


def heading() -> float:
    with _integrator_lock:
        return INTEGRATED_HEADING


def _set_heading(value: float):
    global INTEGRATED_HEADING
    with _integrator_lock:
        INTEGRATED_HEADING = value


def measure_bias() -> float:
    print("[gyro] measuring bias — keep robot still...")
    rates = []
    dt    = 1.0 / INTEGRATOR_HZ
    for _ in range(BIAS_SAMPLES):
        rates.append(_get_rate())
        time.sleep(dt)
    rates.sort()
    trim    = max(1, len(rates) // 4)
    trimmed = rates[trim:-trim]
    bias    = sum(trimmed) / len(trimmed)
    print(f"[gyro] bias = {bias:.4f} deg/s")
    return bias


def _resync(logical_heading: float):
    global GYRO_BIAS
    GYRO_BIAS = measure_bias()
    _set_heading(logical_heading)
    print(f"[gyro] resynced heading={logical_heading:.2f}  bias={GYRO_BIAS:.4f}")


def _resync_keep_actual():
    global GYRO_BIAS
    # Wait for any residual motion to die out
    busy_sleep(0.5)
    # Optional: check that the rate is near zero for a few samples
    for _ in range(10):
        if abs(_get_rate()) > 0.5:   # more than 0.5 deg/s still moving
            busy_sleep(0.1)
        else:
            break
    GYRO_BIAS = measure_bias()   # measure resting drift
    # Do NOT change the heading – keep the actual value (which we already forced to target)
    print(f"[gyro] resynced actual={heading():.2f}  bias={GYRO_BIAS:.4f}")

# ==========================================================================
# STATE
# ==========================================================================
CURRENT_HEADING: float = 0.0
ROBOT_X:         float = 0.0
ROBOT_Y:         float = 0.0


def init_gyro_zero():
    global GYRO_BIAS, CURRENT_HEADING, ROBOT_X, ROBOT_Y, _integrator_running
    reset_gyro()
    busy_sleep(1.0)
    GYRO_BIAS       = measure_bias()
    _set_heading(0.0)
    CURRENT_HEADING = 0.0
    ROBOT_X         = 0.0
    ROBOT_Y         = 0.0
    _integrator_running = True
    t = threading.Thread(target=_integrator_thread, daemon=True)
    t.start()
    print(f"[gyro] integrator started  bias={GYRO_BIAS:.4f} deg/s")
    print(f"[pos]  origin (0, 0)")


# ==========================================================================
# GYRO HELPERS (wrappers over integrator)
# ==========================================================================
def gyro_angle() -> float:
    return heading()


def gyro_angle_avg(n: int = 5) -> float:
    vals = [heading() for _ in range(n)]
    return sum(vals) / len(vals)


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
    raise RuntimeError("Gyro did not initialize.")


# ==========================================================================
# ULTRASONIC
# ==========================================================================
def us_distance_cm():
    for _ in range(5):
        val = US_SENSOR.get_value()
        if val is not None:
            return val[0] if isinstance(val, (list, tuple)) else float(val)
        busy_sleep(0.02)
    return None


# ==========================================================================
# MOTOR BRAKE
# ==========================================================================
def _brake_motors():
    LEFT_MOTOR.set_dps(0)
    RIGHT_MOTOR.set_dps(0)
    busy_sleep(0.05)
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
def _run_motor(motor, degrees, speed):
    motor.reset_encoder()
    motor.set_limits(dps=speed)
    motor.set_position(degrees)
    busy_sleep(0.1)
    motor.wait_is_moving()
    motor.wait_is_stopped()


def _run_motors_parallel(left_deg, right_deg, speed):
    t_l = threading.Thread(target=_run_motor, args=(LEFT_MOTOR, left_deg, speed))
    t_r = threading.Thread(target=_run_motor, args=(RIGHT_MOTOR, right_deg, speed))
    t_l.start(); t_r.start()
    t_l.join();  t_r.join()


# ==========================================================================
# ROTATING MOTOR HELPERS
# ==========================================================================
def rotate_sensor_to(logical_position):
    ROTATING_MOTOR.set_limits(dps=ROTATING_MOTOR_SPEED)
    ROTATING_MOTOR.set_position(MOTOR_HOME_OFFSET + logical_position)
    busy_sleep(0.3)
    ROTATING_MOTOR.wait_is_stopped()


def rotate_sensor_relative(delta_degrees):
    ROTATING_MOTOR.set_limits(dps=ROTATING_MOTOR_SPEED)
    ROTATING_MOTOR.set_position_relative(delta_degrees)
    busy_sleep(0.3)
    ROTATING_MOTOR.wait_is_stopped()


# ==========================================================================
# DEAD-RECKONING
# ==========================================================================
def _update_position(distance_cm):
    global ROBOT_X, ROBOT_Y
    hr       = math.radians(CURRENT_HEADING)
    ROBOT_X += distance_cm * math.sin(hr)
    ROBOT_Y += distance_cm * math.cos(hr)
    print(f"[pos]  X={ROBOT_X:+.2f}  Y={ROBOT_Y:+.2f}  "
          f"h={CURRENT_HEADING:.1f}  d={distance_cm:+.1f} cm")


# ==========================================================================
# WRAP ERROR
# ==========================================================================
def _wrap_error(err: float) -> float:
    while err >  180.0: err -= 360.0
    while err < -180.0: err += 360.0
    return err



def _turn_pid(target_heading: float):
    integral     = 0.0
    prev_error   = 0.0
    stable_count = 0
    dt           = 1.0 / DRIVE_CORRECTION_HZ

    while True:
        error     = _wrap_error(target_heading - heading())
        integral += error * dt
        integral  = max(-30.0, min(30.0, integral))
        if (error > 0) != (prev_error > 0):
            integral = 0.0
        derivative = (error - prev_error) / dt
        prev_error = error
        raw_out    = (TURN_KP * error) + (TURN_KI * integral) + (TURN_KD * derivative)
        if abs(raw_out) < TURN_SPEED_MIN and abs(error) > 0.05:
            speed = int(math.copysign(TURN_SPEED_MIN, raw_out))
        else:
            speed = int(max(-TURN_SPEED_MAX, min(TURN_SPEED_MAX, raw_out)))
        LEFT_MOTOR.set_dps(speed + TURN_TRIM)
        RIGHT_MOTOR.set_dps((-speed if not RIGHT_MOTOR_FLIPPED else speed) - TURN_TRIM)
        if abs(error) <= TURN_TOLERANCE_DEG:
            stable_count += 1
            if stable_count >= ALIGN_STABLE_COUNTS:
                break
        else:
            stable_count = 0
        busy_sleep(dt)

    _brake_motors()
    busy_sleep(0.3)                     # Allow mechanical settling

    # Post-brake nudge – but now we will not rely on the integrator's value
    for _ in range(30):
        residual = _wrap_error(target_heading - heading())
        if abs(residual) <= TURN_TOLERANCE_DEG:
            break
        spd = int(math.copysign(
            max(TURN_SPEED_MIN, min(60, abs(TURN_KP * residual))), residual))
        LEFT_MOTOR.set_dps(spd + TURN_TRIM)
        RIGHT_MOTOR.set_dps((-spd if not RIGHT_MOTOR_FLIPPED else spd) - TURN_TRIM)
        busy_sleep(0.02)

    _brake_motors()
    busy_sleep(0.2)

    # --- IMPORTANT: force the integrator to the target heading ---
    # Instead of keeping the actual heading (which may have drifted), set it exactly.
    _set_heading(target_heading)


# ==========================================================================
# ROTATE
# ==========================================================================
def rotate(angle_deg: float):
    corrected = angle_deg * TURN_SCALE
    global CURRENT_HEADING
    target = CURRENT_HEADING + corrected
    _turn_pid(target)
    busy_sleep(0.2)

    #CURRENT_HEADING = heading()
    #_resync_keep_actual()


def align(target_angle: float = 0.0):
    global CURRENT_HEADING
    current = heading()
    delta = _wrap_error(target_angle - current)
    print(f"[align] current={current:.2f}  target={target_angle:.2f}  delta={delta:+.2f}")

    if abs(delta) <= TURN_TOLERANCE_DEG:
        # Even if already aligned, force the integrator to the target
        _set_heading(target_angle)
        CURRENT_HEADING = target_angle
        # Re-measure bias only after verifying robot is completely still
        busy_sleep(0.5)
        _resync_keep_actual()   # this will re-measure bias but preserve heading
        print("[align] already on target")
        return

    _turn_pid(target_angle)
    busy_sleep(0.2)
    CURRENT_HEADING = target_angle    # trust the PID result
    _resync_keep_actual()
    print(f"[align] settled={heading():.2f}")

    
# ==========================================================================
# DRIVE SEGMENT
# ==========================================================================
def _drive_segment(segment_cm, sign, wall_align, target_wall_cm, heading_rad):
    target_deg = cm_to_degrees(segment_cm)
    right_sign = -1 if RIGHT_MOTOR_FLIPPED else 1

    LEFT_MOTOR.reset_encoder()
    RIGHT_MOTOR.reset_encoder()

    done    = threading.Event()
    dt      = 1.0 / DRIVE_CORRECTION_HZ
    barrier = threading.Barrier(2)

    def distance_watcher():
        barrier.wait()
        while not done.is_set():
            avg = (abs(LEFT_MOTOR.get_encoder()) +
                   abs(RIGHT_MOTOR.get_encoder())) / 2
            if avg >= target_deg:
                done.set()
                return
            busy_sleep(dt)

    def correction_loop():
        integral   = 0.0
        prev_error = 0.0
        loop_count = 0
        barrier.wait()
        while not done.is_set():
            # Use heading() from integrator directly — no GLOBAL_ZERO
            gyro_error = _wrap_error(heading() - CURRENT_HEADING)
            integral  += gyro_error * dt
            integral   = max(-30.0, min(30.0, integral))
            derivative = (gyro_error - prev_error) / dt
            prev_error = gyro_error
            gyro_corr  = ((DRIVE_KP * gyro_error) +
                          (DRIVE_KI * integral) +
                          (DRIVE_KD * derivative))
            gyro_corr  = max(-DRIVE_CORR_CLAMP, min(DRIVE_CORR_CLAMP, gyro_corr))

            us_trim = 0.0
            if wall_align and target_wall_cm is not None:
                us_val = us_distance_cm()
                if us_val is not None:
                    us_error = us_val - target_wall_cm
                    us_trim  = max(-50, min(50, US_ALIGN_KP * us_error * sign))

            eff_base = max(50, DRIVE_BASE_SPEED - us_trim)

            if sign == 1:
                l = max(0, min(500, round(eff_base + MOTOR_TRIM - gyro_corr)))
                r = max(0, min(500, round(eff_base - MOTOR_TRIM + gyro_corr)))
            else:
                l = min(0, max(-eff_base, round(-eff_base - MOTOR_TRIM - gyro_corr)))
                r = min(0, max(-eff_base, round(-eff_base + MOTOR_TRIM + gyro_corr)))
                if abs(gyro_error) > 0.5:
                    d = "R" if gyro_error > 0 else "L"
                    print(f"  [bwd] {d} err={gyro_error:+.2f} "
                          f"corr={gyro_corr:+.1f} L={l} R={r}")

            LEFT_MOTOR.set_dps(l)
            RIGHT_MOTOR.set_dps(r * right_sign)

            loop_count += 1
            if loop_count % 10 == 0:
                avg  = (abs(LEFT_MOTOR.get_encoder()) +
                        abs(RIGHT_MOTOR.get_encoder())) / 2
                trav = (avg / 360.0) * WHEEL_CIRCUMFERENCE_CM * sign
                lx   = ROBOT_X + trav * math.sin(heading_rad)
                ly   = ROBOT_Y + trav * math.cos(heading_rad)
                print(f"  [pos] X={lx:+.2f}  Y={ly:+.2f}  "
                      f"dist={abs(trav):.2f} cm  h={heading():.2f}")
            busy_sleep(dt)

    t_w = threading.Thread(target=distance_watcher)
    t_c = threading.Thread(target=correction_loop)
    t_w.start(); t_c.start()
    t_w.join();  t_c.join()
    _brake_motors()


# ==========================================================================
# DRIVE CORE
# ==========================================================================
def _drive_core(distance_cm, sign, wall_align, target_wall_cm, heading=None):
    heading_rad = math.radians(CURRENT_HEADING)
    remaining   = distance_cm
    driven      = 0.0
    seg         = 0
    while remaining > 0.01:
        seg_cm    = min(remaining, DRIVE_ALIGN_INTERVAL_CM)
        seg      += 1
        print(f"  [core] seg {seg}: {seg_cm:.2f} cm "
              f"({'fwd' if sign == 1 else 'bwd'})"
              + (f"  h={heading}" if heading is not None else ""))
        _drive_segment(seg_cm, sign, wall_align, target_wall_cm, heading_rad)
        driven    += seg_cm
        remaining -= seg_cm
        if remaining > 0.01 and heading is not None:
            print(f"  [core] mid-drive align at {driven:.1f} cm")
            align(heading)


# ==========================================================================
# US VERIFY & CORRECTION
# ==========================================================================
def _us_verify(label, us_before, us_after, distance_cm, sign):
    print(f"[{label}] us_after={us_after}")
    if us_before is None or us_after is None:
        print(f"[{label}] WARNING: ultrasonic unreadable.")
        return True, 0.0
    actual        = (us_before - us_after) if sign == 1 else (us_after - us_before)
    diff          = actual - distance_cm
    ok            = abs(diff) <= US_VERIFY_TOLERANCE_CM
    correction_cm = -diff if not ok else 0.0
    print(f"[{label}] {'OK' if ok else 'ADJUSTING'}  "
          f"wall={actual:.2f}  exp={distance_cm:.2f}  "
          f"diff={diff:+.2f}  fix={correction_cm:+.2f}")
    return ok, correction_cm


def _us_correct_and_verify(label, us_before, distance_cm,
                            sign, wall_align, target_wall_cm, track_xy=False):
    total_nudge = 0.0
    for attempt in range(US_CORRECT_MAX_RETRIES + 1):
        us_now = us_distance_cm()
        ok, correction_cm = _us_verify(
            f"{label}[chk{attempt}]", us_before, us_now, distance_cm, sign)
        if ok:
            if track_xy:
                _update_position(sign * distance_cm + total_nudge)
            return True
        if attempt == US_CORRECT_MAX_RETRIES:
            print(f"[{label}] gave up.")
            if track_xy:
                _update_position(sign * distance_cm + total_nudge)
            return False
        nudge_abs  = abs(correction_cm)
        nudge_sign = sign if correction_cm > 0 else -sign
        print(f"[{label}] nudge {attempt+1}: {correction_cm:+.2f} cm "
              f"({'fwd' if nudge_sign == 1 else 'bwd'})")
        _drive_core(nudge_abs, nudge_sign, False, None)
        total_nudge += nudge_sign * nudge_abs
    return False


# ==========================================================================
# PUBLIC DRIVE FUNCTIONS
# ==========================================================================
def drive_forward(distance_cm, wall_align=False, target_wall_cm=None,
                  heading=None, us_verify=True):
    if heading is not None:
        align(heading)
    us_before = us_distance_cm()
    print(f"[fwd] us={us_before}  dist={distance_cm}"
          + (f"  h={heading}" if heading is not None else ""))
    if wall_align and target_wall_cm is None and us_before is not None:
        target_wall_cm = us_before
    _drive_core(distance_cm, 1, wall_align, target_wall_cm, heading)
    if us_verify:
        _us_correct_and_verify("fwd", us_before, distance_cm,
                                1, wall_align, target_wall_cm, False)
    # (optional) re-align after drive if needed
    # if heading is not None:
    #     align(heading)


def drive_forward_xy(distance_cm, wall_align=False, target_wall_cm=None,
                     heading=None):
    if heading is not None:
        align(heading)
    us_before = us_distance_cm()
    print(f"[fwd_xy] us={us_before}  dist={distance_cm}"
          + (f"  h={heading}" if heading is not None else ""))
    if wall_align and target_wall_cm is None and us_before is not None:
        target_wall_cm = us_before
    _drive_core(distance_cm, 1, wall_align, target_wall_cm, heading)
    ok = _us_correct_and_verify("fwd_xy", us_before, distance_cm,
                                1, wall_align, target_wall_cm, True)


    if heading is not None:
        align(heading)
    return ok


def drive_backward(distance_cm, wall_align=False, target_wall_cm=None,
                   heading=None, us_verify=True):
    if heading is not None:
        align(heading)
    us_before = us_distance_cm()
    print(f"[bwd] us={us_before}  dist={distance_cm}"
          + (f"  h={heading}" if heading is not None else ""))
    if wall_align and target_wall_cm is None and us_before is not None:
        target_wall_cm = us_before
    _drive_core(distance_cm, -1, wall_align, target_wall_cm, heading)

    if us_verify:
        _us_correct_and_verify("bwd", us_before, distance_cm,
                                1, wall_align, target_wall_cm, False)
    #if heading is not None:
    #    align(heading)
  


def drive_backward_xy(distance_cm, wall_align=False, target_wall_cm=None,
                      heading=None):
    if heading is not None:
        align(heading)
    us_before = us_distance_cm()
    print(f"[bwd_xy] us={us_before}  dist={distance_cm}"
          + (f"  h={heading}" if heading is not None else ""))
    if wall_align and target_wall_cm is None and us_before is not None:
        target_wall_cm = us_before
    _drive_core(distance_cm, -1, wall_align, target_wall_cm, heading)
    ok = _us_correct_and_verify("bwd_xy", us_before, distance_cm,
                                -1, wall_align, target_wall_cm, True)
    if heading is not None:
        align(heading)
    return ok


# ==========================================================================
# CONVEYOR
# ==========================================================================
def pickup_brick():
    CONVEYOR.set_position_relative(180)

def throw_brick():
    CONVEYOR.set_dps(200)
    CONVEYOR.set_position_relative(-220)


# ==========================================================================
# COLOR SAMPLING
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
        print("  [color] unresponsive, default yellow")
        return "yellow"
    r, g, b = rgb
    best_color    = None
    best_distance = float("inf")
    for name, centroid in COLOR_CENTROIDS.items():
        dist = euclidean_distance(r, g, b, centroid)
        print(f"  [color] {name:6s}: {dist:.4f}")
        if dist < best_distance:
            best_distance = dist
            best_color    = name
    print(f"  [color] -> {best_color}  ({best_distance:.4f})")
    return best_color


# ==========================================================================
# FORWARD DISTANCE PROFILE
# ==========================================================================
def _forward_distance_for_angle(sensor_angle):
    first_angle = SWEEP_ANGLE
    last_angle  = MEASUREMENT_NB * SWEEP_ANGLE
    half_range  = min(abs(SWEEP_CENTRE_ANGLE - first_angle),
                      abs(SWEEP_CENTRE_ANGLE - last_angle))
    if half_range == 0:
        return SWEEP_CREEP_MAX_CM
    frac = max(0.0, 1.0 - abs(sensor_angle - SWEEP_CENTRE_ANGLE) / half_range)
    return SWEEP_CREEP_MIN_CM + (SWEEP_CREEP_MAX_CM - SWEEP_CREEP_MIN_CM) * frac + 3.0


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
            print(f"  Yellow at {cumulative_angle}")
            continue
        if detected == "red":
            print(f"  Red at {cumulative_angle}")
            return "red", cumulative_angle
        if detected == "green":
            print(f"  Green at {cumulative_angle}")
            return "green", cumulative_angle
    return None, 0


# ==========================================================================
# HARDCODED NAVIGATION
# ==========================================================================
def go_pickup_blocks():
    block_picked_up = False
    while not block_picked_up:
        drive_forward(14.5);   
        busy_sleep(0.1);
        rotate(90);   
        busy_sleep(0.1);
        drive_forward(12);   
        busy_sleep(0.1);
        rotate(90);     
        busy_sleep(0.1);
        drive_forward(24);  
        busy_sleep(0.5);
        pickup_brick();                   
        busy_sleep(3)
        drive_forward(8);  
        busy_sleep(0.1);
        pickup_brick();
        busy_sleep(2);
        """
        drive_backward(35, heading=180);  busy_sleep(0.1)
        rotate(90);        align(270);    busy_sleep(0.1)
        drive_forward(29,  heading=270);  busy_sleep(0.1)
        rotate(90);        align(360);    busy_sleep(0.1)
        drive_forward(32,  heading=360)
        """
        block_picked_up = True


def main_hardcode_brick_to_first_room():
    drive_forward(34, heading=360)


def hardcode_first_room_to_second_room():
    drive_backward(16, heading=360)
    rotate(30);  align(30);   drive_forward(5,  heading=30)
    rotate(30);  align(60);   drive_forward(5,  heading=60)
    rotate(30);  align(90);   drive_forward(36, heading=90)
    busy_sleep(0.1)
    rotate(-90); align(360);  busy_sleep(0.1)
    drive_forward(12, heading=360); busy_sleep(0.1)


def hardcode_second_room_to_third_room():
    drive_backward(12, heading=360);   busy_sleep(0.1)
    rotate(90);  align(90);            busy_sleep(0.1)
    drive_forward(24.5, heading=90);   busy_sleep(0.1)
    rotate(90);  align(180);           busy_sleep(0.1)
    drive_forward(12, heading=180)


def hardcode_third_room_to_mid():
    drive_backward(12, heading=180);   busy_sleep(0.1)
    rotate(-90); align(90);            busy_sleep(0.1)
    drive_forward(12.25, heading=90);  busy_sleep(0.1)
    rotate(90);  align(180);           busy_sleep(0.1)
    drive_forward(12, heading=180)


def hardcode_mid_room_to_end():
    drive_backward(12, heading=180);   busy_sleep(0.1)
    rotate(-90); align(90);            busy_sleep(0.1)
    drive_forward(12.25, heading=90);  busy_sleep(0.1)
    rotate(90);  align(180);           busy_sleep(0.1)
    drive_forward(12, heading=180)


# ==========================================================================
# ROOM NAVIGATION
# ==========================================================================
def room_navigation():
    forward_const = 0
    forward_cm    = 3.0
    entry_heading = CURRENT_HEADING

    while True:
        print(f"\n[room_nav] sweep #{forward_const + 1}  "
              f"total_fwd={forward_cm * forward_const:.1f} cm")

        color, sensor_angle = sweep_and_detect()
        rotate_sensor_to(0)

        if color == "green":
            approach_cm = _forward_distance_for_angle(sensor_angle)
            if approach_cm > 0.01:
                drive_forward(approach_cm, heading=entry_heading)

            robot_rotation = -(sensor_angle - SWEEP_CENTRE_ANGLE)
            if abs(robot_rotation) > 0.5:
                rotate(robot_rotation)
                face_heading = entry_heading + robot_rotation
                align(face_heading)
                busy_sleep(0.1)
            else:
                face_heading = entry_heading

            POST_CM = 2.5
            drive_forward(POST_CM, heading=face_heading)
            rotate_sensor_to(0)
            throw_brick()
            busy_sleep(1.0)
            drive_backward(POST_CM, heading=face_heading)

            if abs(robot_rotation) > 0.5:
                rotate(-robot_rotation)
                align(entry_heading)
                busy_sleep(0.1)

            if approach_cm > 0.01:
                drive_backward(approach_cm, heading=entry_heading)

            total_rev = forward_cm * forward_const
            if total_rev > 0.01:
                drive_backward(total_rev, heading=entry_heading)
            print("  Done.")
            break

        elif color == "red":
            total_rev = forward_cm * forward_const
            if total_rev > 0:
                drive_backward(total_rev, heading=entry_heading)
                forward_const = 0
            print("  Done.")
            break

        else:
            drive_forward(forward_cm, heading=entry_heading)
            forward_const += 1

def MoveAndCollectBricks():
    #ROTATING_MOTOR.set_position_relative(180);
    init_gyro_zero();    
    drive_forward(11.5, heading=0);   
    busy_sleep(0.1);
    rotate(45);   
    busy_sleep(0.1);
    rotate(45);     
    busy_sleep(0.1);
    drive_forward(13.5,  heading=83);   
    busy_sleep(0.1);
    rotate(45);  
    busy_sleep(0.1);  
    rotate(45);   
    busy_sleep(0.1);
    drive_forward(9.9, heading=173, us_verify=False)
    busy_sleep(0.1);
    drive_forward(10.2, heading=173, us_verify=False)
    busy_sleep(0.5);
    pickup_brick();                   
    busy_sleep(3)
    drive_forward(8.5);  
    busy_sleep(0.1);
    pickup_brick();
    busy_sleep(1);



def GoBackToRoom1():
    ## BACK 
    drive_backward(30, heading = 173, us_verify=False);  



    busy_sleep(5);
    rotate(90);  
    busy_sleep(1);  
    drive_forward(30, heading = 263, us_verify=False);  
    #busy_sleep(0.1);    
    #rotate(90);    
    #busy_sleep(0.1);
    #align(360);   
    #drive_forward(20,  heading=0, us_verify=False);



# ==========================================================================
# ENTRY POINT
# ==========================================================================
if __name__ == "__main__":    
    #MoveAndCollectBricks();
    GoBackToRoom1();
    exit();
    block_picked_up = True
    #go_pickup_blocks()