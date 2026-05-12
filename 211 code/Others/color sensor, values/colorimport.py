"""
Motor Sweep Color Scanner
==========================
Rotates a motor 15 degrees, collects 50 RGB color measurements,
repeats 10 times (150 degrees total travel), then computes the
mean and standard deviation of all 500 normalized readings.
 
Results are also saved to a CSV file.
 
Normalization
-------------
    norm_R = R / (R + G + B)
    norm_G = G / (R + G + B)
    norm_B = B / (R + G + B)
 
Configuration
-------------
SENSOR_PORT     : color sensor port (1–4)
MOTOR_PORT      : motor port ("A", "B", "C", or "D")
TWIST_DEGREES   : degrees to rotate per step (default 15)
NUM_STEPS       : number of twist steps (default 10)
SAMPLES_PER_STEP: color readings per step (default 50)
MOTOR_DPS       : motor speed in degrees per second
DELAY_SECONDS   : pause between color readings (seconds)
OUTPUT_CSV      : path of output CSV file
"""
 
import csv
import math
import time
 
# ── User-configurable settings ────────────────────────────────────────────────
SENSOR_PORT      = 1      # color sensor port (1–4)
MOTOR_PORT       = "D"      # motor port ("A", "B", "C", or "D")
TWIST_DEGREES    = 100
# degrees to rotate per step
NUM_STEPS        = 8       # number of steps
SAMPLES_PER_STEP = 50       # color readings per step
MOTOR_DPS        = 50      # motor speed (deg/sec) — lower = smoother
DELAY_SECONDS    = 0.05     # pause between color readings (50 ms)
OUTPUT_CSV       = "sweep_color_data.csv"
# ─────────────────────────────────────────────────────────────────────────────
 
from utils.brick import EV3ColorSensor, Motor, configure_ports, wait_ready_sensors
 
 
def normalize_rgb(r, g, b):
    """
    Opponent-process normalization: channel / (R+G+B).
    Returns (None, None, None) if any value is None or sum is zero.
    """
    if any(v is None for v in (r, g, b)):
        return None, None, None
    total = r + g + b
    if total == 0:
        return None, None, None
    return r / total, g / total, b / total
 
 
def compute_stats(values):
    """
    Return (mean, population_SD) ignoring None values.
    """
    valid = [v for v in values if v is not None]
    n = len(valid)
    if n == 0:
        return None, None
    mean = sum(valid) / n
    variance = sum((v - mean) ** 2 for v in valid) / n
    return mean, math.sqrt(variance)
 
 
def wait_motor_stop(motor, poll_interval=0.01):
    """Poll until the motor has actually stopped moving."""
    time.sleep(0.1)               # brief settle before polling
    motor.wait_is_stopped(poll_interval)
 
 
def collect_samples(color_sensor, step, num_samples, delay):
    """
    Collect `num_samples` RGB readings from the color sensor.
    Returns list of dicts: {step, sample, raw_R, raw_G, raw_B, norm_R, norm_G, norm_B}
    """
    records = []
    for s in range(1, num_samples + 1):
        rgb = color_sensor.get_rgb()
        r, g, b = rgb[0], rgb[1], rgb[2]
        nr, ng, nb = normalize_rgb(r, g, b)
        records.append({
            "step":   step,
            "sample": s,
            "raw_R":  r,  "raw_G":  g,  "raw_B":  b,
            "norm_R": nr, "norm_G": ng, "norm_B": nb,
        })
        nr_s = f"{nr:.4f}" if nr is not None else "None"
        ng_s = f"{ng:.4f}" if ng is not None else "None"
        nb_s = f"{nb:.4f}" if nb is not None else "None"
        print(f"    sample {s:>2}/{num_samples}  "
              f"R={str(r):>5} G={str(g):>5} B={str(b):>5}  |  "
              f"nR={nr_s} nG={ng_s} nB={nb_s}")
        time.sleep(delay)
    return records
 
 
def main():
    total_samples = NUM_STEPS * SAMPLES_PER_STEP
    total_degrees = NUM_STEPS * TWIST_DEGREES
 
    # ── Initialise devices ────────────────────────────────────────────────────
    print("Initializing devices, please wait...")
    color_sensor = configure_ports(**{f"PORT_{SENSOR_PORT}": EV3ColorSensor})
    motor = Motor(MOTOR_PORT)
    wait_ready_sensors(debug=True)
 
    motor.reset_encoder()
    motor.set_limits(dps=MOTOR_DPS)
    print(f"Devices ready.\n")
    print(f"Plan: {NUM_STEPS} steps × {TWIST_DEGREES}° = {total_degrees}° total")
    print(f"      {NUM_STEPS} steps × {SAMPLES_PER_STEP} samples = {total_samples} total readings\n")
    print("=" * 60)
 
    # ── All records storage ───────────────────────────────────────────────────
    all_records = []
 
    # ── Sweep loop ────────────────────────────────────────────────────────────
    for step in range(1, NUM_STEPS + 1):
        target = step * TWIST_DEGREES
        print(f"\nStep {step}/{NUM_STEPS} — rotating to {target}°...")
 
        motor.set_position(target)
        wait_motor_stop(motor)
        print(f"  At {target}°. Collecting {SAMPLES_PER_STEP} samples...")
 
        records = collect_samples(color_sensor, step, SAMPLES_PER_STEP, DELAY_SECONDS)
        all_records.extend(records)
 
    print("\n" + "=" * 60)
 
    # ── Return motor to origin ────────────────────────────────────────────────
    print("Returning motor to 0°...")
    motor.set_position(0)
    wait_motor_stop(motor)
    print("Motor returned to origin.")
 
    # ── Write CSV ─────────────────────────────────────────────────────────────
    print(f"\nWriting {len(all_records)} records to '{OUTPUT_CSV}'...")
    with open(OUTPUT_CSV, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow([
            "step", "sample",
            "raw_R", "raw_G", "raw_B",
            "norm_R", "norm_G", "norm_B",
        ])
        for rec in all_records:
            writer.writerow([
                rec["step"], rec["sample"],
                rec["raw_R"], rec["raw_G"], rec["raw_B"],
                f"{rec['norm_R']:.6f}" if rec["norm_R"] is not None else "",
                f"{rec['norm_G']:.6f}" if rec["norm_G"] is not None else "",
                f"{rec['norm_B']:.6f}" if rec["norm_B"] is not None else "",
            ])
 
    # ── Overall statistics across all 500 readings ────────────────────────────
    all_norm_r = [r["norm_R"] for r in all_records]
    all_norm_g = [r["norm_G"] for r in all_records]
    all_norm_b = [r["norm_B"] for r in all_records]
    all_raw_r  = [r["raw_R"]  for r in all_records]
    all_raw_g  = [r["raw_G"]  for r in all_records]
    all_raw_b  = [r["raw_B"]  for r in all_records]
 
    print("\n" + "=" * 60)
    print(f"  Overall statistics — {total_samples} measurements across {NUM_STEPS} steps")
    print("=" * 60)
 
    for channel, raw, norm in [
        ("Red",   all_raw_r, all_norm_r),
        ("Green", all_raw_g, all_norm_g),
        ("Blue",  all_raw_b, all_norm_b),
    ]:
        r_mean, r_sd = compute_stats(raw)
        n_mean, n_sd = compute_stats(norm)
        print(f"\n  {channel} channel")
        print(f"    Raw   — mean: {r_mean:>8.3f}   SD: {r_sd:>8.3f}")
        print(f"    Norm  — mean: {n_mean:>8.6f}   SD: {n_sd:>8.6f}")
 
    # ── Per-step statistics ───────────────────────────────────────────────────
    print("\n" + "=" * 60)
    print("  Per-step normalized averages")
    print("=" * 60)
    print(f"  {'Step':>4}  {'Angle':>6}  {'mean_nR':>9}  {'mean_nG':>9}  {'mean_nB':>9}")
    print("  " + "-" * 50)
    for step in range(1, NUM_STEPS + 1):
        step_records = [r for r in all_records if r["step"] == step]
        s_nr = [r["norm_R"] for r in step_records]
        s_ng = [r["norm_G"] for r in step_records]
        s_nb = [r["norm_B"] for r in step_records]
        m_nr, _ = compute_stats(s_nr)
        m_ng, _ = compute_stats(s_ng)
        m_nb, _ = compute_stats(s_nb)
        angle = step * TWIST_DEGREES
        print(f"  {step:>4}  {angle:>5}°  "
              f"{m_nr:>9.6f}  {m_ng:>9.6f}  {m_nb:>9.6f}")
 
    print("\n" + "=" * 60)
    print(f"Done. CSV saved to: {OUTPUT_CSV}")
 
 
if __name__ == "__main__":
    main()