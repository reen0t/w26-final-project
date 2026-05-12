"""
EV3 Color Sensor — Yellow Color Detector
==========================================
Reads RGB from the EV3ColorSensor, normalizes via opponent-process
normalization (channel / R+G+B), then checks whether the reading
matches the calibrated yellow profile using a Mahalanobis-style
per-channel threshold (mean ± SIGMA_THRESHOLD * SD).

Calibrated Yellow Profile (from 100-sample measurement)
--------------------------------------------------------
    norm_R: mean = 0.581194,  SD = 0.004150
    norm_G: mean = 0.359795,  SD = 0.003584
    norm_B: mean = 0.059011,  SD = 0.001581

A reading is classified as YELLOW if ALL three normalized channels
fall within SIGMA_THRESHOLD standard deviations of their calibrated mean.

Configuration
-------------
SENSOR_PORT     : sensor port number (1–4)
SIGMA_THRESHOLD : how many SDs from the mean to still call it yellow (default 3)
DELAY_SECONDS   : pause between reads (seconds)
"""

import time

# ── User-configurable settings ────────────────────────────────────────────────
SENSOR_PORT     = 1      # change to 2, 3, or 4 if needed
SIGMA_THRESHOLD = 3      # number of standard deviations for match window
DELAY_SECONDS   = 0.1    # pause between reads
# ─────────────────────────────────────────────────────────────────────────────

from utils.brick import EV3ColorSensor, configure_ports, wait_ready_sensors

# ── Calibrated yellow profile ─────────────────────────────────────────────────
YELLOW_PROFILE = {
    "R": {"mean": 0.581194, "sd": 0.004150},
    "G": {"mean": 0.359795, "sd": 0.003584},
    "B": {"mean": 0.059011, "sd": 0.001581},
}
# ─────────────────────────────────────────────────────────────────────────────


def normalize_rgb(r, g, b):
    """
    Opponent-process normalization: each channel divided by (R+G+B).
    Returns (None, None, None) if any input is None or sum is zero.
    """
    if any(v is None for v in (r, g, b)):
        return None, None, None
    total = r + g + b
    if total == 0:
        return None, None, None
    return r / total, g / total, b / total


def is_yellow(nr, ng, nb, sigma=SIGMA_THRESHOLD):
    """
    Returns True if all three normalized channels fall within
    `sigma` standard deviations of the calibrated yellow mean.
    Returns False if any channel is None.
    """
    if any(v is None for v in (nr, ng, nb)):
        return False
    for value, channel in zip((nr, ng, nb), ("R", "G", "B")):
        mean = YELLOW_PROFILE[channel]["mean"]
        sd   = YELLOW_PROFILE[channel]["sd"]
        if abs(value - mean) > sigma * sd:
            return False
    return True


def main():
    # ── Initialise sensor ─────────────────────────────────────────────────────
    print(f"Initializing EV3 Color Sensor on port {SENSOR_PORT}...")
    color_sensor = configure_ports(**{f"PORT_{SENSOR_PORT}": EV3ColorSensor})
    wait_ready_sensors(debug=True)
    print("Sensor ready.")
    print(f"Detection window: mean ± {SIGMA_THRESHOLD} × SD\n")
    print(f"  Yellow profile:")
    for ch, vals in YELLOW_PROFILE.items():
        lo = vals['mean'] - SIGMA_THRESHOLD * vals['sd']
        hi = vals['mean'] + SIGMA_THRESHOLD * vals['sd']
        print(f"    norm_{ch}: [{lo:.6f}, {hi:.6f}]")
    print("\nPress Ctrl+C to stop.\n")
    print("-" * 55)

    # ── Continuous detection loop ─────────────────────────────────────────────
    try:
        while True:
            rgb = color_sensor.get_rgb()
            r, g, b = rgb[0], rgb[1], rgb[2]
            nr, ng, nb = normalize_rgb(r, g, b)

            detected = is_yellow(nr, ng, nb)
            label = "*** YELLOW ***" if detected else "not yellow"

            nr_str = f"{nr:.4f}" if nr is not None else "None"
            ng_str = f"{ng:.4f}" if ng is not None else "None"
            nb_str = f"{nb:.4f}" if nb is not None else "None"

            print(f"  nR={nr_str}  nG={ng_str}  nB={nb_str}  →  {label}")
            time.sleep(DELAY_SECONDS)

    except KeyboardInterrupt:
        print("\nStopped.")


if __name__ == "__main__":
    main()