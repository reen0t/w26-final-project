def sample_color():
    """
    Take COLOR_SAMPLES readings, average them, then apply chromatic
    normalization: norm_R = R / (R+G+B), same for G and B.
    Returns [norm_R, norm_G, norm_B] or None if sensor not ready.
    Retries up to 3 times if all samples fail.
    """
    for _attempt in range(3):
        r_sum = 0.0
        g_sum = 0.0
        b_sum = 0.0
        valid = 0
        for _ in range(COLOR_SAMPLES):
            rgb = COLOR_SENSOR.get_rgb()
            if rgb is None or None in rgb:
                continue
            r_sum += rgb[0]
            g_sum += rgb[1]
            b_sum += rgb[2]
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
    """
    Compute the 3D Euclidean distance between a normalized reading (r, g, b)
    and a color centroid (cr, cg, cb).
    """
    cr, cg, cb = centroid
    return math.sqrt((r - cr) ** 2 + (g - cg) ** 2 + (b - cb) ** 2)

def identify_color():
    """
    Sample the sensor and return the closest color by Euclidean distance.
    Always returns one of: "red", "yellow", "green".
    Defaults to "yellow" if the sensor is completely unresponsive.
    """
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
# Minimum forward distance driven even at the furthest sweep angle.
SWEEP_CREEP_MIN_CM = 1.0

def _forward_distance_for_angle(sensor_angle: float) -> float:
    """
    Return how many cm forward the robot should drive (straight ahead,
    before rotating) when green was detected at `sensor_angle` degrees.
    The profile scales between SWEEP_CREEP_MIN_CM and SWEEP_CREEP_MAX_CM:
      - SWEEP_CREEP_MAX_CM at SWEEP_CENTRE_ANGLE (-60deg) -- closest target
      - SWEEP_CREEP_MIN_CM at the furthest sweep edge     -- always non-zero
    """
    first_angle = SWEEP_ANGLE
    last_angle  = MEASUREMENT_NB * SWEEP_ANGLE
    half_range = min(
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

# ==========================================================================
# HARDCODED NAVIGATION ROUTINES
# ==========================================================================
def go_pickup_blocks():
    block_picked_up = False
    while not block_picked_up:
        drive_forward(14.5)
        busy_sleep(0.1)
        rotate(90)
        busy_sleep(0.1)
        drive_forward(22)
        busy_sleep(0.1)
        rotate(90)
        busy_sleep(0.1)
        drive_forward(22.5)
        busy_sleep(0.5)
        pickup_brick()
        busy_sleep(3)
        drive_forward(4.4)
        busy_sleep(0.1)
        pickup_brick()
        block_picked_up = True

def main_hardcode_brick_to_first_room():
    drive_forward(34)

def hardcode_first_room_to_second_room():
    drive_backward(16)
    rotate(30)
    drive_forward(5)
    rotate(30)
    drive_forward(5)
    rotate(30)
    drive_forward(36)
    busy_sleep(0.1)
    rotate(-90)
    busy_sleep(0.1)
    drive_forward(12)
    busy_sleep(0.1)

def hardcode_second_room_to_third_room():
    drive_backward(12)
    busy_sleep(0.1)
    rotate(90)
    busy_sleep(0.1)
    drive_forward(24.5)
    busy_sleep(0.1)
    rotate(90)
    busy_sleep(0.1)
    drive_forward(12)

def hardcode_third_room_to_mid():
    drive_backward(12)
    busy_sleep(0.1)
    rotate(-90)
    busy_sleep(0.1)
    drive_forward(12.25)
    busy_sleep(0.1)
    rotate(90)
    busy_sleep(0.1)
    drive_forward(12)

def hardcode_mid_room_to_end():
    drive_backward(12)
    busy_sleep(0.1)
    rotate(-90)
    busy_sleep(0.1)
    drive_forward(12.25)
    busy_sleep(0.1)
    rotate(90)
    busy_sleep(0.1)
    drive_forward(12)

# ==========================================================================
# ROOM NAVIGATION  (continuous sweep-and-drive loop)
# ==========================================================================

# ==========================================================================
# ENTRY POINT
# ==========================================================================
if __name__ == "__main__":
    init_gyro_zero()   # set global zero ONCE — gyro is never reset again
    room_navigation()