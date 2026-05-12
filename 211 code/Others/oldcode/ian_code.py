


def move_forward_until_ultrasonic_reads_corr(target_cm, desired_angle):
    WHEEL_DIAMETER_CM = 4.0
    WHEEL_CIRCUMFERENCE_CM = 3.14159 * WHEEL_DIAMETER_CM
    CORRECTION_INTERVAL_DEG = 360.0   # 1 full wheel rotation

    first_dist = get_ultrasonic_cm()

    if first_dist is None:
        print("No ultrasonic reading.")
        stop_drive()
        return

    increasing_mode = first_dist < target_cm

    KP_GYRO = 1.5
    KD_GYRO = 0.4
    MAX_CORRECTION = 40

    left_start = LEFT_WHEEL.get_position()
    right_start = RIGHT_WHEEL.get_position()
    last_correction_update_deg = 0.0

    last_error = 0.0
    correction = 0.0
    started = False

    while True:
        check_stop()
        dist = get_ultrasonic_cm()

        left_now = LEFT_WHEEL.get_position()
        right_now = RIGHT_WHEEL.get_position()

        left_moved = abs(left_now - left_start)
        right_moved = abs(right_now - right_start)
        avg_moved_deg = (left_moved + right_moved) / 2.0

        print(
            "Forward | Distance =",
            None if dist is None else round(dist, 2),
            "| Target =", round(target_cm, 2),
            "| Gyro =", round(get_gyro_angle(), 2),
            "| Wheel deg =", round(avg_moved_deg, 2)
        )

        if dist is None:
            sleep(LOOP_DELAY)
            continue

        if increasing_mode:
            if dist >= target_cm:
                break
            remaining = target_cm - dist
        else:
            if dist <= target_cm:
                break
            remaining = dist - target_cm

        if remaining <= ULTRA_SLOWDOWN_MARGIN_CM:
            base_dps = FORWARD_SLOW_DPS
        else:
            base_dps = FORWARD_DPS

        if avg_moved_deg - last_correction_update_deg >= CORRECTION_INTERVAL_DEG:
            angle = get_gyro_angle()
            error = desired_angle - angle
            derivative = error - last_error

            correction = KP_GYRO * error + KD_GYRO * derivative

            if correction > MAX_CORRECTION:
                correction = MAX_CORRECTION
            if correction < -MAX_CORRECTION:
                correction = -MAX_CORRECTION

            last_error = error
            last_correction_update_deg = avg_moved_deg

        set_drive_dps(base_dps + correction, base_dps - correction, startup_reset=not started)
        started = True

        sleep(LOOP_DELAY)

    stop_drive()
