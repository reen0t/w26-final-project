from utils.brick import EV3GyroSensor, busy_sleep
import brickpi3

BP = brickpi3.BrickPi3()

GYRO = EV3GyroSensor(port=3, mode="abs")

print("=== GYRO SENSOR TEST ===")
print("Waiting for gyro to initialize...")
GYRO.wait_ready()
print("Gyro ready.")

# --------------------------------------------------------------------------
# TEST 1 — raw reading at rest
# --------------------------------------------------------------------------
print("\n--- TEST 1: Raw reading at rest ---")
print("Keep the robot STILL. Reading 10 values...")
for i in range(10):
    val = GYRO.get_abs_measure()
    print(f"  reading {i+1}: {val} deg")
    busy_sleep(0.2)

# --------------------------------------------------------------------------
# TEST 2 — reset and confirm zero
# --------------------------------------------------------------------------
print("\n--- TEST 2: Reset gyro to zero ---")
GYRO.reset_measure()
busy_sleep(1.0)
val = GYRO.get_abs_measure()
print(f"  after reset: {val} deg  (should be 0 or very close)")

# --------------------------------------------------------------------------
# TEST 3 — live reading loop (rotate the robot by hand)
# --------------------------------------------------------------------------
print("\n--- TEST 3: Live readings for 10 seconds ---")
print("Rotate the robot by hand and watch the values change.")
print("Counterclockwise = negative, Clockwise = positive (or reversed depending on mount)")
for i in range(50):
    val = GYRO.get_abs_measure()
    bar = "#" * int(abs(val) / 5) if val is not None else ""
    sign = ">" if (val or 0) >= 0 else "<"
    print(f"  {i*0.2:4.1f}s  {sign}  {val:+6.1f} deg   {bar}")
    busy_sleep(0.2)

# --------------------------------------------------------------------------
# TEST 4 — drift check (sit still for 5 seconds)
# --------------------------------------------------------------------------
print("\n--- TEST 4: Drift check (robot still for 5 seconds) ---")
GYRO.reset_measure()
busy_sleep(0.5)
start_val = GYRO.get_abs_measure()
print(f"  start: {start_val} deg")
busy_sleep(5.0)
end_val = GYRO.get_abs_measure()
drift = (end_val or 0) - (start_val or 0)
print(f"  end:   {end_val} deg")
print(f"  drift: {drift:+.2f} deg over 5 seconds")
if abs(drift) < 1:
    print("  PASS — drift within 1 deg")
else:
    print("  WARN — drift exceeds 1 deg, gyro may need more warmup time")

print("\n=== TEST COMPLETE ===")