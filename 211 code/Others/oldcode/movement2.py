from utils.brick import EV3GyroSensor, TouchSensor, EV3UltrasonicSensor, Motor, busy_sleep
import threading
import math


#port adapting
LEFT_MOTOR        = Motor("A")
RIGHT_MOTOR       = Motor("B")
TOUCH_SENSOR      = TouchSensor(2)
GYRO_SENSOR       = EV3GyroSensor(3)
ULTRASONIC_SENSOR = EV3UltrasonicSensor(4)

#KP constants for forward 
FORWARD_KP  = 0.0
FORWARD_KI  = 0.0
FORWARD_KD  = 0.0

BACKWARD_KP = 0.0
BACKWARD_KI = 0.0
BACKWARD_KD = 0.0

ALIGN_KP   = 0.0
ALIGN_KI   = 0.0
ALIGN_KD   = 0.0

WHEEL_DIAMETER_CM   = 4
AXLE_WIDTH_CM       = 12.875
DRIVE_SPEED         = 300
TURN_SPEED          = 300
COLOR_SAMPLES       = 20
RIGHT_MOTOR_FLIPPED = False
WHEEL_CIRCUMFERENCE_CM = WHEEL_DIAMETER_CM * math.pi


def _run_motor(motor: Motor, degrees: float, speed: int):
    motor.reset_encoder()
    motor.set_limits(dps=speed)
    motor.set_position(degrees)
    busy_sleep(0.1)
    motor.wait_is_moving()
    motor.wait_is_stopped()


def _run_motors_parallel(left_deg: float, right_deg: float, speed: int):
    t_l = threading.Thread(target=_run_motor, args=(LEFT_MOTOR,  left_deg,  speed))
    t_r = threading.Thread(target=_run_motor, args=(RIGHT_MOTOR, right_deg, speed))
    t_l.start(); t_r.start()
    t_l.join();  t_r.join()

def cm_to_degrees(cm: float) -> float:
    return (cm / WHEEL_CIRCUMFERENCE_CM) * 360


def drive_forward(cm: float, angle: float):
    degrees = cm_to_degrees(cm)
    _run_motors_parallel(degrees, degrees, DRIVE_SPEED)
    align(angle)
    
    

def align(angle_to_align: float):
    error = absolute_heading() - angle_to_align
    while error != 0:
        error = absolute_heading() - angle_to_align
        if error < 0:
            while error < -10:
                LEFT_MOTOR.set_power(15)
                RIGHT_MOTOR.set_power(-15)
            LEFT_MOTOR.set_power(5)
            RIGHT_MOTOR.set_power(-5)
        else:
            while error > 10:
                LEFT_MOTOR.set_power(-15)
                RIGHT_MOTOR.set_power(15)
            LEFT_MOTOR.set_power(-5)
            RIGHT_MOTOR.set_power(15)
        


drive_forward(10,0)





#feedback
#initializing a gyro zero
def initialize_zero_value():
    gyro_zero = GYRO_SENSOR.get_value()
    print(f"Gyto initialized at {gyro_zero}")
    return gyro_zero

GYRO_ZERO = initialize_zero_value()
print(f"gyro initialized at {GYRO_ZERO}")


#absolute heading of the gyro
def absolute_heading() -> float:
    return GYRO_SENSOR.get_value() - GYRO_ZERO

