import brickpi3
from utils.brick import Motor, EV3GyroSensor, EV3UltrasonicSensor, EV3ColorSensor, TouchSensor, configure_ports, busy_sleep

COLOR_SENSOR, TOUCH_SENSOR, GYRO, ULTRA, LEFT_MOTOR, RIGHT_MOTOR, CONVEYOR, ROTATING_MOTOR = configure_ports(
    PORT_1=EV3ColorSensor,
    PORT_2=TouchSensor,
    PORT_3=EV3GyroSensor,
    PORT_4=EV3UltrasonicSensor,
    PORT_A=Motor,
    PORT_B=Motor,
    PORT_C=Motor,
    PORT_D=Motor,
)



def align_2(x):
    cur_angle = GYRO.get_abs_measure()
    print(cur_angle)
    if x > 0:
        if x > cur_angle:
            while True:
                cur_angle = GYRO.get_abs_measure()
                print(cur_angle)
                error = x - cur_angle
                error = abs(error)
                print(error)
                if error == 0:
                    LEFT_MOTOR.set_power(0)
                    RIGHT_MOTOR.set_power(0)
                    break
                if error < 10:
                    LEFT_MOTOR.set_power(11)
                    RIGHT_MOTOR.set_power(-11)
                else:
                    LEFT_MOTOR.set_power(20)
                    RIGHT_MOTOR.set_power(-20)