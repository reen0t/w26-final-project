from utils.brick import Motor, EV3ColorSensor, EV3GyroSensor, TouchSensor, UltrasonicSensor, configure_ports, busy_sleep

COLOR_SENSOR, TOUCH_SENSOR, GYRO, ULTRASONIC, LEFT_MOTOR, RIGHT_MOTOR, CONVEYOR, ROTATING_MOTOR = configure_ports(
    PORT_1=EV3ColorSensor,
    PORT_2=TouchSensor,
    PORT_3=EV3GyroSensor,
    PORT_4=UltrasonicSensor,
    PORT_A=Motor,
    PORT_B=Motor,
    PORT_C=Motor,
    PORT_D=Motor,
)

busy_sleep(0.5)

assert isinstance(COLOR_SENSOR,    EV3ColorSensor),  "COLOR_SENSOR is not an EV3ColorSensor -- check PORT_1."
assert isinstance(TOUCH_SENSOR,    TouchSensor),     "TOUCH_SENSOR is not a TouchSensor -- check PORT_2."
assert isinstance(GYRO,            EV3GyroSensor),   "GYRO is not an EV3GyroSensor -- check PORT_3."
assert isinstance(ULTRASONIC,      UltrasonicSensor),"ULTRASONIC is not an UltrasonicSensor -- check PORT_4."
assert isinstance(LEFT_MOTOR,      Motor),           "LEFT_MOTOR is not a Motor -- check PORT_A."
assert isinstance(RIGHT_MOTOR,     Motor),           "RIGHT_MOTOR is not a Motor -- check PORT_B."
assert isinstance(CONVEYOR,        Motor),           "CONVEYOR is not a Motor -- check PORT_C."
assert isinstance(ROTATING_MOTOR,  Motor),           "ROTATING_MOTOR is not a Motor -- check PORT_D."