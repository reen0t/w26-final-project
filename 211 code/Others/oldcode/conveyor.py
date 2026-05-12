from utils.brick import Motor, EV3ColorSensor, Color, configure_ports, busy_sleep
import threading
import math
import config_ports
from config_ports import COLOR_SENSOR, TOUCH_SENSOR, GYRO, LEFT_MOTOR, RIGHT_MOTOR, CONVEYOR, ROTATING_MOTOR as COLOR_SENSOR, TOUCH_SENSOR, GYRO, LEFT_MOTOR, RIGHT_MOTOR, CONVEYOR, ROTATING_MOTOR

##Conveyor Motor Configuration
configure_ports()

#to test: integration
#to test: component
# Pickup_brick function to pickup a brick
def pickup_brick():
    CONVEYOR.set_position_relative(-200)


# throw_brick function to throw a brick
def throw_brick():
    CONVEYOR.set_position_reltive(250)


#slow_conveyor to make the conveyor go slower then its speed
def speed_conveyor():
    CONVEYOR.set_dps(400)


if "name" == "main":
    speed_conveyor()
    busy_sleep(0.1)
    pickup_brick()



