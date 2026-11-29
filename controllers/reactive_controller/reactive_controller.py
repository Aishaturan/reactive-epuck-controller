"""State-machine controller for the e-puck reactive-behaviour assignment.
The controller uses front distance sensors to trigger explicit state transitions.
"""
from controller import Robot

TIME_STEP = 32
MAX_SPEED = 6.28
FRONT_THRESHOLD = 135.0
LEFT_THRESHOLD = 135.0

DRIVE_TO_FIRST = 0
U_TURN = 1
DRIVE_TO_SECOND = 2
TURN_RIGHT = 3
DRIVE_FINAL = 4


def clamp(value, low, high):
    return max(low, min(high, value))


robot = Robot()
sensors = []
for index in range(8):
    sensor = robot.getDevice("ps" + str(index))
    sensor.enable(TIME_STEP)
    sensors.append(sensor)

left_motor = robot.getDevice("left wheel motor")
right_motor = robot.getDevice("right wheel motor")
left_motor.setPosition(float("inf"))
right_motor.setPosition(float("inf"))


def sensor_values():
    return [sensor.getValue() for sensor in sensors]


def front_blocked(values):
    return max(values[7], values[0]) >= FRONT_THRESHOLD


def left_blocked(values):
    return max(values[6], values[7]) >= LEFT_THRESHOLD


def set_speed(left, right):
    left_motor.setVelocity(clamp(left, -MAX_SPEED, MAX_SPEED))
    right_motor.setVelocity(clamp(right, -MAX_SPEED, MAX_SPEED))


state = DRIVE_TO_FIRST
state_started = 0.0
u_turn_started = 0.0
right_turn_started = 0.0

while robot.step(TIME_STEP) != -1:
    values = sensor_values()
    now = robot.getTime()

    if state == DRIVE_TO_FIRST:
        set_speed(3.0, 3.0)
        if front_blocked(values):
            state = U_TURN
            state_started = now
            u_turn_started = now

    elif state == U_TURN:
        set_speed(-3.0, 3.0)
        rear_blocked = max(values[3], values[4]) >= FRONT_THRESHOLD
        if (rear_blocked and now - u_turn_started > 0.35) or now - u_turn_started > 2.10:
            state = DRIVE_TO_SECOND
            state_started = now

    elif state == DRIVE_TO_SECOND:
        set_speed(3.0, 3.0)
        if front_blocked(values):
            state = TURN_RIGHT
            state_started = now
            right_turn_started = now

    elif state == TURN_RIGHT:
        set_speed(3.0, -3.0)
        if (not left_blocked(values) and now - right_turn_started > 0.30) or now - right_turn_started > 1.35:
            state = DRIVE_FINAL
            state_started = now

    elif state == DRIVE_FINAL:
        set_speed(3.0, 3.0)
        if now - state_started > 1.20:
            set_speed(0.0, 0.0)
            break
