#!/usr/bin/env python3
from morai_ros2_msgs.msg import CtrlCmd


def make_safe_brake():
    msg = CtrlCmd()

    msg.longl_cmd_type = 1
    msg.accel = 0.0
    msg.brake = 1.0
    msg.velocity = 0.0
    msg.acceleration = 0.0
    msg.front_steer = 0.0
    msg.rear_steer = 0.0

    return msg


def main():
    cmd = make_safe_brake()

    assert cmd.longl_cmd_type == 1
    assert cmd.accel == 0.0
    assert cmd.brake == 1.0
    assert cmd.velocity == 0.0
    assert cmd.acceleration == 0.0
    assert cmd.front_steer == 0.0
    assert cmd.rear_steer == 0.0

    print("SAFE_BRAKE_CONTRACT: PASS")
    print("BRAKE:", cmd.brake)
    print("ACCEL:", cmd.accel)
    print("VELOCITY:", cmd.velocity)
    print("STEERING:", cmd.front_steer)
    print("PUBLISHER: NOT CREATED")
    print("ACTUATOR: OUTPUT OFF")


if __name__ == "__main__":
    main()
