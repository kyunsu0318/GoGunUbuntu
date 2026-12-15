#!/usr/bin/env python3
import sys
import csv
import time
import math
from pathlib import Path
from datetime import datetime

import rclpy
from rclpy.qos import qos_profile_sensor_data
from morai_ros2_msgs.msg import CtrlCmd

sys.path.insert(0, str(Path.home() / "morai_ws/tools"))
from kcity_arbiter_ros_dryrun_v2 import ArbiterV2


def main():
    logdir = Path.home() / "morai_ws/logs"
    logdir.mkdir(parents=True, exist_ok=True)

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    path = logdir / f"kcity_brake_response_{stamp}.csv"

    rclpy.init()
    node = ArbiterV2()

    observed = {
        "msg": None,
        "time": None,
        "count": 0
    }

    def on_control(msg):
        observed["msg"] = msg
        observed["time"] = time.monotonic()
        observed["count"] += 1

    sub = node.create_subscription(
        CtrlCmd,
        "/ctrl_cmd",
        on_control,
        qos_profile_sensor_data
    )

    fields = [
        "time_s", "speed_kmh",
        "accel_feedback", "brake_feedback",
        "ctrl_type", "ctrl_brake",
        "candidate_type", "candidate_velocity",
        "gate_paused", "operation_mode",
        "autoware_enabled", "gear",
        "ctrl_publishers"
    ]

    samples = 0
    max_speed = 0.0
    max_owners = 0
    last_ego_time = None
    start = time.monotonic()

    print("===== BRAKE RESPONSE RECORDER =====")
    print("READ ONLY | ACTUATOR OFF", flush=True)

    try:
        with path.open("x", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(fields)

            while time.monotonic() - start < 5.0:
                rclpy.spin_once(node, timeout_sec=0.05)

                owners = node.count_publishers("/ctrl_cmd")
                max_owners = max(max_owners, owners)

                if not node.fresh("ego", 0.5):
                    continue

                ego_time = node.data["ego"][1]
                if ego_time == last_ego_time:
                    continue
                last_ego_time = ego_time

                e = node.get("ego")
                c = observed["msg"]
                candidate = node.get("candidate")
                gate = node.get("gate")
                op = node.get("op")
                gear = node.get("gear")

                v = e.velocity
                speed = math.sqrt(
                    v.x*v.x + v.y*v.y + v.z*v.z
                ) * 3.6

                if not math.isfinite(speed):
                    continue

                max_speed = max(max_speed, speed)

                writer.writerow([
                    round(time.monotonic()-start, 4),
                    round(speed, 6),
                    e.accel,
                    e.brake,
                    c.longl_cmd_type if c else "",
                    c.brake if c else "",
                    candidate.longl_cmd_type
                    if candidate else "",
                    candidate.velocity
                    if candidate else "",
                    gate.data if gate else "",
                    op.mode if op else "",
                    op.is_autoware_control_enabled
                    if op else "",
                    gear.report if gear else "",
                    owners
                ])

                samples += 1

        gate = node.get("gate")
        op = node.get("op")

        ready = (
            samples >= 10
            and max_speed <= 0.2
            and max_owners == 0
            and observed["count"] == 0
            and gate is not None
            and gate.data is True
            and op is not None
            and not op.is_autoware_control_enabled
        )

        print("===== RESULT =====")
        print("CSV_FILE:", path)
        print("EGO_SAMPLES:", samples)
        print("MAX_SPEED_KMH:", round(max_speed, 6))
        print("CTRL_MESSAGES:", observed["count"])
        print("MAX_CTRL_PUBLISHERS:", max_owners)
        print("RECORDER_BASELINE:",
              "PASS" if ready else "CHECK_REQUIRED")
        print("REAL_BRAKE_TEST: NOT PERFORMED")
        print("ACTUATOR: OUTPUT OFF")

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
