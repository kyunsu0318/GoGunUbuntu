import time
import signal
import subprocess
import sys
import rclpy

from rosidl_runtime_py.utilities import (
    get_message, get_service
)

rclpy.init()
node = rclpy.create_node("erp42_guarded_drive")

topic = "/system/operation_mode/availability"

last = None
failed = False
proc = None

def callback(msg):
    global last, failed

    last = time.monotonic()

    if not msg.autonomous or not msg.emergency_stop:
        failed = True
        print("WATCHDOG: AVAILABILITY LOST")

def spin(sec):
    end = time.monotonic()+sec
    while time.monotonic()<end:
        rclpy.spin_once(node,timeout_sec=0.05)

def emergency_stop():
    name = "/api/operation_mode/change_to_stop"
    services = dict(node.get_service_names_and_types())

    cls = get_service(services[name][0])
    client = node.create_client(cls,name)

    if not client.wait_for_service(timeout_sec=1):
        print("STOP SERVICE UNAVAILABLE")
        return

    future = client.call_async(cls.Request())

    rclpy.spin_until_future_complete(
        node,future,timeout_sec=3
    )

    if future.done():
        print("WATCHDOG STOP:",future.result())
    else:
        print("WATCHDOG STOP TIMEOUT")

try:
    spin(2)

    types = dict(node.get_topic_names_and_types())
    eps = node.get_publishers_info_by_topic(topic)

    assert len(eps)==1

    sub = node.create_subscription(
        get_message(types[topic][0]),
        topic,callback,eps[0].qos_profile
    )

    spin(1)

    assert not failed
    assert last is not None
    assert time.monotonic()-last<0.5

    assert sys.argv[1] in [
        "erp42_steering_verify.py",
        "erp42_continuous_drive.py"
    ]

    print("DRIVE WATCHDOG: ACTIVE")

    proc = subprocess.Popen([
        sys.executable,"-u",sys.argv[1]
    ])

    while proc.poll() is None:
        rclpy.spin_once(node,timeout_sec=0.05)

        if failed or time.monotonic()-last>=0.5:
            print("WATCHDOG: SAFETY STOP")

            proc.send_signal(signal.SIGINT)
            emergency_stop()

            raise RuntimeError("Availability failure")

    if proc.returncode != 0:
        raise RuntimeError("Drive failed")

finally:
    if proc is not None and proc.poll() is None:
        proc.send_signal(signal.SIGINT)

        try:
            proc.wait(timeout=6)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()

    node.destroy_node()

    if rclpy.ok():
        rclpy.shutdown()
