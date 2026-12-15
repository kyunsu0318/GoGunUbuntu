import argparse
import json
import time
import threading
import subprocess
from pathlib import Path

import rclpy
from rclpy.node import Node

from autoware_perception_msgs.msg import (
    TrafficLightGroupArray,
    TrafficLightGroup,
    TrafficLightElement
)

BASE = Path(__file__).resolve().parent
E = TrafficLightElement

PLAN = json.loads(
    (BASE/"city_loop_offline_plan.json").read_text()
)

REQUIRED = set(PLAN["regulatory_ids"])

MAPPING = [
    m for m in json.loads(
        (BASE/"kcity2025_regulatory_mapping.json")
        .read_text()
    )["mapping"]
    if int(m["traffic_light_group_id"]) in REQUIRED
]

assert len(MAPPING) == 11

TABLE = {
    1: [(E.RED, E.CIRCLE)],
    4: [(E.AMBER, E.CIRCLE)],
    5: [(E.RED, E.CIRCLE)],
    16: [(E.GREEN, E.CIRCLE)],
    33: [
        (E.RED, E.CIRCLE),
        (E.GREEN, E.LEFT_ARROW)
    ],
    48: [
        (E.GREEN, E.CIRCLE),
        (E.GREEN, E.LEFT_ARROW)
    ]
}

def convert(code):
    elements = []

    if code not in TABLE:
        e = E()
        e.color = E.UNKNOWN
        e.shape = E.UNKNOWN
        e.status = E.UNKNOWN
        e.confidence = 0.0
        return [e]

    for color, shape in TABLE[code]:
        e = E()
        e.color = color
        e.shape = shape
        e.status = E.SOLID_ON
        e.confidence = 1.0
        elements.append(e)

    return elements


def convert_for_group(code, group_id):
    if int(group_id) != 5111225:
        return convert(code)

    # 좌회전 화살표가 확인된 경우에만 허용
    if code in (33, 48):
        return convert(33)

    # 일반 녹색, 황색, 누락, 만료는 정지
    return convert(1)


MAIN_ROUTE_IDS = [5043853, 5104821, 5047407, 5098983, 5054110, 5099460, 5053619, 5041215, 5051082, 5100756, 5030321, 5098686, 5081380, 5106198, 5036962, 5037026, 5038066, 5075972, 5081023, 5100471, 5038169, 5034664, 5034898, 5100564, 5053226, 3006520, 3006524, 3006528, 5089482, 5089205, 5095979, 5090939, 5090231, 5109585, 5035226, 5048362, 5055642, 5035082, 5049452, 5099628, 5041868, 5040418, 5038798, 5100150, 5035544, 5044923, 5051015, 5076825, 5081710, 5092070, 5092211, 5101245, 5090122, 5074191, 5043391, 5102742, 5022002, 5019689, 5020042, 5012451, 3006552, 3006556, 3006560, 3006564, 3006568, 3006572, 3006576, 3006580, 3006584, 3006588, 3006592, 3006596, 3006600, 3006448, 3006452, 3006456, 3006460, 3006464, 3006468, 3006472]
RETURN_ROUTE_IDS = [3006472, 5043853]

def classify_route(msg):
    ids = [
        int(s.preferred_primitive.id)
        for s in msg.segments
    ]

    if ids == MAIN_ROUTE_IDS:
        return "MAIN_LOOP"

    if ids == RETURN_ROUTE_IDS:
        return "RETURN_LOOP"

    return "UNAPPROVED"

def convert_scoped(code, group_id, route_mode):
    if int(group_id) != 5111225:
        return convert(code)

    if route_mode != "MAIN_LOOP":
        return convert(1)

    return convert_for_group(code,group_id)

def fresh_code(state, now):
    age = now - state.get(
        "received_monotonic", -1e10
    )

    if (
        not state.get("valid", False)
        or not 0 <= age <= 0.5
    ):
        return None

    return state.get("color")

def self_test():
    assert convert(1)[0].color == E.RED
    assert convert(4)[0].color == E.AMBER
    assert convert(16)[0].color == E.GREEN

    assert convert(33)[0].color == E.RED
    assert convert(33)[1].shape == E.LEFT_ARROW

    assert convert(48)[0].color == E.GREEN
    assert convert(None)[0].color == E.UNKNOWN
    assert convert(999)[0].color == E.UNKNOWN

    assert fresh_code({
        "valid": True,
        "color": 16,
        "received_monotonic": 10.0
    }, 11.0) is None

    print("SIGNAL CONVERSION: PASS")
    print("STALE SIGNAL REJECTION: PASS")
    print("REQUIRED SIGNAL GROUPS:", len(MAPPING))

class Bridge(Node):

    def __init__(self, topic):
        super().__init__("kcity2025_city_loop_signal_bridge")

        self.topic = topic
        self.latest = {}
        self.lock = threading.Lock()
        self.proc = None

        # 기존 신호등 Publisher와 충돌 방지
        for _ in range(20):
            rclpy.spin_once(
                self, timeout_sec=0.1
            )

        if self.count_publishers(topic) > 0:
            raise RuntimeError(
                "Existing signal publisher: " + topic
            )

        if self.count_subscribers(topic) == 0:
            raise RuntimeError(
                "No signal subscriber: " + topic
            )

        self.pub = self.create_publisher(
            TrafficLightGroupArray, topic, 10
        )

        from rosidl_runtime_py.utilities import get_message
        LaneletRoute = get_message('autoware_planning_msgs/msg/LaneletRoute')
        from rclpy.qos import QoSProfile, DurabilityPolicy

        self.route_mode = "UNAPPROVED"
        self.route_state_ok = False

        RouteState = get_message('autoware_planning_msgs/msg/RouteState')
        self.route_set_value = RouteState.SET

        self.route_state_sub = self.create_subscription(
            RouteState,
            '/planning/mission_planning/state',
            self.on_route_state,
            QoSProfile(
                depth=1,
                reliability=1,
                durability=1
            )
        )

        self.route_sub = self.create_subscription(
            LaneletRoute,
            "/planning/mission_planning/route",
            self.on_route,
            QoSProfile(
                depth=1,
                reliability=1,
                durability=1
            )
        )

        self.proc = subprocess.Popen(
            [
                str(Path.home()/
                    "morai_ws/gear_bridge_venv/bin/python"),
                "-u",
                str(BASE/"city_loop_signal_worker.py"),
                "--worker"
            ],
            stdout=subprocess.PIPE,
            text=True,
            bufsize=1
        )

        self.reader = threading.Thread(
            target=self.read_worker,
            daemon=True
        )

        self.reader.start()

        self.create_timer(0.1, self.publish)
        self.last_log = 0.0

    def on_route_state(self,msg):
        ok = msg.state == self.route_set_value

        if ok != self.route_state_ok:
            self.get_logger().info(
                "ROUTE STATE SET: " + str(ok)
            )

        self.route_state_ok = ok

        if not ok:
            self.route_mode = "UNAPPROVED"

    def on_route(self,msg):
        mode = classify_route(msg)

        if mode != self.route_mode:
            self.get_logger().info(
                "CITY30 ROUTE MODE: " + mode
            )

        self.route_mode = mode

    def read_worker(self):
        for line in self.proc.stdout:
            try:
                data = json.loads(line)

                latest = {
                    s["id"]: s
                    for s in data["states"]
                }

                with self.lock:
                    self.latest = latest

            except (ValueError, KeyError):
                continue

    def publish(self):
        now = time.monotonic()

        if self.count_publishers(self.topic) > 1:
            self.get_logger().error(
                "Competing signal publisher detected"
            )
            rclpy.shutdown()
            return

        msg = TrafficLightGroupArray()
        msg.stamp = self.get_clock().now().to_msg()

        valid = 0

        with self.lock:
            latest = dict(self.latest)

        for m in MAPPING:
            state = latest.get(
                m["morai_signal_id"], {}
            )

            code = fresh_code(state, now)

            group = TrafficLightGroup()
            group.traffic_light_group_id = int(
                m["traffic_light_group_id"]
            )

            group.elements = convert_scoped(
                code,
                group.traffic_light_group_id,
                self.route_mode
                if (
                    self.route_state_ok
                    and self.count_publishers('/planning/mission_planning/state') == 1
                    and self.count_publishers('/planning/mission_planning/route') == 1
                )
                else "UNAPPROVED"
            )
            msg.traffic_light_groups.append(group)

            if code in TABLE:
                valid += 1

        self.pub.publish(msg)

        if now-self.last_log >= 2.0:
            self.get_logger().info(
                f"LIVE SIGNALS: {valid}/{len(MAPPING)}"
            )
            self.last_log = now

    def close(self):
        if self.proc is not None:
            self.proc.terminate()
            try:
                self.proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait()

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--topic")
    args = parser.parse_args()

    if args.self_test:
        self_test()

    else:
        if not args.topic:
            parser.error("--topic is required")

        rclpy.init(args=[])
        node = None

        try:
            node = Bridge(args.topic)
            rclpy.spin(node)

        except KeyboardInterrupt:
            pass

        finally:
            if node is not None:
                node.close()
                node.destroy_node()

            if rclpy.ok():
                rclpy.shutdown()
