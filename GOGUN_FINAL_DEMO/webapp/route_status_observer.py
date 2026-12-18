"""Read-only route-status file producer for the recovered Streamlit panel.

Publishes no ROS topics or services; requires one stable endpoint per input.
Only writes gogun_route_status.json next to this file.
"""
import json
import math
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from rosidl_runtime_py.utilities import get_message

APP = Path(__file__).resolve().parent
TOPICS = {
    "route": "/planning/mission_planning/route",
    "state": "/api/routing/state",
    "odom": "/localization/kinematic_state",
    "mode": "/system/operation_mode/state",
    "pause": "/control/vehicle_cmd_gate/is_paused",
}
class Observer(Node):
    def __init__(self):
        super().__init__("gogun_route_status_observer")
        self.samples = {}
        self.endpoints = {}
        self.create_timer(.5, self.tick)

    def receive(self, key, msg):
        self.samples[key] = (time.monotonic(), msg)

    def tick(self):
        for key, topic in TOPICS.items():
            eps = self.get_publishers_info_by_topic(topic)
            gid = tuple(eps[0].endpoint_gid) if len(eps) == 1 else None
            prev = self.endpoints.get(key)
            if prev and prev[0] != gid:
                self.destroy_subscription(prev[1])
                self.endpoints.pop(key)
                self.samples.pop(key, None)
            if gid is not None and key not in self.endpoints:
                ep = eps[0]
                qos = QoSProfile(depth=1, reliability=ep.qos_profile.reliability,
                                 durability=ep.qos_profile.durability)
                sub = self.create_subscription(get_message(ep.topic_type), topic,
                        lambda msg, k=key: self.receive(k, msg), qos)
                self.endpoints[key] = gid, sub
        data = dict(updated_at=time.time(), connected=False, route_state="UNKNOWN",
                    official_stop=False, paused=False, segment_count=0, goal=None)
        try:
            if len(self.endpoints) != len(TOPICS) or len(self.samples) != len(TOPICS):
                raise ValueError("waiting for complete inputs")
            if time.monotonic() - self.samples["odom"][0] > 1:
                raise ValueError("odometry stale")
            messages = {k: v[1] for k, v in self.samples.items()}
            r, s, mode, pause = (messages[k] for k in ("route", "state", "mode", "pause"))
            state = next((name for name in ("SET", "ARRIVED", "UNSET", "CHANGING")
                          if getattr(s, name, None) == s.state), "UNKNOWN")
            p, q = r.goal_pose.position, r.goal_pose.orientation
            goal = dict(x=p.x, y=p.y, z=p.z, frame_id=r.header.frame_id,
                        yaw=math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))
            data.update(connected=state in ("SET", "ARRIVED") and bool(r.segments)
                        and r.header.frame_id == "map", route_state=state,
                        segment_count=len(r.segments), goal=goal,
                        official_stop=mode.mode == 1 and not mode.is_autoware_control_enabled
                        and not mode.is_in_transition,
                        paused=getattr(pause, "is_paused", getattr(pause, "data", None)) is True)
        except (AttributeError, KeyError, ValueError, TypeError):
            pass
        path = APP / "gogun_route_status.json"
        temp = path.with_suffix(".tmp")
        temp.write_text(json.dumps(data, ensure_ascii=False, allow_nan=False))
        temp.replace(path)

def main():
    rclpy.init()
    node = Observer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == "__main__":
    main()
