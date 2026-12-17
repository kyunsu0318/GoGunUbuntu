"""Validate INT-39 parameters and inspect the isolated ROS graph without route calls."""

import hashlib
import math
from pathlib import Path
import sys
import time
import xml.etree.ElementTree as ET


def vehicle(filename):
    import yaml

    file = Path(filename).resolve(strict=True)
    if "sample_vehicle" in str(file).lower():
        raise ValueError("sample_vehicle 파라미터는 ERP42 입력으로 사용할 수 없습니다")
    raw = file.read_bytes()
    config = yaml.safe_load(raw)
    params = {}
    for scope in ("/**", "mission_planner", "/int39/mission_planner"):
        block = config.get(scope, {})
        params.update(block.get("ros__parameters", {}))

    names = ("wheel_radius", "wheel_width", "wheel_base", "wheel_tread",
             "front_overhang", "rear_overhang", "left_overhang", "right_overhang",
             "vehicle_height", "max_steer_angle")
    values = {}
    for name in names:
        value = params.get(name)
        minimum = 0 if name.endswith("overhang") else 1e-6
        if type(value) not in (int, float) or not math.isfinite(value) or value < minimum:
            raise ValueError(f"ERP42 유효 파라미터 누락: {name}")
        values[name] = float(value)
    if (values["wheel_base"], values["wheel_tread"]) in {(2.79, 1.64), (2.74, 1.63)}:
        raise ValueError("로컬 sample/test 차량의 wheel_base 및 wheel_tread와 동일합니다")
    length = values["wheel_base"] + values["front_overhang"] + values["rear_overhang"]
    width = values["wheel_tread"] + values["left_overhang"] + values["right_overhang"]
    print(f"ERP42 입력 {file} SHA-256 {hashlib.sha256(raw).hexdigest()}", file=sys.stderr)
    print(f"footprint L×W {length:.4f} × {width:.4f} m, "
          f"H {values['vehicle_height']:.4f} m, wheelbase {values['wheel_base']:.4f} m", file=sys.stderr)
    for name, value in values.items():
        print(f"{name}:={value!r}")


def layout(share):
    import yaml

    share = Path(share)
    package = ET.parse(share / "package.xml").getroot()
    launch = ET.parse(share / "launch/mission_planner.launch.xml").getroot()
    private_remaps = {
        n.get("exec"): {r.get("from") for r in n.findall("remap")}
        for n in launch.iter("node") if n.get("pkg") == "autoware_mission_planner_universe"
    }
    required = {
        "mission_planner": {"~/input/vector_map", "~/input/odometry", "~/input/operation_mode_state",
                            "~/route", "~/state"},
        "route_selector": {"~/planner/route", "~/planner/state", "~/planner/clear_route",
                           "~/planner/set_lanelet_route", "~/planner/set_waypoint_route",
                           "~/main/route", "~/main/state"},
    }
    for exe, endpoints in required.items():
        missing = endpoints - private_remaps.get(exe, set())
        if missing:
            raise ValueError(f"설치 launch 계약 확인 실패 {exe}: {', '.join(sorted(missing))}")

    config = yaml.safe_load((share / "config/mission_planner.param.yaml").read_text())
    params = config.get("/**", {}).get("ros__parameters", {})
    if params.get("map_frame") != "map" or params.get("check_footprint_inside_lanes") is not True:
        raise ValueError("설치 planner YAML의 map 프레임 및 footprint 검사 설정을 확인하세요")
    print(f"{package.findtext('name')} package.xml version={package.findtext('version')}")
    print(f"설치된 Universe launch 및 planner YAML: {share}")


def odometry():
    import yaml

    message, = (doc for doc in yaml.safe_load_all(sys.stdin) if doc is not None)
    frame = message["header"]["frame_id"]
    if frame != "map":
        raise ValueError(f"Odometry의 pose frame이 map이 아닙니다: {frame!r}")
    pose = message["pose"]["pose"]
    position = tuple(pose["position"][axis] for axis in "xyz")
    orientation = tuple(pose["orientation"][axis] for axis in "xyzw")
    if not all(math.isfinite(value) for value in (*position, *orientation)) or not any(orientation):
        raise ValueError("Odometry의 위치 또는 자세 쿼터니언이 유효하지 않습니다")
    print(f"Odometry {frame}/{message['child_frame_id']} XYZ: "
          f"{position[0]:.7f} {position[1]:.7f} {position[2]:.7f}")


def graph(map_topic, odom_topic):
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rosidl_runtime_py.utilities import get_message

    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
    rclpy.init(args=[])
    node = rclpy.create_node("graph_probe", namespace="/int39", start_parameter_services=False,
                             enable_rosout=False)
    namespace = "/int39"
    planner, selector = "mission_planner", "route_selector"
    services = {f"{namespace}/{planner}/{key}" for key in
                ("clear_route", "set_lanelet_route", "set_waypoint_route")}
    planner_outputs = {f"{namespace}/{planner}/{key}" for key in ("route", "state")}
    state_topics = (f"{namespace}/{planner}/state", f"{namespace}/{selector}/main/state")
    external_topics = {"/parameter_events", "/rosout"}
    expected_inputs = {map_topic, odom_topic}
    subscriptions = {}
    received = {}
    deadline = time.monotonic() + 30.0

    def read_endpoints(name):
        pubs = dict(node.get_publisher_names_and_types_by_node(name, namespace))
        subs = dict(node.get_subscriber_names_and_types_by_node(name, namespace))
        servers = dict(node.get_service_names_and_types_by_node(name, namespace))
        clients = dict(node.get_client_names_and_types_by_node(name, namespace))
        allowed_subscriptions = external_topics | (expected_inputs if name == planner else set())
        unchecked = ((pubs.keys() - external_topics) | (subs.keys() - allowed_subscriptions)
                     | servers.keys() | clients.keys())
        unsafe = {endpoint for endpoint in unchecked if not endpoint.startswith(namespace + "/")}
        if unsafe:
            raise ValueError(f"/int39 밖에 발견된 노드 인터페이스 {name}: {sorted(unsafe)}")
        return pubs, subs, servers, clients

    def subscribe_state(topic, types):
        if topic in subscriptions:
            return
        if len(types) != 1:
            raise ValueError(f"RouteState 타입이 단일하지 않습니다: {topic}")
        message = get_message(types[0])
        expected_state = message.UNSET
        subscriptions[topic] = node.create_subscription(
            message, topic, lambda msg: received.update({topic: (msg.state, expected_state)}), qos
        )

    status = "두 노드 discovery 대기"
    try:
        while time.monotonic() < deadline:
            nodes = node.get_node_names_and_namespaces()
            for name in (planner, selector):
                if nodes.count((name, namespace)) > 1:
                    raise ValueError(f"중복 /int39 노드: {name}")
            if all((name, namespace) in nodes for name in (planner, selector)):
                pp, ps, pv, _ = read_endpoints(planner)
                sp, ss, sv, sc = read_endpoints(selector)
                selector_services = {f"{namespace}/{selector}/{branch}/{key}"
                                     for branch in ("main", "mrm") for key in
                                     ("clear_route", "set_lanelet_route", "set_waypoint_route")}
                required_outputs = {f"{namespace}/{selector}/{branch}/{key}"
                                    for branch in ("main", "mrm") for key in ("route", "state")}
                connected = (expected_inputs <= ps.keys() and planner_outputs <= pp.keys()
                             and planner_outputs <= ss.keys() and services <= pv.keys()
                             and services <= sc.keys() and selector_services <= sv.keys()
                             and required_outputs <= sp.keys()
                             and all(pp[key] == ss[key] for key in planner_outputs)
                             and all(pv[key] == sc[key] for key in services))
                if connected:
                    subscribe_state(state_topics[0], pp[state_topics[0]])
                    subscribe_state(state_topics[1], sp[state_topics[1]])
                    status = f"RouteState UNSET 대기: {received}"
                    if all(topic in received and received[topic][0] == received[topic][1]
                           for topic in state_topics):
                        print("INT-39 graph OK: 지도·Odometry 입력, 내부 서비스/토픽, planner 및 main UNSET")
                        return
                else:
                    status = "두 노드 발견, remap/타입 연결 대기"
            rclpy.spin_once(node, timeout_sec=0.25)
        raise ValueError(f"INT-39 초기화 미확인 (30초): {status}")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    action, *arguments = sys.argv[1:]
    try:
        {"vehicle": vehicle, "layout": layout, "odometry": odometry, "graph": graph}[action](*arguments)
    except Exception as error:
        print(f"INT-39 {action} 실패: {error}", file=sys.stderr)
        sys.exit(1)
