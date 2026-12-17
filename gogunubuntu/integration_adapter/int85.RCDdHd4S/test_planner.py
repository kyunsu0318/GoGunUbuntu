import json
import time
import subprocess
from pathlib import Path

import rclpy
from rcl_interfaces.srv import GetParameters

def prefix(pkg):
    return Path(subprocess.check_output(
        ["ros2", "pkg", "prefix", pkg],
        text=True
    ).strip())

C = prefix("autoware_planning_config") / \
    "share/autoware_planning_config/config/scenario_planning"

V = prefix("sample_vehicle_description") / \
    "share/sample_vehicle_description/config/vehicle_info.param.yaml"

M = C / "lane_driving/motion_planning/motion_velocity_planner"
S = C / "common/autoware_velocity_smoother"

pkg = "autoware_motion_velocity_planner"
exe = prefix(pkg)/"lib"/pkg/"autoware_motion_velocity_planner_node"

modules = [
    "autoware::motion_velocity_planner::ObstacleStopModule",
    "autoware::motion_velocity_planner::ObstacleSlowDownModule",
    "autoware::motion_velocity_planner::ObstacleCruiseModule"
]

params = [
    V,
    C/"common/common.param.yaml",
    C/"common/nearest_search.param.yaml",
    S/"velocity_smoother.param.yaml",
    S/"Analytical.param.yaml",
    M/"motion_velocity_planner.param.yaml",
    M/"obstacle_stop.param.yaml",
    M/"obstacle_slow_down.param.yaml",
    M/"obstacle_cruise.param.yaml"
]

args = [
    str(exe), "--ros-args",
    "-r", "__ns:=/int85",
    "-r", "__node:=motion_velocity_planner",
    "-p", "use_sim_time:=false",
    "-p", "launch_modules:="+json.dumps(modules)
]

for p in params:
    assert p.is_file(), p
    args += ["--params-file", str(p)]

remaps = {
    "~/input/trajectory": "/int85/input/trajectory",
    "~/input/vector_map": "/int85/input/vector_map",
    "~/input/vehicle_odometry": "/int85/input/odom",
    "~/input/accel": "/int85/input/acceleration",
    "~/input/dynamic_objects": "/int85/input/objects",
    "~/input/no_ground_pointcloud": "/int85/input/pointcloud",
    "~/input/traffic_signals": "/int85/input/traffic_signals",
    "~/input/virtual_traffic_light_states": "/int85/input/virtual_traffic_lights",
    "~/input/occupancy_grid": "/int85/input/occupancy_grid",
    "~/output/trajectory": "/int85/output/trajectory",
    "~/output/velocity_limit": "/int85/output/velocity_limit",
    "~/output/clear_velocity_limit": "/int85/output/clear_velocity_limit",
    "~/output/stop_reasons": "/int85/output/stop_reasons",
    "~/output/velocity_factors": "/int85/output/velocity_factors",
    "/tf": "/int85/tf",
    "/tf_static": "/int85/tf_static"
}

for a,b in remaps.items():
    args += ["-r", a+":="+b]

rclpy.init(args=[])
n = rclpy.create_node("int85_test")
proc = None
log = None

try:
    for _ in range(15):
        rclpy.spin_once(n, timeout_sec=.2)

    assert len(n.get_node_names_and_namespaces()) == 1

    log = open("planner.log", "w")

    proc = subprocess.Popen(
        args, stdout=log, stderr=subprocess.STDOUT
    )

    def tick():
        assert proc.poll() is None, "PLANNER EXITED"

        assert not n.get_publishers_info_by_topic("/ctrl_cmd")
        assert not n.get_subscriptions_info_by_topic("/ctrl_cmd")

        rclpy.spin_once(n, timeout_sec=.2)

    def wait(fn, seconds):
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            tick()
            if fn():
                return True
        return False

    name = "motion_velocity_planner"
    ns = "/int85"

    assert wait(
        lambda: (name, ns) in
        n.get_node_names_and_namespaces(),
        30
    ), "PLANNER NOT FOUND"

    client = n.create_client(
        GetParameters,
        ns+"/"+name+"/get_parameters"
    )

    assert wait(client.service_is_ready, 15)

    req = GetParameters.Request()
    req.names = [
        "launch_modules",
        "obstacle_stop.stop_planning.stop_margin",
        "obstacle_slow_down.slow_down_planning.slow_down_min_acc",
        "obstacle_cruise.option.planning_algorithm"
    ]

    future = client.call_async(req)

    assert wait(future.done, 15)

    values = future.result().values

    assert list(values[0].string_array_value) == modules

    print("CONFIGURED MODULES:", modules)

    for key, value in zip(req.names[1:], values[1:]):
        assert value.type != 0, key
        print(key, value)

    subs = n.get_subscriber_names_and_types_by_node(name, ns)
    pubs = n.get_publisher_names_and_types_by_node(name, ns)

    print("=== PLANNER INPUTS ===")
    for topic, types in subs:
        print(topic, types)

    print("=== PLANNER OUTPUTS ===")
    for topic, types in pubs:
        print(topic, types)

    assert "/int85/input/trajectory" in dict(subs)
    assert "/int85/output/trajectory" in dict(pubs)

    Path("report.json").write_text(json.dumps({
        "configured_modules": modules,
        "inputs": subs,
        "outputs": pubs,
        "startup_pass": True,
        "obstacle_response_verified": False,
        "test_only": True,
        "driving_permitted": False
    }, indent=2))

    print("INT85 PLANNER STARTUP PASS")

finally:
    if proc is not None and proc.poll() is None:
        proc.terminate()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()

    if log:
        log.close()

    n.destroy_node()
    rclpy.try_shutdown()

    print("CONTROL_BLOCKED")
    print("DRIVING_PERMITTED=false")
