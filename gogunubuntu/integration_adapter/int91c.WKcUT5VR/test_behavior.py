import json
import re
import time
import yaml
import subprocess
import xml.etree.ElementTree as ET

from pathlib import Path

import rclpy
from rcl_interfaces.srv import GetParameters

def prefix(pkg):
    return Path(subprocess.check_output(
        ["ros2", "pkg", "prefix", pkg],
        text=True
    ).strip())

def share(pkg):
    return prefix(pkg)/"share"/pkg

C = share("autoware_planning_config")/"config"
S = C/"scenario_planning"

B = S/"lane_driving/behavior_planning/behavior_path_planner"

V = share("sample_vehicle_description") / \
    "config/vehicle_info.param.yaml"

L = share("autoware_planning_launch") / \
    "launch/scenario_planning/lane_driving/behavior_planning/behavior_planning.launch.xml"

preset = yaml.safe_load(
    (C/"preset/default_preset.yaml").read_text()
)

defaults = {}

for item in preset["launch"]:
    if "arg" in item:
        a = item["arg"]
        defaults[a["name"]] = str(a.get("default")).lower()

modules = []

for e in ET.parse(L).getroot().iter("let"):
    if e.get("name") != "behavior_path_planner_launch_modules":
        continue

    names = re.findall(
        r"autoware::behavior_path_planner::\w+",
        e.get("value", "")
    )

    condition = re.search(
        r"\$\(var (\w+)\)",
        e.get("if", "")
    )

    if condition and defaults.get(condition[1]) != "true":
        continue

    if not condition and e.get("if"):
        continue

    for name in names:
        if name not in modules:
            modules.append(name)

assert any("StaticObstacleAvoidance" in m for m in modules)
assert any("AvoidanceByLaneChange" in m for m in modules)

print("CONFIGURED MODULES:", modules)

pkg = "autoware_behavior_path_planner"
exe = prefix(pkg)/"lib"/pkg/"autoware_behavior_path_planner_node"

params = [
    S/"common/common.param.yaml",
    V,
    S/"common/nearest_search.param.yaml",
    B/"behavior_path_planner.param.yaml",
    B/"scene_module_manager.param.yaml"
]

params += sorted(
    p for p in B.rglob("*.param.yaml")
    if p not in params
)

args = [
    str(exe), "--ros-args",
    "-r", "__ns:=/int91c",
    "-r", "__node:=behavior_path_planner",
    "-p", "use_sim_time:=false",
    "-p", "launch_modules:="+json.dumps(modules)
]

for p in params:
    assert p.is_file(), p
    args += ["--params-file", str(p)]

for key in (
    "route", "vector_map", "perception",
    "occupancy_grid_map", "costmap",
    "traffic_signals", "odometry", "accel", "scenario"
):
    args += ["-r", "~/input/"+key+":=/int91c/input/"+key]

for key in (
    "path", "turn_indicators_cmd",
    "hazard_lights_cmd", "modified_goal"
):
    args += ["-r", "~/output/"+key+":=/int91c/output/"+key]

args += [
    "-r", "/tf:=/int91c/tf",
    "-r", "/tf_static:=/int91c/tf_static"
]


args += [
    "-r", "/system/operation_mode/state:=/int91c/test/operation_mode",
    "-r", "/planning/scenario_planning/max_velocity:=/int91c/test/max_velocity"
]

rclpy.init(args=[])
n = rclpy.create_node("int91c_test")
proc = None

try:
    for _ in range(15):
        rclpy.spin_once(n, timeout_sec=.2)

    assert len(n.get_node_names_and_namespaces()) == 1, \
        "TEST DOMAIN IN USE"

    with open("behavior_planner.log", "w") as log:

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

        name = "behavior_path_planner"
        ns = "/int91c"

        assert wait(
            lambda: (name, ns) in n.get_node_names_and_namespaces(),
            30
        ), "NODE MISSING"

        client = n.create_client(
            GetParameters,
            ns+"/"+name+"/get_parameters"
        )

        assert wait(client.service_is_ready, 15)

        req = GetParameters.Request()
        req.names = ["launch_modules"]

        future = client.call_async(req)

        assert wait(future.done, 15)

        actual = list(
            future.result().values[0].string_array_value
        )

        assert actual == modules

        end = time.monotonic()+5

        while time.monotonic() < end:
            tick()

        subs = n.get_subscriber_names_and_types_by_node(name, ns)
        pubs = n.get_publisher_names_and_types_by_node(name, ns)

        print("=== BEHAVIOR PLANNER INPUTS ===")
        for t in subs:
            print(t)

        print("=== BEHAVIOR PLANNER OUTPUTS ===")
        for t in pubs:
            print(t)

        assert "/int91c/input/route" in dict(subs)
        assert "/int91c/input/perception" in dict(subs)
        assert "/int91c/output/path" in dict(pubs)


        from behavior_fixture import run
        path_result = run(n, tick)

        Path("report.json").write_text(json.dumps({
            "configured_modules": actual,
            "inputs": subs,
            "outputs": pubs,
            "startup_pass": True,
            "path_result": path_result,
            "avoidance_verified": False,
            "lane_change_verified": False,
            "test_only": True,
            "driving_permitted": False
        }, indent=2))

        print("INT91C BEHAVIOR PLANNER STARTUP PASS")

finally:
    if proc is not None and proc.poll() is None:
        proc.terminate()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()

    n.destroy_node()
    rclpy.try_shutdown()

    print("CONTROL_BLOCKED")
    print("DRIVING_PERMITTED=false")
