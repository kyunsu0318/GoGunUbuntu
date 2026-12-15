import math
import time
import json
import subprocess
from pathlib import Path
from collections import Counter

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy, DurabilityPolicy

from composition_interfaces.srv import (
    ListNodes, LoadNode, UnloadNode
)

from rcl_interfaces.srv import (
    ListParameters, GetParameters
)

from rcl_interfaces.msg import Parameter as ParameterMsg

from ament_index_python.packages import get_package_prefix
from ament_index_python.resources import get_resource
from rosidl_runtime_py.utilities import get_message
from rosidl_runtime_py.convert import message_to_ordereddict

HOME = Path.home()
LOGS = HOME/"morai_ws/logs/reboot_restore"
LOGS.mkdir(parents=True, exist_ok=True)

ROOT = "/pointcloud_container"

RAW = "/sensing/lidar/concatenated/pointcloud"
CROP = "/perception/obstacle_segmentation/range_cropped/pointcloud"
GROUND = "/perception/obstacle_segmentation/single_frame/pointcloud"
GRID = "/perception/occupancy_grid_map/map"
OBSTACLE = "/perception/obstacle_segmentation/pointcloud"

targets = [
    {
        "node":"/perception/obstacle_segmentation/crop_box_filter",
        "manager":"/morai_crop_recovery_city30",
        "package":"autoware_pointcloud_preprocessor",
        "plugin":"autoware::pointcloud_preprocessor::CropBoxFilterComponent",
        "remaps":[
            "~/input/points:="+RAW,
            "~/output/points:="+CROP
        ],
        "output":CROP
    },
    {
        "node":"/perception/occupancy_grid_map/occupancy_grid_map_node",
        "manager":"/morai_occupancy_recovery_city30",
        "package":"autoware_probabilistic_occupancy_grid_map",
        "plugin":"autoware::occupancy_grid_map::PointcloudBasedOccupancyGridMapNode",
        "remaps":[
            "~/input/raw_pointcloud:="+RAW,
            "~/input/obstacle_pointcloud:="+GROUND,
            "~/output/occupancy_grid_map:="+GRID
        ],
        "output":GRID
    }
]

rclpy.init()
n = Node("city30_component_recovery")

samples = {}
received = {}
subs = {}
counts = Counter()

def spin(seconds):
    end = time.monotonic()+seconds

    while time.monotonic()<end:
        rclpy.spin_once(n, timeout_sec=0.05)

def wait_for(condition,seconds):
    end = time.monotonic()+seconds

    while time.monotonic()<end:
        if condition():
            return True

        spin(0.1)

    return condition()

def call(cls,service,request,timeout=15):

    client=n.create_client(cls,service)

    try:
        assert client.wait_for_service(
            timeout_sec=5
        ),service

        future=client.call_async(request)

        assert wait_for(
            future.done,timeout
        ),("SERVICE TIMEOUT",service)

        return future.result()

    finally:
        n.destroy_client(client)

def subscribe(topic,raw=False):

    if topic in subs:
        return True

    pubs=n.get_publishers_info_by_topic(topic)

    if len(pubs)!=1:
        return False

    ep=pubs[0]

    qos=QoSProfile(
        depth=5,
        reliability=(
            ReliabilityPolicy.BEST_EFFORT
            if raw else ep.qos_profile.reliability
        ),
        durability=(
            DurabilityPolicy.VOLATILE
            if raw else ep.qos_profile.durability
        )
    )

    def callback(msg):
        counts[topic]+=1

        if not raw:
            samples[topic]=msg
            received[topic]=time.monotonic()

    subs[topic]=n.create_subscription(
        get_message(ep.topic_type),
        topic,
        callback,
        qos,
        raw=raw
    )

    return True

def safe_stop():

    ego = "/ego_vehicle_status"
    ctrl = "/ctrl_cmd"
    op = "/system/operation_mode/state"
    pause = "/control/vehicle_cmd_gate/is_paused"
    gate = "/control/vehicle_cmd_gate/operation_mode"

    topics = [ego, ctrl, op, pause, gate]

    for topic in [op, pause, gate]:

        if topic in subs:
            n.destroy_subscription(subs.pop(topic))

        samples.pop(topic, None)
        received.pop(topic, None)

    for topic in topics:

        assert wait_for(
            lambda: subscribe(topic), 5
        ), ("MISSING PUBLISHER", topic)

    for topic in [op, pause, gate]:

        endpoints = n.get_publishers_info_by_topic(topic)

        assert len(endpoints) == 1

        print(
            "STATE QOS:", topic,
            endpoints[0].qos_profile.durability
        )

    request = GetParameters.Request()
    request.names = ["maintenance_hold"]

    result = call(
        GetParameters,
        "/morai_vehicle_interface_v5/get_parameters",
        request
    )

    assert result.values[0].bool_value

    def blockers():

        issues = []
        now = time.monotonic()

        for topic in topics:

            if topic not in samples:
                issues.append("MISSING:" + topic)

            if len(n.get_publishers_info_by_topic(topic)) != 1:
                issues.append("PUBLISHER_COUNT:" + topic)

        if issues:
            return issues

        for topic in [ego, ctrl, gate]:

            if now - received.get(topic, 0) >= 0.5:
                issues.append("STALE:" + topic)

        for topic in [op, pause]:

            endpoints = n.get_publishers_info_by_topic(topic)

            if len(endpoints) != 1:
                issues.append("PUBLISHER_CHANGED:" + topic)
                continue

            durability = endpoints[0].qos_profile.durability

            if durability != DurabilityPolicy.TRANSIENT_LOCAL:

                if now - received.get(topic, 0) >= 0.5:
                    issues.append("STALE_VOLATILE:" + topic)

        v = samples[ego].velocity

        speed = math.hypot(v.x, v.y, v.z)

        if not speed < 0.05:
            issues.append(f"SPEED:{speed * 3.6:.4f}km/h")

        c = samples[ctrl]

        if not c.brake >= 0.99:
            issues.append("BRAKE_NOT_FULL")

        if c.longl_cmd_type != 1:
            issues.append("INVALID_COMMAND_TYPE")

        for topic in [op, gate]:

            state = samples[topic]

            required = [
                "mode",
                "is_autoware_control_enabled",
                "is_in_transition"
            ]

            if not all(hasattr(state, x) for x in required):
                issues.append("UNKNOWN_STATE_SCHEMA:" + topic)
                continue

            if state.mode != 1:
                issues.append("NOT_STOP_MODE:" + topic)

            if state.is_autoware_control_enabled:
                issues.append("CONTROL_ENABLED:" + topic)

            if state.is_in_transition:
                issues.append("TRANSITION:" + topic)

        if not samples[pause].data:
            issues.append("NOT_PAUSED")

        return issues

    deadline = time.monotonic() + 12
    next_print = 0.0

    while True:

        spin(0.1)

        issues = blockers()

        if not issues:

            print("SYSTEM MODE: STOP")
            print("GATE MODE: STOP")
            print("AUTOWARE CONTROL: OFF")
            print("MAINTENANCE HOLD: TRUE")
            print("SAFE STOP: PASS")

            return

        now = time.monotonic()

        if now >= next_print:

            print("STOP BLOCKERS:", issues)
            next_print = now + 2

        if now >= deadline:

            raise RuntimeError(
                "SAFE STOP FAILED: " + str(issues)
            )


def components(manager):

    result=call(
        ListNodes,
        manager+"/_container/list_nodes",
        ListNodes.Request()
    )

    return dict(zip(
        result.full_node_names,
        result.unique_ids
    ))

def capture_parameters(node):

    req=ListParameters.Request()
    req.depth=0

    names=call(
        ListParameters,
        node+"/list_parameters",
        req
    ).result.names

    assert names,node

    req=GetParameters.Request()
    req.names=list(names)

    result=call(
        GetParameters,
        node+"/get_parameters",
        req
    )

    parameters=[
        ParameterMsg(name=name,value=value)
        for name,value in zip(names,result.values)
        if value.type!=0
    ]

    filename=LOGS/(
        node.strip("/").replace("/","__")
        +"_recovery_params.json"
    )

    filename.write_text(json.dumps([
        message_to_ordereddict(p)
        for p in parameters
    ],indent=2,default=str))

    print("PARAMETERS SAVED:",filename)
    print("PARAMETER COUNT:",len(parameters))

    return parameters

def start_manager(manager):

    name=manager.strip("/")

    assert not any(
        node==name and ns=="/"
        for node,ns in n.get_node_names_and_namespaces()
    ),("MANAGER ALREADY EXISTS",manager)

    executable=Path(
        get_package_prefix("rclcpp_components")
    )/"lib/rclcpp_components/component_container_mt"

    assert executable.is_file()

    log=LOGS/(name+".log")

    with log.open("a") as f:
        proc=subprocess.Popen(
            [
                str(executable),
                "--ros-args",
                "-r","__node:="+name
            ],
            stdout=f,
            stderr=subprocess.STDOUT,
            stdin=subprocess.DEVNULL,
            start_new_session=True
        )

    client=n.create_client(
        ListNodes,
        manager+"/_container/list_nodes"
    )

    ready=client.wait_for_service(timeout_sec=15)
    n.destroy_client(client)

    assert ready,manager
    assert proc.poll() is None

    print("MANAGER STARTED:",manager,proc.pid)

    return proc

def load(target,manager,intra_process=False):

    namespace,name=target["node"].rsplit("/",1)

    request=LoadNode.Request()

    request.package_name=target["package"]
    request.plugin_name=target["plugin"]
    request.node_name=name
    request.node_namespace=namespace
    request.remap_rules=target["remaps"]
    request.parameters=target["parameters"]

    request.extra_arguments=[
        Parameter(
            "use_intra_process_comms",
            value=intra_process
        ).to_parameter_msg()
    ]

    return call(
        LoadNode,
        manager+"/_container/load_node",
        request,
        timeout=30
    )

def node_count(name):

    return sum(
        ns.rstrip("/")+"/"+node==name
        for node,ns in n.get_node_names_and_namespaces()
    )

def restore_component(target):

    safe_stop()

    node=target["node"]
    manager=target["manager"]

    assert node_count(node)==1

    active=components(ROOT)
    assert node in active

    proc=start_manager(manager)

    request=UnloadNode.Request()
    request.unique_id=active[node]

    result=call(
        UnloadNode,
        ROOT+"/_container/unload_node",
        request
    )

    assert result.success,result.error_message

    print("UNLOADED:",node)

    assert wait_for(
        lambda:node_count(node)==0,10
    )

    try:
        result=load(target,manager,False)

        assert result.success,result.error_message

        assert wait_for(
            lambda:node_count(node)==1,10
        )

    except Exception as exc:

        print("NEW LOAD FAILED:",repr(exc))

        spin(2)

        # 중복 로딩 방지를 위해 두 컨테이너 확인 후 복원
        try:
            old=components(ROOT)
            new=components(manager)

            if (
                node not in old
                and node not in new
                and node_count(node)==0
            ):
                rollback=load(target,ROOT,True)

                print(
                    "ROLLBACK:",
                    rollback.success,
                    rollback.error_message
                )
            else:
                print("ROLLBACK SKIPPED: CHECK COMPONENT STATE")

        except Exception as rollback_error:
            print("ROLLBACK ERROR:",rollback_error)

        raise

    print("COMPONENT RESTORED:",result.full_node_name)

def wait_data(topic,seconds=15):

    if not wait_for(
        lambda:subscribe(topic,raw=True),8
    ):
        print("NO PUBLISHER:",topic)
        return False

    before=counts[topic]

    ok=wait_for(
        lambda:counts[topic]-before>=3,
        seconds
    )

    print("LIVE DATA:",topic,ok)

    return ok

try:
    spin(2)

    print("===== RECOVERY PREFLIGHT =====")

    safe_stop()

    active=components(ROOT)

    for target in targets:

        assert target["node"] in active

        resource,_=get_resource(
            "rclcpp_components",
            target["package"]
        )

        assert target["plugin"] in resource

        target["parameters"]=capture_parameters(
            target["node"]
        )

        print("READY:",target["node"])

    print("\n===== RESTORE CROPBOX =====")

    restore_component(targets[0])

    assert wait_data(CROP),(
        "CROPBOX OUTPUT STILL MISSING"
    )

    assert wait_data(GROUND),(
        "GROUND FILTER OUTPUT MISSING"
    )

    print("\n===== RESTORE OCCUPANCY =====")

    restore_component(targets[1])

    wait_data(GRID)
    wait_data(OBSTACLE)

    print("\n===== FINAL DATA FLOW =====")

    topics=[
        RAW,
        CROP,
        GROUND,
        GRID,
        OBSTACLE,
        "/planning/trajectory",
        "/control/trajectory_follower/control_cmd",
        "/control/command/control_cmd"
    ]

    for topic in topics:
        subscribe(topic,raw=True)

    availability="/system/operation_mode/availability"

    subscribe(availability)

    counts.clear()

    start=time.monotonic()
    spin(6)
    duration=time.monotonic()-start

    for topic in topics:
        print(
            f"{counts[topic]/duration:6.1f} Hz",
            topic
        )

    nodes=Counter(
        ns.rstrip("/")+"/"+name
        for name,ns in n.get_node_names_and_namespaces()
    )

    print("DUPLICATES:",{
        k:v for k,v in nodes.items() if v>1
    })

    print(
        "AUTONOMOUS AVAILABLE:",
        getattr(
            samples.get(availability),
            "autonomous",None
        )
    )

    safe_stop()

    print("MAINTENANCE HOLD: TRUE")
    print("DRIVING AUTHORIZED: NO")
    print("MORAI UNCHANGED")
    print("RVIZ UNCHANGED")
    print("===== DONE =====")

finally:
    n.destroy_node()
    rclpy.shutdown()
