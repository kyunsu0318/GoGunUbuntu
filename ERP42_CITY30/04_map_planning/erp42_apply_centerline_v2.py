import os
import math
import time
import signal
import hashlib
import subprocess
from pathlib import Path

import rclpy
from rclpy.parameter import Parameter
from rosidl_runtime_py.utilities import get_message, get_service
from rosidl_runtime_py.convert import message_to_yaml

from composition_interfaces.srv import (
    LoadNode, UnloadNode, ListNodes
)

BASE = Path.home() / (
    "autoware_data/maps/"
    "KCity_START_EXTEND_TEST_DIVIDED_20M"
)

OLD = str(BASE / "lanelet2_map_erp42_centerline_test.osm")
NEW = str(BASE / "lanelet2_map_erp42_centerline_v2_1797087111765655325.osm")

assert Path(OLD).is_file()
assert Path(NEW).is_file()

PACKAGE = "autoware_map_loader"
PLUGIN = "autoware::map_loader::Lanelet2MapLoaderNode"

LIVE = "/map/map_container"
TEST = "/erp42_map_candidate_container"

rclpy.init()
n = rclpy.create_node("erp42_map_switch")

data = {}
received = {}
subs = []
test_proc = None
old_removed = False

def spin(sec):
    end = time.monotonic()+sec
    while time.monotonic()<end:
        rclpy.spin_once(n,timeout_sec=0.05)

def wait_for(fn,sec,label):
    end = time.monotonic()+sec
    while time.monotonic()<end:
        rclpy.spin_once(n,timeout_sec=0.05)
        if fn():
            print(label,"PASS")
            return
    raise RuntimeError(label+" FAILED")

system_mode_stamps = set()

def cb(msg,key):
    if key=="system_mode":
        system_mode_stamps.add(
            (msg.stamp.sec,msg.stamp.nanosec)
        )

    data[key] = msg
    received[key] = time.monotonic()

def subscribe(topic,key,qos=None):

    types = dict(n.get_topic_names_and_types())
    eps = n.get_publishers_info_by_topic(topic)

    assert len(eps)==1,topic

    subs.append(n.create_subscription(
        get_message(types[topic][0]),
        topic,
        lambda m,k=key: cb(m,k),
        eps[0].qos_profile if qos is None else qos
    ))

def call(name,cls,req,sec=8):
    client = n.create_client(cls,name)
    assert client.wait_for_service(timeout_sec=4),name

    future = client.call_async(req)

    rclpy.spin_until_future_complete(
        n,future,timeout_sec=sec
    )

    assert future.done(),name+" TIMEOUT"

    result = future.result()

    n.destroy_client(client)

    return result

def components(container):

    r = call(
        container+"/_container/list_nodes",
        ListNodes,ListNodes.Request()
    )

    return dict(zip(r.full_node_names,r.unique_ids))

def load(container,path,name,namespace,out):

    req = LoadNode.Request()
    req.package_name = PACKAGE
    req.plugin_name = PLUGIN
    req.node_name = name
    req.node_namespace = namespace

    req.remap_rules = [
        "~/input/map_projector_info:="+projector,
        "~/output/lanelet2_map:="+out,
        "~/output/vector_map:="+out
    ]

    if out != map_topic:
        req.remap_rules.append(map_topic+":="+out)

    params = {
        "lanelet2_map_path":path,
        "allow_unsupported_version":True,
        "center_line_resolution":5.0,
        "use_waypoints":True,
        "use_sim_time":False
    }

    req.parameters = [
        Parameter(k,value=v).to_parameter_msg()
        for k,v in params.items()
    ]

    r = call(
        container+"/_container/load_node",
        LoadNode,req,12
    )

    print("LOAD:",r)

    assert r.success,r.error_message

    return r.unique_id

def unload(container,uid):

    req = UnloadNode.Request()
    req.unique_id = uid

    r = call(
        container+"/_container/unload_node",
        UnloadNode,req
    )

    assert r.success,r.error_message

    print("UNLOADED:",uid)

def stopped():

    def physical_stop():
        e = data["ego"]

        assert time.monotonic()-received["ego"]<0.5,             "STALE EGO"

        assert math.hypot(e.velocity.x,e.velocity.y)<0.05,             "VEHICLE MOVING"

        assert e.brake>=0.9, "BRAKE NOT APPLIED"

    def check_modes():
        for key in ["mode","system_mode"]:
            assert key in data,key+" NO DATA"
            m = data[key]

            assert m.mode==1,key+" NOT STOP"
            assert not m.is_in_transition,                 key+" IN TRANSITION"

    for topic in [
        "/api/operation_mode/state",
        "/system/operation_mode/state"
    ]:
        assert len(
            n.get_publishers_info_by_topic(topic)
        )==1,topic+" PUBLISHER ERROR"

    wait_for(
        lambda: "ego" in received
        and time.monotonic()-received["ego"]<0.5,
        3,"FRESH EGO DATA"
    )

    physical_stop()
    check_modes()

    name = "/api/operation_mode/change_to_stop"

    services = dict(n.get_service_names_and_types())
    cls = get_service(services[name][0])

    result = call(name,cls,cls.Request())

    print("ACTIVE STOP RESPONSE:",result.status)

    assert result.status.success
    assert result.status.code==60001,         "ALREADY STOPPED NOT CONFIRMED"

    spin(1)

    physical_stop()
    check_modes()

    print("ADAPI MODE:",data["mode"].mode)
    print("SYSTEM MODE:",data["system_mode"].mode)
    print("BRAKE:",data["ego"].brake)
    print("STOP AND BRAKE: PASS")

def fingerprint(msg):
    return hashlib.sha256(bytes(msg.data)).hexdigest()

try:
    spin(2)

    pubs = n.get_publisher_names_and_types_by_node(
        "lanelet2_map_loader","/map"
    )

    inputs = n.get_subscriber_names_and_types_by_node(
        "lanelet2_map_loader","/map"
    )

    map_topic, = [
        t for t,ts in pubs
        if any(x.endswith("/LaneletMapBin") for x in ts)
    ]

    projector, = [
        t for t,ts in inputs
        if any(x.endswith("/MapProjectorInfo") for x in ts)
    ]

    print("MAP TOPIC:",map_topic)
    print("PROJECTOR TOPIC:",projector)

    subscribe("/ego_vehicle_status","ego")
    subscribe("/api/operation_mode/state","mode")

    subscribe(
        "/system/operation_mode/state",
        "system_mode"
    )
    subscribe("/api/routing/state","state")
    subscribe("/planning/mission_planning/route","route")
    subscribe(map_topic,"old_map")

    wait_for(
        lambda: all(k in data for k in [
            "ego","mode","state","route","old_map"
        ]),
        5,"INITIAL DATA"
    )

    stopped()

    old_hash = fingerprint(data["old_map"])

    live_before = components(LIVE)

    assert live_before["/map/lanelet2_map_loader"]==5

    print("===== ISOLATED MAP VALIDATION =====")

    log = open("logs/erp42_map_candidate_v2.log","w")

    test_proc = subprocess.Popen([
        "ros2","run","rclcpp_components",
        "component_container",
        "--ros-args","-r",
        "__node:=erp42_map_candidate_container"
    ],stdout=log,stderr=subprocess.STDOUT,
      start_new_session=True)

    candidate = "/erp42/map_candidate"

    load(
        TEST,NEW,"candidate_loader",
        "/erp42_map_test",candidate
    )

    wait_for(
        lambda: len(
            n.get_publishers_info_by_topic(candidate)
        )==1,
        10,"CANDIDATE PUBLISHER"
    )

    subscribe(candidate,"candidate")

    wait_for(
        lambda: "candidate" in data,
        5,"CANDIDATE MAP DATA"
    )

    assert len(data["candidate"].data)>0
    assert fingerprint(data["candidate"])!=old_hash

    assert len(
        n.get_publishers_info_by_topic(map_topic)
    )==1

    print("CANDIDATE MAP LOAD: PASS")

    stopped()

    print("===== BACKUP AND CLEAR ROUTE =====")

    backup = Path("logs") / (
        "erp42_before_map_switch_"
        +str(int(time.time()))+".yaml"
    )

    backup.write_text(message_to_yaml(data["route"]))

    print("ROUTE BACKUP:",backup)

    services = dict(n.get_service_names_and_types())

    name = "/api/routing/clear_route"
    cls = get_service(services[name][0])

    result = call(name,cls,cls.Request())

    assert result.status.success,result.status

    wait_for(
        lambda: data["state"].state==1,
        5,"ROUTE UNSET"
    )

    stopped()

    print("===== SWITCH LIVE MAP =====")

    unload(LIVE,5)
    old_removed = True

    wait_for(
        lambda: len(
            n.get_publishers_info_by_topic(map_topic)
        )==0,
        5,"OLD MAP PUBLISHER REMOVED"
    )

    data.pop("old_map",None)

    uid = load(
        LIVE,NEW,"lanelet2_map_loader",
        "/map",map_topic
    )

    wait_for(
        lambda: "old_map" in data
        and fingerprint(data["old_map"])!=old_hash,
        10,"NEW LIVE MAP"
    )

    assert len(
        n.get_publishers_info_by_topic(map_topic)
    )==1

    live_after = components(LIVE)

    for name,old_uid in live_before.items():
        if name!="/map/lanelet2_map_loader":
            assert live_after.get(name)==old_uid,name

    stopped()

    print("NEW LOADER ID:",uid)
    print("NEW MAP FILE:",NEW)
    print("OTHER MAP COMPONENTS: PRESERVED")
    print("ROUTE STATE: UNSET")
    print("===== CORRECTED MAP APPLIED =====")

except Exception as exc:

    print("MAP SWITCH ERROR:",exc)

    if old_removed:
        print("===== RESTORE V1 MAP =====")

        current = components(LIVE)

        name = "/map/lanelet2_map_loader"

        if name in current:
            unload(LIVE,current[name])

        load(
            LIVE,OLD,"lanelet2_map_loader",
            "/map",map_topic
        )

        print("V1 LOADER RESTORED")
        print("KEEP VEHICLE STOPPED")

    raise

finally:

    if test_proc is not None:
        try:
            os.killpg(test_proc.pid,signal.SIGTERM)
            test_proc.wait(timeout=5)
        except ProcessLookupError:
            pass
        except subprocess.TimeoutExpired:
            os.killpg(test_proc.pid,signal.SIGKILL)
            test_proc.wait()

    n.destroy_node()

    if rclpy.ok():
        rclpy.shutdown()
