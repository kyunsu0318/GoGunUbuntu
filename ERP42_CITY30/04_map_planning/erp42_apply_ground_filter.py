import math
import time
import yaml
import rclpy

from pathlib import Path
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.utilities import get_message, get_service
from composition_interfaces.srv import (
    LoadNode, UnloadNode, ListNodes
)
from sensor_msgs.msg import PointCloud2

CONTAINER = "/pointcloud_container"
NAME = "/perception/obstacle_segmentation/common_ground_filter"

INPUT = "/perception/obstacle_segmentation/range_cropped/pointcloud"
OUTPUT = "/perception/obstacle_segmentation/single_frame/pointcloud"
FINAL = "/perception/obstacle_segmentation/pointcloud"

def read_params(path):
    d = yaml.safe_load(Path(path).read_text())
    return next(iter(d.values()))["ros__parameters"]

original = read_params(
    "logs/erp42_ground_filter_original.yaml"
)

corrected = read_params(
    "logs/erp42_ground_filter_corrected.yaml"
)

def flatten(d, prefix=""):
    result = {}

    for k,v in d.items():
        key = prefix+k

        if isinstance(v,dict):
            result.update(flatten(v,key+"."))
        else:
            result[key] = v

    return result

rclpy.init()
n = rclpy.create_node("erp42_ground_filter_switch")

data = {}
received = {}
subs = []
switch_started = False
old_id = None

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

def call(name,cls,req):
    client = n.create_client(cls,name)

    assert client.wait_for_service(timeout_sec=3),name

    future = client.call_async(req)

    rclpy.spin_until_future_complete(
        n,future,timeout_sec=10
    )

    assert future.done(),name+" TIMEOUT"

    result = future.result()
    n.destroy_client(client)

    return result

def components():
    r = call(
        CONTAINER+"/_container/list_nodes",
        ListNodes,ListNodes.Request()
    )

    return dict(zip(r.full_node_names,r.unique_ids))

def unload(uid):
    req = UnloadNode.Request()
    req.unique_id = uid

    r = call(
        CONTAINER+"/_container/unload_node",
        UnloadNode,req
    )

    assert r.success,r.error_message

    print("UNLOADED:",uid)

def load(params):
    req = LoadNode.Request()

    req.package_name = "autoware_ground_segmentation"
    req.plugin_name = (
        "autoware::ground_segmentation::"
        "ScanGroundFilterComponent"
    )

    req.node_name = "common_ground_filter"
    req.node_namespace = "/perception/obstacle_segmentation"

    req.remap_rules = [
        "input:="+INPUT,
        "~/input:="+INPUT,
        "output:="+OUTPUT,
        "~/output:="+OUTPUT
    ]

    req.parameters = [
        Parameter(k,value=v).to_parameter_msg()
        for k,v in flatten(params).items()
    ]

    r = call(
        CONTAINER+"/_container/load_node",
        LoadNode,req
    )

    print("LOAD:",r)
    assert r.success,r.error_message

    return r.unique_id

def cb(msg,key):
    data[key] = msg
    received[key] = time.monotonic()

def stopped():
    wait_for(
        lambda: "ego" in received
        and time.monotonic()-received["ego"]<0.5,
        3,"FRESH EGO"
    )

    name = "/api/operation_mode/change_to_stop"

    services = dict(n.get_service_names_and_types())
    cls = get_service(services[name][0])

    r = call(name,cls,cls.Request())

    print("STOP RESPONSE:",r.status)

    assert r.status.success
    assert r.status.code==60001

    spin(1)

    for key in ["mode","system_mode"]:
        assert data[key].mode==1
        assert not data[key].is_in_transition

    e = data["ego"]

    assert time.monotonic()-received["ego"]<0.5
    assert math.hypot(e.velocity.x,e.velocity.y)<0.05
    assert e.brake>=0.9

    print("STOP AND BRAKE: PASS")

try:
    spin(2)

    types = dict(n.get_topic_names_and_types())

    for key,topic in {
        "ego":"/ego_vehicle_status",
        "mode":"/api/operation_mode/state",
        "system_mode":"/system/operation_mode/state"
    }.items():

        eps = n.get_publishers_info_by_topic(topic)

        assert len(eps)==1,topic

        subs.append(n.create_subscription(
            get_message(types[topic][0]),
            topic,
            lambda m,k=key: cb(m,k),
            eps[0].qos_profile
        ))

    wait_for(
        lambda: all(
            k in data for k in
            ["ego","mode","system_mode"]
        ),
        5,"INITIAL DATA"
    )

    stopped()

    before = components()
    old_id = before[NAME]

    assert old_id==6, "UNEXPECTED ORIGINAL COMPONENT"

    eps = n.get_publishers_info_by_topic(OUTPUT)

    assert len(eps)==1
    assert eps[0].node_name=="common_ground_filter"

    old_qos = eps[0].qos_profile

    print("===== SWITCH GROUND FILTER =====")

    switch_started = True

    unload(old_id)

    wait_for(
        lambda: len(
            n.get_publishers_info_by_topic(OUTPUT)
        )==0,
        5,"OLD PUBLISHER REMOVED"
    )

    new_id = load(corrected)

    wait_for(
        lambda: len(
            n.get_publishers_info_by_topic(OUTPUT)
        )==1,
        5,"NEW FILTER PUBLISHER"
    )

    new_ep = n.get_publishers_info_by_topic(OUTPUT)[0]

    for key in ["reliability","durability","depth"]:
        assert getattr(new_ep.qos_profile,key)==getattr(
            old_qos,key
        ),"QOS MISMATCH: "+key

    print("OUTPUT QOS: PRESERVED")

    after = components()

    for key,uid in before.items():
        if key!=NAME:
            assert after.get(key)==uid,key

    print("OTHER COMPONENTS: PRESERVED")

    samples = {"ground":[], "final":[]}

    def cloud_cb(msg,key):
        samples[key].append((
            time.monotonic(),
            msg.width*msg.height,
            msg.header.frame_id
        ))

    for key,topic in [
        ("ground",OUTPUT),
        ("final",FINAL)
    ]:
        subs.append(n.create_subscription(
            PointCloud2,
            topic,
            lambda m,k=key: cloud_cb(m,k),
            qos_profile_sensor_data
        ))

    spin(5)

    for key,rows in samples.items():

        print("TOPIC:",key)
        print("SAMPLES:",len(rows))

        assert len(rows)>=10
        assert all(r[2]=="base_link" for r in rows)
        assert max(r[1] for r in rows)>0

        hz = (len(rows)-1)/(rows[-1][0]-rows[0][0])

        print("AVERAGE HZ:",round(hz,3))
        print("MAX POINTS:",max(r[1] for r in rows))

    stopped()

    print("NEW GROUND FILTER ID:",new_id)
    print("===== ERP42 GROUND FILTER APPLIED =====")

except Exception as exc:

    print("SWITCH ERROR:",repr(exc))

    if switch_started:
        print("===== RESTORE ORIGINAL FILTER =====")

        try:
            current = components()

            if NAME in current and current[NAME]==old_id:
                print("ORIGINAL COMPONENT STILL PRESENT")
            else:
                if NAME in current:
                    unload(current[NAME])

                restored_id = load(original)
                print("RESTORED ID:",restored_id)

            wait_for(
                lambda: len(
                    n.get_publishers_info_by_topic(OUTPUT)
                )==1,
                5,"RESTORED PUBLISHER"
            )

        except Exception as restore_error:
            print("RESTORE FAILED:",repr(restore_error))

    print("KEEP VEHICLE STOPPED")
    raise

finally:
    n.destroy_node()

    if rclpy.ok():
        rclpy.shutdown()
