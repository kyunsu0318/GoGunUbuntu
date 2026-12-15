import math
import time
import json
import subprocess
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile

from rosidl_runtime_py.utilities import (
    get_message, get_service
)

from rcl_interfaces.srv import (
    GetParameters, SetParameters
)

from rcl_interfaces.msg import (
    Parameter, ParameterValue
)

NODE = "/morai_vehicle_interface_v5"

BASE = Path.home()/"morai_ws/tools/kcity_city"

TOPICS = {
    "velocity":"/vehicle/status/velocity_status",
    "odom":"/localization/kinematic_state",
    "ctrl":"/ctrl_cmd",
    "pause":"/control/vehicle_cmd_gate/is_paused",
    "op":"/system/operation_mode/state",
    "gate":"/control/vehicle_cmd_gate/operation_mode",
    "mrm":"/system/fail_safe/mrm_state",
    "emergency":"/control/command/emergency_cmd",
    "holding":"/system/emergency_holding"
}

TOPICS.update({
    "gated":"/control/command/control_cmd",
    "ego":"/ego_vehicle_status",
    "plan":"/planning/trajectory",
    "limit":"/planning/scenario_planning/current_max_velocity",
    "route":"/planning/mission_planning/route"
})

TOPICS.update({
    "availability":
        "/system/operation_mode/availability",
    "transition_debug":
        "/control/autoware_operation_mode_transition_manager/debug_info",
    "api_mode":
        "/api/operation_mode/state"
})

PAUSE_SERVICE = "/control/vehicle_cmd_gate/set_pause"

rclpy.init()
n = Node("city30_first_motion_test")

samples = {}
received = {}
subs = []

armed = False
watchdog = None
peak_speed = 0.0
travel = 0.0
stop_reason = "NOT_STARTED"

def spin(seconds):
    end = time.monotonic()+seconds
    while time.monotonic()<end:
        rclpy.spin_once(n,timeout_sec=0.05)

def wait_for(condition,seconds):
    end = time.monotonic()+seconds
    while time.monotonic()<end:
        spin(0.1)
        if condition():
            return True
    return False

def call(cls,name,req,timeout=8,check_status=True):
    client = n.create_client(cls,name)

    try:
        assert client.wait_for_service(
            timeout_sec=3
        ),name

        future = client.call_async(req)

        assert wait_for(
            future.done,timeout
        ),("SERVICE TIMEOUT",name)

        result = future.result()

        print("SERVICE:",name,result)

        if check_status and hasattr(result,"status"):
            if hasattr(result.status,"success"):
                assert result.status.success,name

        if check_status and hasattr(result,"success"):
            assert result.success,name

        return result

    finally:
        n.destroy_client(client)

def service(name,values=None):
    types = dict(n.get_service_names_and_types())

    cls = get_service(types[name][0])
    req = cls.Request()

    for key,value in (values or {}).items():
        setattr(req,key,value)

    return call(cls,name,req)

def set_hold(value):
    req = SetParameters.Request()

    req.parameters = [
        Parameter(
            name="maintenance_hold",
            value=ParameterValue(
                type=1,
                bool_value=value
            )
        )
    ]

    result = call(
        SetParameters,
        NODE+"/set_parameters",
        req
    )

    assert result.results[0].successful

def get_hold():
    req = GetParameters.Request()
    req.names = ["maintenance_hold"]

    return call(
        GetParameters,
        NODE+"/get_parameters",
        req
    ).values[0].bool_value

def set_pause(value):
    types = dict(n.get_service_names_and_types())
    cls = get_service(types[PAUSE_SERVICE][0])
    req = cls.Request()

    fields = req.get_fields_and_field_types()

    key = next(
        x for x in ["pause","data"]
        if x in fields
    )

    setattr(req,key,value)

    return call(cls,PAUSE_SERVICE,req)

def fresh(key,limit=0.5):
    return (
        key in received
        and time.monotonic()-received[key]<limit
    )

def speed():
    return abs(
        float(samples["velocity"].longitudinal_velocity)
    )*3.6


def safety_failures():

    failures = []

    for key in [
        "velocity","odom","ctrl",
        "gate","mrm","emergency","holding"
    ]:

        if key not in received:
            failures.append("MISSING_"+key.upper())

        elif not fresh(key):
            failures.append("STALE_"+key.upper())

    if "mrm" in samples:

        mrm = samples["mrm"]

        if mrm.state != mrm.NORMAL:
            failures.append(
                "MRM_STATE_"+str(mrm.state)
            )

        if mrm.behavior != mrm.NONE:
            failures.append(
                "MRM_BEHAVIOR_"+str(mrm.behavior)
            )

    if (
        "emergency" in samples
        and samples["emergency"].emergency
    ):
        failures.append("EMERGENCY_ACTIVE")

    if (
        "holding" in samples
        and samples["holding"].is_holding
    ):
        failures.append("EMERGENCY_HOLD_ACTIVE")

    return failures

last_safety_fault = None
safety_fault_history = []

def safety_ok():

    global last_safety_fault

    failures = safety_failures()

    if failures != last_safety_fault:

        print("SAFETY FAILURES:",failures)

        if failures:

            now = time.monotonic()

            print("MESSAGE AGE SEC:",{
                key:round(now-stamp,3)
                for key,stamp in received.items()
            })

            for key in [
                "mrm","emergency","holding",
                "gate","op","pause"
            ]:
                print(key.upper(),samples.get(key))

        if failures:
            safety_fault_history.append({
                "time":time.monotonic(),
                "failures":failures.copy()
            })

        last_safety_fault = failures

    return not failures


def ego_speed():
    v = samples["ego"].velocity
    return math.sqrt(
        v.x**2+v.y**2+v.z**2
    )*3.6

def stopped():
    return (
        fresh("velocity")
        and speed()<0.18
        and fresh("ego")
        and ego_speed()<0.18
        and fresh("ctrl")
        and samples["ctrl"].brake>=0.99
    )

def autonomous_ready():
    return (
        "op" in samples
        and fresh("gate")
        and all(
            samples[k].mode==2
            and samples[k].is_autoware_control_enabled
            and not samples[k].is_in_transition
            for k in ["op","gate"]
        )
    )


trace = []
previous_position = None

def diagnostic():

    global previous_position

    now = time.monotonic()

    p = samples["odom"].pose.pose.position
    x,y = float(p.x),float(p.y)

    odom_speed = None

    if previous_position is not None:

        t,px,py = previous_position

        if now-t>0:
            odom_speed = (
                math.hypot(x-px,y-py)
                /(now-t)*3.6
            )

    previous_position = (now,x,y)

    ego = samples["ego"].velocity
    gated = samples["gated"].longitudinal
    ctrl = samples["ctrl"]

    points = samples["plan"].points

    nearest = min(
        range(len(points)),
        key=lambda i:math.hypot(
            points[i].pose.position.x-x,
            points[i].pose.position.y-y
        )
    )

    ahead = nearest
    distance = 0.0

    while ahead+1<len(points) and distance<5.0:

        a = points[ahead].pose.position
        b = points[ahead+1].pose.position

        distance += math.hypot(
            b.x-a.x,b.y-a.y
        )

        ahead += 1

    row = {
        "reported_kmh":round(speed(),3),
        "localization_twist_kmh":round(
            samples["odom"].twist.twist.linear.x*3.6,3
        ),
        "ego_kmh":round(
            math.sqrt(
                ego.x**2+ego.y**2+ego.z**2
            )*3.6,3
        ),
        "odom_kmh":(
            round(odom_speed,3)
            if odom_speed is not None
            else None
        ),
        "plan_near_kmh":round(
            points[nearest].longitudinal_velocity_mps
            *3.6,3
        ),
        "plan_ahead_kmh":round(
            points[ahead].longitudinal_velocity_mps
            *3.6,3
        ),
        "control_target_kmh":round(
            gated.velocity*3.6,3
        ),
        "control_accel":round(
            gated.acceleration,3
        ),
        "morai_cmd_type":int(ctrl.longl_cmd_type),
        "morai_velocity_raw":round(
            ctrl.velocity,3
        ),
        "morai_accel":round(ctrl.accel,3),
        "morai_brake":round(ctrl.brake,3)
    }

    trace.append(row)

    print("DIAG:",json.dumps(row))

def diagnostic_ready():

    if not all(
        fresh(k,1.0)
        for k in ["gated","ego","plan"]
    ):
        return False

    if not all(
        k in samples
        for k in ["limit","route"]
    ):
        return False

    return (
        len(samples["plan"].points)>5
        and 0<=samples["limit"].max_velocity<=8.35
        and [
            int(s.preferred_primitive.id)
            for s in samples["route"].segments
        ]==expected_route
    )

expected_route = json.loads(
    (
        BASE/
        "city30_final_review_1797142625121323453/"
        "city30_release_1797146685363937348.json"
    ).read_text()
)["main_route_ids"]


mode_attempts = []
diagnostic_faults = {}

def on_diagnostics(msg):

    now = time.monotonic()

    for status in msg.status:

        raw = status.level

        level = (
            int.from_bytes(raw,"little")
            if isinstance(raw,(bytes,bytearray))
            else int(raw)
        )

        if level==0:
            diagnostic_faults.pop(status.name,None)
        else:
            diagnostic_faults[status.name] = {
                "level":level,
                "message":status.message,
                "received":now
            }

def recent_faults():

    now = time.monotonic()

    return {
        key:value
        for key,value in diagnostic_faults.items()
        if now-value["received"]<5.0
    }

def setup_diagnostics():

    from diagnostic_msgs.msg import DiagnosticArray
    from rclpy.qos import (
        ReliabilityPolicy,DurabilityPolicy
    )

    subs.append(n.create_subscription(
        DiagnosticArray,
        "/diagnostics",
        on_diagnostics,
        QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE
        )
    ))

def readiness_blockers():

    failures = safety_failures()

    for key in [
        "availability","transition_debug","gate"
    ]:
        if not fresh(key,1.0):
            failures.append("NOT_FRESH_"+key)

    if not diagnostic_ready():
        failures.append("PLANNING_NOT_READY")

    if not stopped():
        failures.append("VEHICLE_NOT_STOPPED")

    if (
        "pause" not in samples
        or not samples["pause"].data
    ):
        failures.append("GATE_NOT_PAUSED")

    for key in ["op","gate","api_mode"]:

        msg = samples.get(key)

        if msg is None:
            failures.append("MISSING_"+key)
            continue

        if not msg.is_autonomous_mode_available:
            failures.append("UNAVAILABLE_"+key)

        if msg.is_in_transition:
            failures.append("TRANSITION_"+key)

        if msg.is_autoware_control_enabled:
            failures.append("CONTROL_ENABLED_"+key)

        if msg.mode!=1:
            failures.append("NOT_STOP_"+key)

    availability = samples.get("availability")

    if (
        availability is None
        or not availability.autonomous
    ):
        failures.append("DIAGNOSTIC_GRAPH_BLOCKED")

    debug = samples.get("transition_debug")

    if debug is None or not debug.is_all_ok:
        failures.append("TRANSITION_MANAGER_BLOCKED")

    return failures

def wait_stable_ready(timeout=15):

    deadline = time.monotonic()+timeout
    ready_since = None
    previous = None

    while time.monotonic()<deadline:

        spin(0.1)

        failures = readiness_blockers()

        if failures!=previous:
            print("DEMO BLOCKERS:",failures)
            previous = failures

        if failures:
            ready_since = None
        else:
            now = time.monotonic()

            if ready_since is None:
                ready_since = now

            if now-ready_since>=1.5:
                print("STABLE READINESS: PASS")
                return True

    print("RECENT DIAGNOSTICS:",recent_faults())
    return False

def selected_autonomous():

    return (
        fresh("gate")
        and all(
            k in samples
            and samples[k].mode==2
            and not samples[k].is_in_transition
            and not samples[k].is_autoware_control_enabled
            for k in ["op","gate","api_mode"]
        )
    )

def select_autonomous_safely():

    name = "/api/operation_mode/change_to_autonomous"

    types = dict(n.get_service_names_and_types())
    cls = get_service(types[name][0])

    for attempt in range(1,4):

        assert get_hold()
        assert wait_stable_ready(), (
            "DEMO READINESS TIMEOUT"
        )

        print("AUTONOMOUS ATTEMPT:",attempt)

        response = call(
            cls,name,cls.Request(),
            check_status=False
        )

        status = response.status

        mode_attempts.append({
            "attempt":attempt,
            "success":bool(status.success),
            "code":int(status.code),
            "message":status.message,
            "diagnostics":recent_faults()
        })

        if status.success:

            assert wait_for(
                selected_autonomous,10
            ),"MODE TRANSITION NOT CONFIRMED"

            print("AUTONOMOUS SELECTION: CONFIRMED")
            return

        print("MODE REJECTED:",status.message)
        print("RECENT DIAGNOSTICS:",recent_faults())

        if not (
            status.code==1
            and "not available" in status.message.lower()
        ):
            raise RuntimeError(status.message)

        # 실제 비상 조건 상실에는 재시도 금지
        assert safety_ok()
        assert get_hold()
        assert stopped()

        if attempt<3:
            spin(1.0)

    raise RuntimeError(
        "AUTONOMOUS NOT AVAILABLE AFTER 3 ATTEMPTS"
    )


enable_attempts = []
system_events = []

def on_system_log(msg):

    name = msg.name.lower()

    if not any(
        key in name for key in [
            "operation_mode",
            "vehicle_cmd_gate",
            "vehicle_interface",
            "mrm_handler",
            "service_log_checker"
        ]
    ):
        return

    system_events.append({
        "time":time.monotonic(),
        "node":msg.name,
        "message":msg.msg
    })

    if len(system_events)>100:
        del system_events[:-100]

def enable_blockers():

    failures = safety_failures()

    if not diagnostic_ready():
        failures.append("PLANNING_NOT_READY")

    if not stopped():
        failures.append("VEHICLE_NOT_STOPPED")

    if not samples["pause"].data:
        failures.append("GATE_NOT_PAUSED")

    if not selected_autonomous():
        failures.append("MODE_NOT_STABLE")

    for key in [
        "availability","transition_debug","gate"
    ]:
        if not fresh(key,1.0):
            failures.append("STALE_"+key)

    availability = samples.get("availability")
    debug = samples.get("transition_debug")

    if availability is None or not availability.autonomous:
        failures.append("DIAGNOSTIC_GRAPH_BLOCKED")

    if debug is None or not debug.is_all_ok:
        failures.append("TRANSITION_MANAGER_BLOCKED")

    for key in ["op","gate","api_mode"]:

        msg = samples.get(key)

        if msg is None or not msg.is_autonomous_mode_available:
            failures.append("AUTONOMOUS_UNAVAILABLE_"+key)

    return failures

def enable_snapshot():

    return {
        "blockers":enable_blockers(),
        "availability":str(samples.get("availability")),
        "transition_debug":str(samples.get("transition_debug")),
        "operation":str(samples.get("op")),
        "gate":str(samples.get("gate")),
        "api_mode":str(samples.get("api_mode")),
        "diagnostics":recent_faults(),
        "system_events":system_events[-20:]
    }

def wait_enable_ready(timeout=6):

    deadline = time.monotonic()+timeout
    stable_since = None
    previous = None

    while time.monotonic()<deadline:

        spin(0.1)

        assert not safety_failures(), (
            "SAFETY CONDITION LOST"
        )

        failures = enable_blockers()

        if failures!=previous:
            print("ENABLE BLOCKERS:",failures)
            previous=failures

        if failures:
            stable_since=None
        else:
            now=time.monotonic()

            if stable_since is None:
                stable_since=now

            if now-stable_since>=1.5:
                return True

    print("ENABLE SNAPSHOT:",json.dumps(enable_snapshot()))
    return False

def enable_control_safely():

    name="/api/operation_mode/enable_autoware_control"

    types=dict(n.get_service_names_and_types())
    cls=get_service(types[name][0])

    for attempt in range(1,3):

        assert get_hold()
        assert wait_enable_ready(), (
            "ENABLE READINESS TIMEOUT"
        )

        print("ENABLE CONTROL ATTEMPT:",attempt)

        set_hold(False)

        assert not get_hold()
        assert not enable_blockers(), (
            "ENABLE CONDITIONS CHANGED"
        )

        response=call(
            cls,name,cls.Request(),
            timeout=5,
            check_status=False
        )

        status=response.status

        if status.success:

            enable_attempts.append({
                "attempt":attempt,
                "success":True,
                "code":int(status.code),
                "message":status.message
            })

            assert wait_for(
                autonomous_ready,10
            ),"CONTROL TRANSITION NOT CONFIRMED"

            assert samples["pause"].data
            assert stopped()
            assert safety_ok()

            print("AUTOWARE CONTROL ENABLED: CONFIRMED")
            return

        # 거부되면 즉시 제동 잠금 복원
        set_hold(True)

        snapshot=enable_snapshot()

        enable_attempts.append({
            "attempt":attempt,
            "success":False,
            "code":int(status.code),
            "message":status.message,
            "snapshot":snapshot
        })

        print("ENABLE REJECTED:",status.message)
        print("ENABLE SNAPSHOT:",json.dumps(snapshot))

        assert get_hold()
        assert stopped()
        assert safety_ok()
        assert samples["pause"].data

        # 승인 여부가 불명확하거나 실제 전환 중이면
        # 재시도하지 않고 기존 종료 절차로 복귀
        assert selected_autonomous()

        if not (
            status.code==1
            and "blocked by the system"
                in status.message.lower()
        ):
            raise RuntimeError(status.message)

        if attempt<2:
            spin(1.0)

    raise RuntimeError(
        "CONTROL ENABLE BLOCKED AFTER 2 ATTEMPTS"
    )

try:
    spin(2)

    types = dict(n.get_topic_names_and_types())

    for key,topic in TOPICS.items():

        pubs = n.get_publishers_info_by_topic(topic)

        assert len(pubs)==1,(topic,len(pubs))

        q = pubs[0].qos_profile

        def callback(msg,k=key):
            samples[k]=msg
            received[k]=time.monotonic()

        subs.append(n.create_subscription(
            get_message(types[topic][0]),
            topic,
            callback,
            QoSProfile(
                depth=10,
                reliability=q.reliability,
                durability=q.durability
            )
        ))

    assert wait_for(
        lambda: safety_ok()
        and stopped()
        and "pause" in samples
        and "op" in samples,
        8
    )

    assert get_hold()
    assert samples["pause"].data
    print("CURRENT OPERATION:", samples["op"])
    print("CURRENT GATE:", samples["gate"])

    assert get_hold()
    assert samples["pause"].data

    if (
        samples["op"].is_autoware_control_enabled
        or samples["gate"].is_autoware_control_enabled
    ):
        service(
            "/api/operation_mode/disable_autoware_control"
        )

        assert wait_for(
            lambda: fresh("gate")
            and not samples["op"].is_autoware_control_enabled
            and not samples["gate"].is_autoware_control_enabled,
            12
        )

    if (
        samples["op"].mode != 1
        or samples["gate"].mode != 1
    ):
        service(
            "/api/operation_mode/change_to_stop"
        )

    assert wait_for(
        lambda: fresh("gate")
        and all(
            samples[k].mode == 1
            and not samples[k].is_autoware_control_enabled
            and not samples[k].is_in_transition
            for k in ["op","gate"]
        ),
        15
    ), "STOP MODE RESTORE FAILED"

    assert get_hold()
    assert stopped()
    assert safety_ok()
    assert samples["pause"].data

    print("STOP MODE RESTORE: PASS")

    setup_diagnostics()

    from rcl_interfaces.msg import Log
    from rclpy.qos import (
        ReliabilityPolicy,DurabilityPolicy
    )

    subs.append(n.create_subscription(
        Log,
        "/rosout",
        on_system_log,
        QoSProfile(
            depth=50,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE
        )
    ))

    assert wait_for(diagnostic_ready,8)
    print("PRE-DRIVE SAFETY: PASS")
    print("DIAGNOSTIC INPUTS: PASS")
    diagnostic()

    armed = True

    select_autonomous_safely()

    assert get_hold()
    assert stopped()
    assert safety_ok()
    assert samples["pause"].data
    assert selected_autonomous()

    # 별도의 시간 제한 보호.
    # 시험 프로그램이 비정상 종료돼도 잠금 복원을 시도한다.
    watchdog = subprocess.Popen(
        [
            "bash","-c",
            "sleep 45; "
            "timeout 10s ros2 param set "
            + NODE
            + " maintenance_hold true"
        ],
        start_new_session=True
    )

    print("TIME-LIMIT WATCHDOG: STARTED")

    enable_control_safely()

    assert wait_for(autonomous_ready,12)

    assert samples["pause"].data
    assert stopped()
    assert safety_ok()

    print("AUTONOMOUS APPROVAL: PASS")
    print("STATIONARY ARMING: PASS")

    p = samples["odom"].pose.pose.position
    x0,y0 = float(p.x),float(p.y)

    print("\n===== FIRST MOTION =====")

    from autoware_adapi_v1_msgs.msg import MotionState
    from autoware_adapi_v1_msgs.srv import AcceptStart
    from rclpy.node import Node as MotionRosNode
    from rclpy.qos import QoSProfile as MotionQoS

    motion_nodes = [
        value for value in list(globals().values())
        if isinstance(value, MotionRosNode)
    ]

    motion_nodes = list({
        id(value): value
        for value in motion_nodes
    }.values())

    assert len(motion_nodes) == 1

    motion_node = motion_nodes[0]

    motion_topic = "/api/motion/state"

    motion_publishers = (
        motion_node.get_publishers_info_by_topic(
            motion_topic
        )
    )

    assert len(motion_publishers) == 1, (
        "MOTION STATE PUBLISHER INVALID"
    )

    motion_qos = motion_publishers[0].qos_profile

    motion_data = {}

    def motion_callback(msg):
        motion_data["message"] = msg
        motion_data["received"] = time.monotonic()

    motion_subscription = motion_node.create_subscription(
        MotionState,
        motion_topic,
        motion_callback,
        MotionQoS(
            depth=5,
            reliability=motion_qos.reliability,
            durability=motion_qos.durability
        )
    )

    motion_client = motion_node.create_client(
        AcceptStart,
        "/api/motion/accept_start"
    )

    motion_future = None
    motion_accepted = False
    last_motion_state = None

    begin = time.monotonic()

    pause_request_time = begin

    print("WAITING FOR OFFICIAL MOTION START REQUEST")

    pause_deadline = begin + 4.0

    while time.monotonic()<pause_deadline:

        spin(0.05)

        if not safety_ok():
            stop_reason = "SAFETY CONDITION LOST"
            raise RuntimeError(
                str(safety_failures())
            )
        assert autonomous_ready(), "AUTONOMOUS MODE LOST"

        v = max(speed(),ego_speed())

        p = samples["odom"].pose.pose.position

        travel = math.hypot(
            float(p.x)-x0,
            float(p.y)-y0
        )

        peak_speed = max(peak_speed,v)

        if (
            not math.isfinite(v)
            or v>=12.0
            or travel>=6.0
            or time.monotonic()-begin>=8.0
        ):
            stop_reason = "PAUSE TRANSITION TEST LIMIT"
            raise RuntimeError(stop_reason)
        assert diagnostic_ready(), "DIAGNOSTIC INPUT LOST"

        motion_msg = motion_data.get("message")

        if motion_msg is not None:

            current_motion_state = int(motion_msg.state)

            if current_motion_state != last_motion_state:

                print(
                    "MOTION STATE:",
                    current_motion_state
                )

                last_motion_state = current_motion_state

            if (
                motion_future is None
                and current_motion_state == MotionState.STARTING
                and motion_data["received"] >= begin
            ):

                assert samples["pause"].data
                assert stopped()
                assert safety_ok()
                assert autonomous_ready()
                assert diagnostic_ready()

                if motion_client.service_is_ready():

                    print("STARTING CONFIRMED")
                    print("REQUESTING OFFICIAL ACCEPT_START")

                    pause_request_time = time.monotonic()

                    motion_future = motion_client.call_async(
                        AcceptStart.Request()
                    )

        if (
            motion_future is not None
            and motion_future.done()
            and not motion_accepted
        ):

            response = motion_future.result()

            assert response is not None

            print("ACCEPT START RESPONSE:",response)

            if not response.status.success:

                stop_reason = "MOTION START REJECTED"
                raise RuntimeError(stop_reason)

            motion_accepted = True

            print("OFFICIAL START APPROVAL: PASS")

        if samples["pause"].data is False:

            if motion_future is None:

                stop_reason = "UNEXPECTED PAUSE RELEASE"
                raise RuntimeError(stop_reason)

            if (
                motion_accepted
                and received.get("pause",0)>=pause_request_time
            ):
                break

    else:
        print("CURRENT PAUSE:",samples.get("pause"))
        print("CURRENT OPERATION:",samples.get("op"))
        print("CURRENT GATE:",samples.get("gate"))

        print("LAST MOTION STATE:",last_motion_state)
        print("MOTION APPROVED:",motion_accepted)
        print("START REQUEST SENT:",motion_future is not None)

        if motion_future is None:
            stop_reason = "STARTING STATE NOT REACHED OR SERVICE NOT READY"
        elif not motion_accepted:
            stop_reason = "START APPROVAL NOT CONFIRMED"
        else:
            stop_reason = "PAUSE RELEASE NOT CONFIRMED AFTER APPROVAL"
        raise RuntimeError(stop_reason)

    print("NEW GATE STATE: UNPAUSED")
    print("PAUSE RELEASE CONFIRMED: PASS")
    last_log = 0.0

    while time.monotonic()-begin<8.0:

        spin(0.05)

        if not safety_ok() or not diagnostic_ready():
            stop_reason="SAFETY CONDITION LOST"
            break

        if not autonomous_ready():
            stop_reason="AUTONOMOUS MODE LOST"
            break

        if samples["pause"].data:
            stop_reason="GATE PAUSED"
            break

        v = max(speed(), ego_speed())

        if not math.isfinite(v):
            stop_reason = "INVALID SPEED FEEDBACK"
            break

        p = samples["odom"].pose.pose.position

        travel = math.hypot(
            float(p.x)-x0,
            float(p.y)-y0
        )

        peak_speed = max(peak_speed,v)

        now = time.monotonic()

        if now-last_log>=0.2:
            print(
                "SPEED KMH:",round(v,3),
                "| DISTANCE M:",round(travel,3)
            )
            diagnostic()
            last_log=now

        if v>=12.0:
            stop_reason="TEST SPEED REACHED"
            break

        if travel>=6.0:
            stop_reason="TEST DISTANCE REACHED"
            break

    else:
        stop_reason="TEST TIME LIMIT"

    print("STOP REASON:",stop_reason)

finally:

    if armed:

        print("\n===== RESTORE SAFE STOP =====")

        actions = [
            ("HOLD",lambda:set_hold(True)),
            ("PAUSE",lambda:set_pause(True)),
            (
                "DISABLE CONTROL",
                lambda:service(
                    "/api/operation_mode/"
                    "disable_autoware_control"
                )
            ),
            (
                "STOP MODE",
                lambda:service(
                    "/api/operation_mode/change_to_stop"
                )
            )
        ]

        for name,action in actions:
            try:
                action()

                if name=="DISABLE CONTROL":

                    disabled = wait_for(
                        lambda: (
                            fresh("gate")
                            and all(
                                not samples[k].is_autoware_control_enabled
                                and not samples[k].is_in_transition
                                for k in ["op","gate"]
                            )
                        ),
                        8
                    )

                    print(
                        "CONTROL DISABLED CONFIRMED:",
                        disabled
                    )
            except Exception as exc:
                print("STOP ACTION ERROR:",name,exc)

        stop_ok = wait_for(
            lambda: (
                stopped()
                and fresh("gate")
                and samples["pause"].data
                and all(
                    samples[k].mode==1
                    and not samples[k].is_autoware_control_enabled
                    and not samples[k].is_in_transition
                    for k in ["op","gate"]
                )
            ),
            12
        )

        print("PHYSICAL STOP:",stopped())
        print("SAFETY FAULT HISTORY:",safety_fault_history)
        print("FINAL OPERATION:",samples.get("op"))
        print("FINAL GATE:",samples.get("gate"))
        print("FINAL PAUSE:",samples.get("pause"))

        try:
            hold_ok = get_hold()
        except Exception:
            hold_ok = False

        if diagnostic_ready():
            diagnostic()

        print("PEAK SPEED KMH:",round(peak_speed,3))
        print("DISTANCE M:",round(travel,3))
        print("FINAL STOP:",stop_ok)
        print("MAINTENANCE HOLD:",hold_ok)

        passed = (
            peak_speed>=1.0
            and travel>=0.3
            and stop_ok
            and hold_ok
            and stop_reason in [
                "TEST SPEED REACHED",
                "TEST DISTANCE REACHED",
                "TEST TIME LIMIT"
            ]
        )

        report = BASE/(
            f"city30_first_motion_{time.time_ns()}.json"
        )

        report.write_text(json.dumps({
            "peak_speed_kmh":peak_speed,
            "observed_distance_m":travel,
            "stop_reason":stop_reason,
            "final_stop":stop_ok,
            "maintenance_hold":hold_ok,
            "first_motion_passed":passed,
            "full_loop_verified":False,
            "speed_diagnostic":trace,
            "safety_fault_history":safety_fault_history,
            "physical_stop":stopped(),
            "mode_attempts":mode_attempts,
            "enable_attempts":enable_attempts,
            "system_events":system_events,
            "diagnostic_faults":recent_faults()
        },indent=2))

        print(
            "FIRST MOTION TEST:",
            "PASS" if passed else "REVIEW REQUIRED"
        )

        print("REPORT:",report)

        if stop_ok and hold_ok and watchdog:
            watchdog.terminate()

        if not stop_ok or not hold_ok:
            print("STOP NOT CONFIRMED - USE SIMULATOR STOP")

    n.destroy_node()
    rclpy.shutdown()

print("===== DONE =====")
