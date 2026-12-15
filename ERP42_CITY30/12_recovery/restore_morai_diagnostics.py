import ast
import os
import signal
import shutil
import xml.etree.ElementTree as ET

from pathlib import Path

# 기존에 성공한 안전 정차 확인 함수 재사용
source = Path.home()/"morai_ws/tools/restore_obstacle_components.py"

tree = ast.parse(source.read_text())
assert isinstance(tree.body[-1], ast.Try)
tree.body = tree.body[:-1]

exec(compile(tree, str(source), "exec"), globals())

HOME = Path.home()

CONFIG = HOME/"morai_ws/config/diagnostics_morai"
GRAPH = CONFIG/"autoware-main.yaml"

LAUNCH = (
    HOME/"autoware/install/autoware_launch/share/"
    "autoware_launch/launch/"
    "city30_system_control.launch.xml"
)

ARG = "diagnostic_graph_aggregator_graph_path"

BACKUP = HOME/"city30_backups/backup_20261213_201434"

def cmdline(pid):
    try:
        return [
            os.fsdecode(x)
            for x in Path(f"/proc/{pid}/cmdline")
            .read_bytes().split(b"\0")
            if x
        ]
    except OSError:
        return []

def launch_processes():
    result = []

    for p in Path("/proc").iterdir():
        if not p.name.isdigit():
            continue

        args = cmdline(int(p.name))

        if "launch" in args and str(LAUNCH) in args:
            result.append((int(p.name), args))

    return result

try:
    spin(2)

    print("===== RESTORE PREFLIGHT =====")

    safe_stop()

    for name in [
        "autoware-main.yaml",
        "control.yaml",
        "localization.yaml"
    ]:
        assert (CONFIG/name).is_file(), name

    assert LAUNCH.is_file(), LAUNCH

    old = json.loads(
        (BACKUP/"snapshot/running_processes.json")
        .read_text()
    )

    saved = [
        p for p in old
        if p["pid"] == 541917
    ]

    assert len(saved) == 1

    assert "graph_file:="+str(GRAPH) in saved[0]["command"]

    print("ORIGINAL MORAI GRAPH: VERIFIED")
    print("GRAPH:", GRAPH)

    # 위치 초기화 및 TF, Pose 감시 유지 확인
    loc = (CONFIG/"localization.yaml").read_text()

    for required in [
        "/autoware/localization/state",
        "topic_state_monitor_transform_map_to_base_link",
        "topic_state_monitor_pose_twist_fusion_filter_pose"
    ]:
        assert required in loc, required

    print("LOCALIZATION MONITORS: PRESERVED")

    print("\n===== PERMANENT LAUNCH FIX =====")

    xml = ET.parse(LAUNCH)
    root = xml.getroot()

    matches = [
        element for element in root.findall("arg")
        if element.get("name") == ARG
    ]

    assert len(matches) == 1,(
        "GRAPH LAUNCH ARG NOT FOUND", ARG
    )

    active = launch_processes()

    assert len(active) == 1, active

    pid,args = active[0]

    assert "rviz:=false" in args
    assert "launch_perception:=false" in args
    assert "launch_planning:=false" in args
    assert "launch_control:=true" in args

    cwd = os.readlink(f"/proc/{pid}/cwd")

    env = os.environ.copy()

    args = [
        x for x in args
        if not x.startswith(ARG+":=")
    ]

    args.append(ARG+":="+str(GRAPH))

    backup = LAUNCH.with_name(
        LAUNCH.name+f".backup_{time.time_ns()}"
    )

    shutil.copy2(LAUNCH,backup)

    matches[0].set("default",str(GRAPH))

    tmp = LAUNCH.with_suffix(".xml.tmp")

    xml.write(
        tmp,
        encoding="utf-8",
        xml_declaration=True
    )

    ET.parse(tmp)
    os.replace(tmp,LAUNCH)

    print("LAUNCH BACKUP:",backup)
    print("MORAI GRAPH DEFAULT: RESTORED")

    (LOGS/"system_control_morai_launch.json").write_text(
        json.dumps(args,indent=2)
    )

    print("\n===== RESTART SYSTEM CONTROL ONLY =====")

    safe_stop()

    os.kill(pid,signal.SIGINT)

    assert wait_for(
        lambda:not launch_processes(),30
    ),"OLD SYSTEM CONTROL STILL RUNNING"

    assert wait_for(
        lambda:len(
            n.get_publishers_info_by_topic(
                "/diagnostics_graph/status"
            )
        )==0,
        20
    ),"OLD GRAPH STILL PRESENT"

    print("OLD SYSTEM CONTROL: STOPPED")

    log = LOGS/"system_control_morai.log"

    with log.open("a") as f:

        proc = subprocess.Popen(
            args,
            cwd=cwd,
            env=env,
            stdout=f,
            stderr=subprocess.STDOUT,
            stdin=subprocess.DEVNULL,
            start_new_session=True
        )

    print("SYSTEM CONTROL STARTED:",proc.pid)

    graph_status="/diagnostics_graph/status"
    graph_struct="/diagnostics_graph/struct"
    availability="/system/operation_mode/availability"

    for topic in [
        graph_status,
        graph_struct,
        availability
    ]:

        assert wait_for(
            lambda:subscribe(topic),45
        ),("GRAPH TOPIC NOT READY",topic)

    assert proc.poll() is None,log

    assert wait_for(
        lambda:all(
            t in samples for t in [
                graph_status,
                graph_struct,
                availability
            ]
        ),20
    ),"GRAPH DATA NOT RECEIVED"

    print("\n===== ACTIVE GRAPH VERIFICATION =====")

    publishers=n.get_publishers_info_by_topic(
        graph_status
    )

    assert len(publishers)==1

    ep=publishers[0]

    aggregator=(
        ep.node_namespace.rstrip("/")
        +"/"+ep.node_name
    )

    request=GetParameters.Request()
    request.names=["graph_file"]

    result=call(
        GetParameters,
        aggregator+"/get_parameters",
        request
    )

    actual=result.values[0].string_value

    print("ACTIVE GRAPH FILE:",actual)

    assert Path(actual).resolve()==GRAPH.resolve()

    print("MORAI GRAPH RESTORE: PASS")

    print("\n===== REMAINING DIAGNOSTICS =====")

    spin(5)

    a=samples[graph_struct]
    b=samples[graph_status]

    assert a.id==b.id,"GRAPH ID MISMATCH"

    errors=[]

    for static,dynamic in zip(a.diags,b.diags):

        value=dynamic.level

        level=(
            int.from_bytes(value,"little")
            if isinstance(value,(bytes,bytearray))
            else int(value)
        )

        if level!=0:

            errors.append(static.name)

            print(
                "LEVEL:",level,
                "NAME:",static.name,
                "MESSAGE:",getattr(
                    dynamic,"message",""
                )
            )

    print("REMAINING LEAF ERRORS:",len(errors))

    print("\n===== AVAILABILITY RESULT =====")

    states=[]

    for _ in range(10):

        spin(1)

        fresh=(
            time.monotonic()
            -received.get(availability,0)
        )<0.5

        state=(
            fresh
            and bool(samples[availability].autonomous)
        )

        states.append(state)

    print("AUTONOMOUS SAMPLES:",states)
    print("STABLE AVAILABLE:",all(states))

    print("\n===== FINAL RESTORE RESULT =====")

    print("MORAI DIAGNOSTIC CONFIG: RESTORED")
    print("DIAGNOSTIC ERRORS:",errors)

    safe_stop()

    print("MAINTENANCE HOLD: TRUE")
    print("CROPBOX UNCHANGED")
    print("OCCUPANCY UNCHANGED")
    print("PLANNING UNCHANGED")
    print("ROUTE UNCHANGED")
    print("RVIZ UNCHANGED")
    print("DRIVING AUTHORIZED: NO")
    print("===== DONE =====")

finally:
    n.destroy_node()
    rclpy.shutdown()
