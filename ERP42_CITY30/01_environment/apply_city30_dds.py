import ast
import os
import re
import signal
import subprocess
from pathlib import Path

# 기존 안전 정차 확인 함수 재사용
source = Path.home()/(
    "morai_ws/tools/restore_obstacle_components.py"
)

tree = ast.parse(source.read_text())
assert isinstance(tree.body[-1], ast.Try)
tree.body = tree.body[:-1]

exec(compile(tree, str(source), "exec"), globals())

HOME = Path.home()

CONFIG = HOME/"morai_ws/config/cyclonedds_city30.xml"

BACKUP = HOME/(
    "city30_backups/backup_20261213_201434/"
    "snapshot/running_processes.json"
)

records = json.loads(BACKUP.read_text())

targets = [
    "morai_lidar_frame_bridge.py",
    "morai_pointcloud_autoware_adapter.py"
]

def cmdline(pid):
    try:
        return [
            os.fsdecode(x)
            for x in Path(f"/proc/{pid}/cmdline")
            .read_bytes().split(bytes([0]))
            if x
        ]
    except OSError:
        return []

def active_process(args):
    result = []

    for p in Path("/proc").iterdir():
        if p.name.isdigit():
            if cmdline(int(p.name)) == args:
                result.append(int(p.name))

    return result

def process_environment(pid):

    data = Path(
        f"/proc/{pid}/environ"
    ).read_bytes()

    return dict(
        os.fsdecode(x).split("=", 1)
        for x in data.split(bytes([0]))
        if b"=" in x
    )

def socket_stats(pid):

    output = subprocess.check_output(
        ["ss","-H","-u","-a","-n",
         "-m","-p","-e","-O"],
        text=True
    )

    result = []

    for line in output.splitlines():

        if not re.search(
            rf"pid={pid}(?:,|\))",
            line
        ):
            continue

        mem = re.search(
            r"skmem:\(([^)]*)\)",
            line
        )

        if not mem:
            continue

        values = mem.group(1)

        rb = re.search(
            r"(?:^|,)rb(\d+)",values
        )

        drops = re.search(
            r"(?:^|,)d(\d+)",values
        )

        inode = re.search(
            r"\bino:(\d+)",line
        )

        result.append({
            "buffer":int(rb.group(1)) if rb else 0,
            "drops":int(drops.group(1)) if drops else 0,
            "inode":inode.group(1) if inode else ""
        })

    return result

def start(args,cwd,env,name):

    log = LOGS/(name+".log")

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

    return proc

def stop(pid,args):

    assert cmdline(pid)==args

    os.kill(pid,signal.SIGINT)

    assert wait_for(
        lambda:not active_process(args),
        12
    ),"OLD BRIDGE STILL RUNNING"

def replace_bridge(record,name):

    args = record["command"]

    pids = active_process(args)

    assert len(pids)==1,(name,pids)

    pid = pids[0]

    cwd = os.readlink(f"/proc/{pid}/cwd")

    old_env = process_environment(pid)
    new_env = old_env.copy()

    new_env["CYCLONEDDS_URI"] = CONFIG.as_uri()

    print("BRIDGE:",name)
    print("OLD PID:",pid)
    print("OLD SOCKETS:",socket_stats(pid))

    safe_stop()

    stop(pid,args)

    print("OLD BRIDGE STOPPED")

    proc = start(
        args,cwd,new_env,
        name+"_dds"
    )

    try:

        spin(3)

        assert proc.poll() is None,(
            "NEW BRIDGE EXITED",name
        )

        assert wait_for(
            lambda:any(
                s["buffer"] >= 10000000
                for s in socket_stats(proc.pid)
            ),
            10
        ),"REQUESTED SOCKET BUFFER NOT APPLIED"

    except Exception as exc:

        print("DDS APPLY FAILED:",exc)

        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)

            assert wait_for(
                lambda:proc.poll() is not None,
                12
            ),"NEW BRIDGE DID NOT STOP"

        assert not active_process(args)

        rollback = start(
            args,cwd,old_env,
            name+"_rollback"
        )

        spin(3)

        assert rollback.poll() is None

        print("ROLLBACK PID:",rollback.pid)

        raise

    print("NEW PID:",proc.pid)
    print("NEW SOCKETS:",socket_stats(proc.pid))
    print("DDS BUFFER APPLIED: PASS")

    return proc.pid

try:

    spin(2)

    print("===== DDS PREFLIGHT =====")

    safe_stop()

    assert CONFIG.is_file(),CONFIG

    maximum=int(
        Path("/proc/sys/net/core/rmem_max")
        .read_text().strip()
    )

    assert maximum>=16777216

    # 실제 설치된 Cyclone DDS에서 XML 사용 가능 확인
    test_env=os.environ.copy()
    test_env["CYCLONEDDS_URI"]=CONFIG.as_uri()

    subprocess.run(
        [
            "/usr/bin/python3","-c",
            (
                "import rclpy;"
                "rclpy.init();"
                "n=rclpy.create_node('city30_dds_probe');"
                "n.destroy_node();"
                "rclpy.shutdown()"
            )
        ],
        env=test_env,
        check=True,
        timeout=15
    )

    print("DDS CONFIG VALIDATION: PASS")

    selected=[]

    for name in targets:

        matches=[
            p for p in records
            if any(
                Path(x).name==name
                for x in p["command"]
            )
            and p["command"]
            and Path(
                p["command"][0]
            ).name.startswith("python")
        ]

        assert len(matches)==1,(name,len(matches))

        assert len(
            active_process(matches[0]["command"])
        )==1

        selected.append((matches[0],name))

    print("\n===== APPLY DDS TO SENSOR BRIDGES =====")

    new_pids={}

    for record,name in selected:

        new_pids[name]=replace_bridge(record,name)

    report=LOGS/"dds_tuned_bridges.json"

    report.write_text(json.dumps({
        "config":str(CONFIG),
        "processes":new_pids,
        "commands":[
            p["command"] for p,_ in selected
        ]
    },indent=2))

    print("RESTORE RECORD:",report)

    print("\n===== FINAL STABILITY =====")

    from diagnostic_msgs.msg import DiagnosticArray

    availability_counts=Counter()
    rates=[]

    def availability_callback(msg):
        availability_counts[
            bool(msg.autonomous)
        ]+=1

    def diagnostics_callback(msg):

        for s in msg.status:

            if s.name != (
                "topic_state_monitor_"
                "obstacle_segmentation_pointcloud:"
                " perception_topic_status"
            ):
                continue

            values={
                v.key:v.value for v in s.values
            }

            try:
                rate=float(
                    values["measured_rate"]
                    .split()[0]
                )

                rates.append(rate)

            except (KeyError,ValueError):
                pass

    topic="/system/operation_mode/availability"

    pubs=n.get_publishers_info_by_topic(topic)

    assert len(pubs)==1

    ep=pubs[0]
    q=ep.qos_profile

    availability_sub=n.create_subscription(
        get_message(ep.topic_type),
        topic,
        availability_callback,
        QoSProfile(
            depth=10,
            reliability=q.reliability,
            durability=q.durability
        )
    )

    diag_sub=n.create_subscription(
        DiagnosticArray,
        "/diagnostics",
        diagnostics_callback,
        QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT
        )
    )

    spin(3)

    availability_counts.clear()
    rates.clear()

    before={
        name:socket_stats(pid)
        for name,pid in new_pids.items()
    }

    spin(20)

    after={
        name:socket_stats(pid)
        for name,pid in new_pids.items()
    }

    for name in new_pids:

        previous={
            x["inode"]:x["drops"]
            for x in before[name]
        }

        delta=sum(
            max(0,x["drops"]-previous[x["inode"]])
            for x in after[name]
            if x["inode"] in previous
        )

        print("BRIDGE:",name)
        print("UDP DROPS INCREASE:",delta)
        print("SOCKETS:",after[name])

    print("AVAILABLE TRUE:",
          availability_counts[True])

    print("AVAILABLE FALSE:",
          availability_counts[False])

    if rates:
        print("POINTCLOUD MIN HZ:",min(rates))
        print("POINTCLOUD AVG HZ:",
              sum(rates)/len(rates))

    stable=(
        availability_counts[True]>=100
        and availability_counts[False]==0
        and len(rates)>=10
        and min(rates)>=5.0
    )

    print("STABILITY WINDOW PASS:",stable)

    safe_stop()

    print("DDS APPLY COMPLETE")
    print("MAINTENANCE HOLD: TRUE")
    print("DRIVING AUTHORIZED: NO")
    print("RVIZ UNCHANGED")
    print("===== DONE =====")

finally:
    n.destroy_node()
    rclpy.shutdown()
