#!/usr/bin/env python3
"""Restore the existing parked simulator setup after failed commissioning.
No drive commands, no automatic resume, no existing process termination,
no latch/lease changes. Requires MORAI visibly paused and /ctrl_cmd restored.
"""
import importlib.util
import hashlib
import json
import os
from pathlib import Path
import subprocess
import time

H = Path.home()
D = H / 'Downloads'
STATE = H / 'morai_ws/state'
OLD = H / 'morai_ws/tools/morai_vehicle_interface_v5_city30_parked_producer.py'
MON = D / 'city30_parked_pause_service.py'
STATUS = STATE / 'city30_parked_pause_service/status.json'
MOD = D / 'city30_autoware_commissioning.py'
MOD_SHA = '4f0cf4aed67ef1e94062200ae9c309527466206f486fd5424351d1566b447e89'
NAME = 'morai_vehicle_interface_v5'
SERVICE = '/control/control_mode_request'
TOPICS = ('/vehicle/status/control_mode', '/morai/city30/validated_final_cmd', '/morai/v5/candidate_ctrl_cmd')


def require(ok, message):
    if not ok:
        raise RuntimeError(message)


def load():
    require(MOD.is_file() and hashlib.sha256(MOD.read_bytes()).hexdigest() == MOD_SHA,
            'commissioning source missing or changed; no changes made')
    spec = importlib.util.spec_from_file_location('city30_restore_dependency', MOD)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def monitor_pids(token):
    out = []
    for p in Path('/proc').iterdir():
        if not p.name.isdigit():
            continue
        try:
            if p.stat().st_uid != os.getuid():
                continue
            a = [os.fsdecode(x) for x in (p/'cmdline').read_bytes().split(b'\0') if x]
            if (a and Path(a[0]).name.startswith('python') and '--parked-only' in a
                    and any(Path(x).name == MON.name for x in a[1:]) and token(int(p.name))):
                out.append(int(p.name))
        except OSError:
            continue
    return out


def graph(n, mod):
    nodes = sorted(n.get_node_names_and_namespaces())
    pubs = {t: mod.endpoint_names(n,t) for t in TOPICS}
    services = dict(n.get_service_names_and_types())
    return {'pubs': pubs, 'v5_nodes': nodes.count((NAME,'/')),
            'mode_service': SERVICE in services}


def graph_empty(g):
    return not any(g['pubs'].values()) and g['v5_nodes'] == 0 and not g['mode_service']


def graph_expected(g):
    return (g['v5_nodes'] == 1 and g['mode_service']
            and all(x == [('/',NAME)] for x in g['pubs'].values()))


def status_ok(pids):
    try:
        s = json.loads(STATUS.read_text())
        return (pids == [int(s['pid'])] and s['state'] == 'MONITORING_PARKED'
                and s['fault'] is None and s['parked_only'] is True
                and s['drive_authorized'] is False
                and 0 <= time.monotonic()-float(s['monotonic']) < 2)
    except (OSError, ValueError, KeyError, TypeError):
        return False


def launch(argv, log, cwd):
    with log.open('a') as f:
        return subprocess.Popen(argv, cwd=str(cwd), stdin=subprocess.DEVNULL,
                                stdout=f, stderr=subprocess.STDOUT, start_new_session=True)


def main():
    mod=load(); v4=mod.module_v4(); latch, original=v4.check_environment()
    require(OLD.is_file() and MON.is_file(), 'original parked files missing')
    require(hashlib.sha256(OLD.read_text().rstrip('\n').encode()).hexdigest() == '57493d32dff4fc895032867fea36062499f4df0c1ec3b8a11449b68ddf34df80', 'parked producer differs from exported source; no restart')
    channel,pause=mod.pause_client(); h=None; producer=None; monitor=None
    try:
        h=v4.Handoff(pause,latch,original)
        h.request_pause()
        require(h.wait_parked(15), 'original /ctrl_cmd graph or full brake/standstill feedback not confirmed')
        print('PARKED COMMAND AND FEEDBACK: PASS',flush=True)
        pr=mod.Producer(v4)
        # New ROS node (not CLI daemon); wait only while MORAI is held paused.
        end=time.monotonic()+60; stable=None; last=None
        while time.monotonic()<end:
            h.rclpy.spin_once(h.n,timeout_sec=.05)
            g=graph(h.n,mod); matches=pr.find()
            require(len(matches)<=1,'multiple parked producer processes; no new process started')
            if g!=last:
                print('V5 GRAPH:',json.dumps(g), 'parked_processes:',len(matches),flush=True);last=g
            eligible = graph_expected(g) if matches else graph_empty(g)
            if eligible and h.parked():
                if stable is None:stable=time.monotonic()
                if time.monotonic()-stable>=1.0:break
            else:stable=None
        else:
            raise RuntimeError('V5 endpoint state unresolved; no duplicate producer started')
        # Recheck before spawning. No process is stopped or replaced by this tool.
        require(latch.read_bytes()==original and h.parked(),'parked conditions changed')
        matches=pr.find()
        if not matches:
            require(graph_empty(graph(h.n,mod)),'V5 endpoints reappeared')
            producer=launch(['/usr/bin/python3','-u',str(OLD)],STATE/'city30_parked_producer_recovery.log',OLD.parent)
            print('PARKED PRODUCER STARTED:',producer.pid,flush=True)
        else:
            require(len(matches)==1 and graph_expected(graph(h.n,mod)),'existing producer not confirmed')
            print('EXISTING PARKED PRODUCER KEPT',flush=True)
        end=time.monotonic()+20; stable=None
        while time.monotonic()<end:
            h.rclpy.spin_once(h.n,timeout_sec=.05)
            require(producer is None or producer.poll() is None,'parked producer exited; see log')
            if len(pr.find())==1 and graph_expected(graph(h.n,mod)) and h.parked():
                if stable is None:stable=time.monotonic()
                if time.monotonic()-stable>=1:break
            else:stable=None
        else:raise RuntimeError('parked producer graph not confirmed')
        print('PARKED PRODUCER RESTORED',flush=True)
        pids=monitor_pids(v4.Handoff.token)
        if pids:
            require(status_ok(pids),'existing monitor not healthy; no duplicate started')
            print('EXISTING HEALTHY MONITOR KEPT',flush=True)
        else:
            log=STATUS.parent/'autoware_recovery.log'
            monitor=launch([str(H/'morai_ws/gear_bridge_venv/bin/python'),'-u',str(MON),'--parked-only'],log,OLD.parent)
            print('PARKED MONITOR STARTED:',monitor.pid,flush=True)
        end=time.monotonic()+12
        while time.monotonic()<end:
            h.rclpy.spin_once(h.n,timeout_sec=.05)
            require(monitor is None or monitor.poll() is None,'parked monitor exited; see recovery log')
            if (status_ok(monitor_pids(v4.Handoff.token)) and h.parked()
                    and len(pr.find())==1 and graph_expected(graph(h.n,mod))):
                require(latch.read_bytes()==original,'existing latch changed')
                print('PARKED RECOVERY: PASS | DRIVE AUTHORIZED: NO',flush=True)
                return 0
        raise RuntimeError('parked monitor or final graph not confirmed')
    except BaseException as exc:
        print('PARKED RECOVERY FAILED:',repr(exc),flush=True)
        if h is not None:
            try:
                print('FINAL V5 GRAPH:',json.dumps(graph(h.n,mod)),flush=True)
                for node,ns in sorted(set(h.n.get_node_names_and_namespaces())):
                    try:
                        if SERVICE in dict(h.n.get_service_names_and_types_by_node(node,ns)):
                            print('MODE SERVICE PROVIDER:',ns,node,flush=True)
                    except Exception:pass
            except Exception:pass
        try: print('PAUSE ACK:',pause(),flush=True)
        except Exception:pass
        print('KEEP MORAI VISIBLY PAUSED. NO AUTO RETRY.',flush=True)
        return 1
    finally:
        if h is not None:h.close()
        channel.close()


if __name__=='__main__':
    try: raise SystemExit(main())
    except Exception as exc: raise SystemExit('RECOVERY NOT STARTED: '+repr(exc))
