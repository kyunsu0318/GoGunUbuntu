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


def graph(n, mod, probe):
    nodes = sorted(n.get_node_names_and_namespaces())
    pubs = {t: mod.endpoint_names(n,t) for t in TOPICS}
    services = dict(n.get_service_names_and_types())
    servers = []
    errors = []
    # The global list also contains client-only service names in Humble.
    # Per-node SERVER enumeration and actual server availability are independent
    # checks; the probe never makes a service request.
    for name, ns in sorted(set(nodes)):
        try:
            by_node = dict(n.get_service_names_and_types_by_node(name, ns))
            if SERVICE in by_node:
                servers.append([ns, name, sorted(by_node[SERVICE])])
        except Exception as exc:
            errors.append([ns, name, type(exc).__name__])
    return {'pubs': pubs, 'v5_nodes': nodes.count((NAME,'/')),
            'mode_name_listed': SERVICE in services,
            'mode_servers': servers, 'mode_server_ready': bool(probe.service_is_ready()),
            'graph_errors': errors}


def graph_empty(g):
    return (not any(g['pubs'].values()) and g['v5_nodes'] == 0
            and not g['mode_servers'] and g['mode_server_ready'] is False
            and not g['graph_errors'])


def graph_expected(g):
    return (g['v5_nodes'] == 1 and g['mode_server_ready'] is True
            and g['mode_servers'] == [['/',NAME,['autoware_vehicle_msgs/srv/ControlModeCommand']]]
            and not g['graph_errors']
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
    channel,pause=mod.pause_client(); h=None; producer=None; monitor=None; probe=None
    try:
        h=v4.Handoff(pause,latch,original)
        h.request_pause()
        require(h.wait_parked(15), 'original /ctrl_cmd graph or full brake/standstill feedback not confirmed')
        print('PARKED COMMAND AND FEEDBACK: PASS',flush=True)
        from autoware_vehicle_msgs.srv import ControlModeCommand
        probe=h.n.create_client(ControlModeCommand,SERVICE)
        pr=mod.Producer(v4)
        # New ROS node (not CLI daemon); wait only while MORAI is held paused.
        end=time.monotonic()+60; stable=None; last=None
        while time.monotonic()<end:
            h.rclpy.spin_once(h.n,timeout_sec=.05)
            g=graph(h.n,mod,probe); matches=pr.find()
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
            require(graph_empty(graph(h.n,mod,probe)),'V5 endpoints reappeared')
            producer=launch(['/usr/bin/python3','-u',str(OLD)],STATE/'city30_parked_producer_recovery.log',OLD.parent)
            print('PARKED PRODUCER STARTED:',producer.pid,flush=True)
        else:
            require(len(matches)==1 and graph_expected(graph(h.n,mod,probe)),'existing producer not confirmed')
            print('EXISTING PARKED PRODUCER KEPT',flush=True)
        end=time.monotonic()+20; stable=None
        while time.monotonic()<end:
            h.rclpy.spin_once(h.n,timeout_sec=.05)
            require(producer is None or producer.poll() is None,'parked producer exited; see log')
            if len(pr.find())==1 and graph_expected(graph(h.n,mod,probe)) and h.parked():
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
                    and len(pr.find())==1 and graph_expected(graph(h.n,mod,probe))):
                require(latch.read_bytes()==original,'existing latch changed')
                print('PARKED RECOVERY: PASS | DRIVE AUTHORIZED: NO',flush=True)
                return 0
        raise RuntimeError('parked monitor or final graph not confirmed')
    except BaseException as exc:
        print('PARKED RECOVERY FAILED:',repr(exc),flush=True)
        if h is not None and probe is not None:
            try:
                print('FINAL V5 GRAPH:',json.dumps(graph(h.n,mod,probe)),flush=True)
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


def self_test():
    from types import SimpleNamespace
    expected = [['/',NAME,['autoware_vehicle_msgs/srv/ControlModeCommand']]]
    empty = dict(pubs={t:[] for t in TOPICS},v5_nodes=0,mode_name_listed=True,
                 mode_servers=[],mode_server_ready=False,graph_errors=[])
    ready = dict(empty,pubs={t:[('/',NAME)] for t in TOPICS},v5_nodes=1,
                 mode_servers=expected,mode_server_ready=True)
    cases = [
        ('client-only name is not server',empty,True,False),
        ('no service name',dict(empty,mode_name_listed=False),True,False),
        ('server availability blocks launch',dict(empty,mode_server_ready=True),False,False),
        ('server graph blocks launch',dict(empty,mode_servers=expected),False,False),
        ('unknown graph blocks launch',dict(empty,graph_errors=[['/','n','error']]),False,False),
        ('old node blocks launch',dict(empty,v5_nodes=1),False,False),
        ('old publisher blocks launch',dict(empty,pubs=ready['pubs']),False,False),
        ('expected producer ready',ready,False,True),
        ('duplicate node rejected',dict(ready,v5_nodes=2),False,False),
        ('unexpected server rejected',dict(ready,mode_servers=expected+[['/','other',['type']]]),False,False),
        ('not available rejected',dict(ready,mode_server_ready=False),False,False),
        ('wrong service type rejected',dict(ready,mode_servers=[['/',NAME,['wrong']]]),False,False),
        ('partial publisher graph rejected',dict(ready,pubs=empty['pubs']),False,False),
    ]
    for label,g,e,r in cases:
        require(graph_empty(g)==e and graph_expected(g)==r,label)
        print('PASS:',label)
    class FakeNode:
        def get_node_names_and_namespaces(self): return [('client','/')]
        def get_service_names_and_types(self): return [(SERVICE,['autoware_vehicle_msgs/srv/ControlModeCommand'])]
        def get_service_names_and_types_by_node(self,name,ns): return []
    g=graph(FakeNode(),SimpleNamespace(endpoint_names=lambda n,t:[]),SimpleNamespace(service_is_ready=lambda:False))
    require(graph_empty(g) and g['mode_name_listed'],'client-only enumeration')
    print('PASS: client-only enumeration')
    print('14/14 OFFLINE GRAPH TESTS PASSED | NO ROS OR MORAI COMMANDS')

if __name__=='__main__':
    import sys
    if sys.argv[1:] == ['--self-test']:
        self_test(); raise SystemExit(0)
    if sys.argv[1:]: raise SystemExit('Unexpected arguments')
    try: raise SystemExit(main())
    except Exception as exc: raise SystemExit('RECOVERY NOT STARTED: '+repr(exc))
