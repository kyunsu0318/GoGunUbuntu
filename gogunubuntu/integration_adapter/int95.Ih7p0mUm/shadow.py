"""Evaluate only the original team's policy functions with in-memory inputs."""
import ast
import json
import math
from pathlib import Path
from types import SimpleNamespace as NS

ROOT = Path(__file__).resolve().parent
BASE = ROOT.parent
TEAM = BASE.parent / "latest/hyojun-int7"
BRIDGE = TEAM / "ERP42_WEBAPP_INTEGRATION/03_ros2_bridge"
SIGNAL = BASE / "int93.kMgfTXD3/signal_bridge.gyCPTlhV/signal_native_bridge.py"


def evaluate(path, names, *, owner=None, scope=None, constants=()):
    tree = ast.parse(path.read_text(), filename=str(path))
    parent = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == owner) if owner else tree
    funcs = [n for n in parent.body if isinstance(n, ast.FunctionDef) and n.name in names]
    values = [n for n in tree.body if isinstance(n, ast.Assign)
              and any(isinstance(k, ast.Name) and k.id in constants for k in n.targets)]
    if len(funcs) != len(names):
        raise ValueError("Missing requested original policy function")
    context = {"math": math, **(scope or {})}
    exec(compile(ast.Module(body=values + funcs, type_ignores=[]), str(path), "exec"), context)
    return context


class TrafficElement:
    UNKNOWN, RED, AMBER, GREEN = 0, 1, 2, 3
    CIRCLE, LEFT_ARROW, SOLID_ON = 1, 2, 2


def main():
    wall = NS(monotonic=lambda: 10.0)
    convert = evaluate(TEAM / "ERP42_CITY30/13_development/morai_command_converter_copy2.py",
                       {"convert_control", "build_morai_command"})
    guard = evaluate(BRIDGE / "morai_safety_guard.py", {"fresh", "check"},
                     owner="MoraiSafetyGuard", scope={"time":wall})
    check = guard["check"]
    state = NS(data={}, times={}, count_publishers=lambda _:0)
    state.fresh = lambda key, lim: guard["fresh"](state, key, lim)
    producer = evaluate(BRIDGE / "morai_vehicle_interface_v5_city30_parked_producer.py",
                        {"independent_veto_clear","city30_safety_ok"}, owner="MoraiVehicleInterfaceV5",
                        scope={"time":wall})
    signal = evaluate(SIGNAL, {"fresh_code","convert","convert_for_group","convert_scoped"},
                      constants=("TABLE",), scope={"E":TrafficElement})
    missing = check(state)
    state.times["cmd"] = 9.49
    stale = check(state)
    state.times = dict.fromkeys(("cmd","candidate","mrm","ego","gear","v5"), 10.0)
    no_mrm = check(state)
    producer_state = NS(integration_latch=NS(exists=lambda:False),
                        get_publishers_info_by_topic=lambda _:[])
    producer_state.independent_veto_clear = lambda:producer["independent_veto_clear"](producer_state)
    inhibit = not producer["city30_safety_ok"](producer_state, require_drive=True)

    def converter_reject(*args):
        try:
            convert["convert_control"](*args)
        except ValueError as err:
            return str(err)
        raise AssertionError("unsafe conversion accepted")

    absent = signal["fresh_code"]({}, 10.0)
    old = signal["fresh_code"]({"valid":True,"color":16,"received_monotonic":9.49}, 10.0)
    good = signal["fresh_code"]({"valid":True,"color":16,"received_monotonic":9.75}, 10.0)
    lockout = signal["convert_scoped"](good, 5111225, "UNAPPROVED")[0].color
    red = signal["convert_scoped"](old, 5111225, "MAIN_LOOP")[0].color
    unknown = signal["convert_scoped"](absent, 5111130, "MAIN_LOOP")[0].color
    assert missing == stale == "CMD 미수신/시간 초과"
    assert no_mrm == "MRM 발행자 비정상"
    assert inhibit and old is None and lockout == red == TrafficElement.RED
    assert unknown == TrafficElement.UNKNOWN
    brake = convert["build_morai_command"](0.0,0.0,0.0,0.610865238)
    capped = convert["build_morai_command"](0.5,0.0,0.1,0.610865238)
    assert brake["velocity"] == brake["accel"] == 0.0 and brake["brake"] == 1.0
    assert capped["velocity"] == 1.0 and capped["front_steer"] < 0.0
    result = {"checks_passed": True, "converter_zero_speed_brakes": True,
              "converter_default_low_speed_cap_and_steering_sign": "VERIFIED_IN_MEMORY", "evaluation": "pure functions in separate Python process, no ROS import",
              "guard_missing_cmd": missing, "guard_expired_cmd": stale, "guard_missing_mrm": no_mrm,
              "producer_missing_independent_safety_chain_inhibited": inhibit,
              "converter_unknown_angle": converter_reject(0.0, 0.0, 0.0),
              "converter_rejects_nonfinite": converter_reject(math.nan, 0.0, 0.0, 0.610865238),
              "signal_fault": {"stale_green_rejected": old is None, "scoped_group_expired":"RED",
                               "scoped_group_unapproved_route":"RED",
                               "other_groups_missing":"UNKNOWN",
                               "planner_physical_stop_on_missing_signal":"NOT_VERIFIED"},
              "control": "CONTROL_BLOCKED", "driving_permitted": False}
    (ROOT / "shadow.json").write_text(json.dumps(result, indent=2, ensure_ascii=False)+"\n")
    print("Team converter and stop/inhibit policy dry-run PASS")


if __name__ == "__main__":
    main()
