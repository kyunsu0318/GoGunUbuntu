"""Pure virtual-service logic reconstructed from the 2026-12-17 UI log.

No ROS imports, payment gateway, hardware charging or motion commands.
"""
import math

RATE_PCT_PER_SECOND = 1.0
CAPACITY_KWH = 60.0
PRICE_KRW_PER_KWH = 320

def validate_soc(initial, target):
    initial, target = float(initial), float(target)
    if not (math.isfinite(initial) and math.isfinite(target)
            and 0 <= initial < target <= 100):
        raise ValueError("Invalid SOC")
    return initial, target

def advance_soc(initial, target, current, elapsed):
    initial, target = validate_soc(initial, target)
    current, elapsed = float(current), float(elapsed)
    if not (math.isfinite(current) and math.isfinite(elapsed)
            and initial <= current <= target and 0 <= elapsed <= 3):
        raise ValueError("Invalid or stale charge update")
    return min(target, current + elapsed * RATE_PCT_PER_SECOND)

def mock_receipt(request_id, initial, target, current):
    initial, target = validate_soc(initial, target)
    if float(current) != target:
        raise ValueError("Charging incomplete")
    energy = CAPACITY_KWH * (target - initial) / 100
    return {"request_id": request_id, "virtual": True, "kwh": round(energy, 3),
            "amount_krw": round(energy * PRICE_KRW_PER_KWH),
            "payment_id": "mock-" + request_id}

def verify_report(job, report, route, telemetry, report_time, now):
    """Historical arrival + fresh telemetry, never a motion/charging authorization."""
    if not all(report.get(k) is True for k in (
        "trial_pass", "destination_arrived", "parked_restored", "hold_confirmed",
        "official_stop_restored", "pause_ack", "producer_restored", "original_latch_preserved"
    )):
        raise ValueError("Arrival / parked restore report incomplete")
    if report.get("fault") or report.get("writer_exitcode") != 0 or report.get("production_drive_authorized") is not False:
        raise ValueError("Trial report failed or unexpected authorization")
    if not float(job["created_at"]) <= float(report_time) <= now:
        raise ValueError("Report does not follow this request")
    if not (route.get("connected") is True and route.get("route_state") == "ARRIVED"
            and 0 <= now - float(route["updated_at"]) <= 3
            and route.get("official_stop") is True and route.get("paused") is True):
        raise ValueError("Live ARRIVED / STOP / pause not confirmed")
    if not (telemetry.get("localization_fresh") is True and telemetry.get("morai_fresh") is True
            and telemetry.get("frame") == "map" and telemetry.get("dispatch_enabled") is False
            and telemetry.get("vehicle_command_publishing") is False):
        raise ValueError("Live telemetry unavailable")
    goal, rg = job["goal"], route["goal"]
    m = report["measurements"]
    end = m["map_end"]
    if (goal.get("frame_id") != "map" or rg.get("frame_id") != "map" or end.get("frame") != "map"
            or m.get("routing_state") != "ARRIVED" or m.get("stop_trigger") != "GOAL_ARRIVED"
            or m.get("arrival_confirmed") is not True or m.get("state") != "STOPPED"):
        raise ValueError("Mismatched arrival or coordinate frame")
    target_xy = (float(goal["x"]), float(goal["y"]))
    actual_xy = (float(telemetry["x"]), float(telemetry["y"]))
    report_goal_xy = tuple(map(float, end["goal_xy"]))
    live_goal_xy = (float(rg["x"]), float(rg["y"]))
    yaw_delta = float(rg["yaw"]) - float(goal["yaw"])
    if not (math.dist(target_xy, report_goal_xy) <= .05
            and math.dist(target_xy, live_goal_xy) <= .2
            and abs(float(rg["z"]) - float(goal["z"])) <= .5
            and abs(math.atan2(math.sin(yaw_delta), math.cos(yaw_delta))) <= math.radians(5)):
        raise ValueError("Current route / report goal mismatch")
    error = math.dist(target_xy, actual_xy)
    ego = telemetry["morai"]
    speed = float(ego["speed_kmh"])
    if not (0 <= error <= 1 and math.dist(target_xy, tuple(map(float, end["xy"]))) <= 1
            and 0 <= speed < .05 and 0 <= float(m["speed"]) < .05
            and .9 <= float(ego["brake"]) <= 1 and .9 <= float(m["brake"]) <= 1):
        raise ValueError("Vehicle is not confirmed parked at selected goal")
    return {"arrival_error_m": error, "final_speed_kmh": speed}
