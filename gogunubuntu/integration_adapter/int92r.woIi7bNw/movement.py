"""Score geometric lane entry on the straight synthetic road."""
from geometry import contained, interpolate, read_points, rectangle


def lane_change(msg, vehicle, start_x, *, final_lane):
    if msg is None or len(msg.points) < 2:
        return {"path_received": False, "verified": False}
    source = [(0, -1.75), (220, -1.75), (220, 1.75), (0, 1.75)]
    target = [(0, -5.25), (220, -5.25), (220, -1.75), (0, -1.75)]
    corridor = [(0, -5.25), (220, -5.25), (220, 1.75), (0, 1.75)]
    enters_at = None
    returns_at = None
    origin_seen = False
    outside = 0
    first_y = None
    last_y = None
    peak = 0.0
    for x, y, yaw, _ in interpolate(read_points(msg)):
        if x < start_x - 0.2:
            continue
        body = rectangle((x, y, yaw), vehicle["front"], vehicle["rear"], vehicle["half_width"])
        in_source = contained(body, source)
        in_target = contained(body, target)
        outside += not contained(body, corridor)
        if first_y is None:
            first_y = y
        peak = max(peak, abs(y))
        last_y = y
        if enters_at is None:
            origin_seen |= in_source
            if in_target:
                enters_at = x
        elif in_source and returns_at is None:
            returns_at = x
    terminal = abs(last_y - (-3.5 if final_lane == "target" else 0.0)) if last_y is not None else None
    return {"path_received": True, "verified": bool(origin_seen and enters_at is not None and outside == 0
                                                   and terminal is not None and terminal <= 0.2
                                                   and (returns_at is not None if final_lane == "source"
                                                        else returns_at is None)),
            "source_footprint_seen_before_target": origin_seen, "initial_lateral_m": first_y,
            "peak_lateral_m": peak, "target_entry_x_m": enters_at, "source_return_x_m": returns_at,
            "terminal_deviation_from_goal_lane_center_m": terminal, "boundary_intrusions": outside}
