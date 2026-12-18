"""Classify actual route against historical short-trial scope. Never authorizes motion."""
import hashlib, json, math
from pathlib import Path

RELEASE = Path.home()/"morai_ws/tools/kcity_city/city30_final_review_1797142625121323453/city30_release_1797146685363937348.json"

def classify(ids, distance, release=None):
    out = {"status":"PREVIEW_ONLY", "short_trial_candidate":False, "drive_authorized":False}
    try:
        if release is None:
            release=json.loads(RELEASE.read_text())
            map_file=Path(release["map_path"])/"lanelet2_map.osm"
            if hashlib.sha256(map_file.read_bytes()).hexdigest()!=release["map_sha256"]:
                raise ValueError("Historical map hash mismatch")
        approved=release["main_route_ids"]
        if not ids or not all(type(i) is int for i in ids):
            raise ValueError("Invalid route IDs")
        out["outside_reviewed_lanelets"]=sorted(set(ids)-set(approved))
        out["contiguous_original_segment"]=any(approved[i:i+len(ids)]==ids for i in range(len(approved)))
        if not out["contiguous_original_segment"]:
            out["reason"]="Route outside reviewed contiguous segment"
        elif not math.isfinite(distance) or not 0<distance<=60:
            out["reason"]="Route exceeds historical short-trial envelope"
        else:
            out["status"]="SHORT_TRIAL_REVIEW_REQUIRED"
            out["short_trial_candidate"]=True
            out["reason"]="Fresh route review and explicit simulator approval still required"
    except (OSError, ValueError, KeyError, TypeError) as exc:
        out["reason"]=str(exc)
    return out
