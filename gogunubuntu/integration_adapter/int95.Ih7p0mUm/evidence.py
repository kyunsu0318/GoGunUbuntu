"""Use archived live evidence and verify the H3 asset/profile without starting ROS."""
import hashlib
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
BASE = HERE.parent
TEAM = BASE.parent / "latest/hyojun-int7"
SIM = Path.home() / "Downloads/MoraiLauncher_Lin/MoraiLauncher_Lin_Data"


def read(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    prior = BASE / "int94.JJflpwqS/run.f51uFzqF"
    live = read(prior / "summary.json")
    ego = read(prior / "latest_frame.json")["ego"]
    h2 = read(BASE / "int43_erp42_evidence.json")
    h3_path = SIM / "Bundle/v.R1.260701.H3/erp42.vehicle"
    h3 = digest(h3_path)
    if h3 != h2["bundle_sha256"]:
        raise RuntimeError("H3 prefab is not the INT43 asset. H2 dimensions cannot be reused.")
    pcd = read(BASE / "int92m.aBPwExG5/verification.json")["pcd"]
    lo, hi = pcd["int92l_verified_payload_bounds_xyz"]
    profile = SIM / "SaveFile/Sensor/26.R1.H3/SensorInfo_WeGo_ERP42.json"
    native = [sensor for sensor in read(profile)["Lidar3DList"]
              if sensor["lc"]["ros2NativeConfig"]["frameID"] == live["lidar"]["frame"]]
    if len(native) != 1:
        raise RuntimeError("Active cloud frame has no unique match in the saved H3 lidar profile")
    sensor = native[0]
    network = SIM / "SaveFile/Network/26.R1.H3/NetworkInfo_WeGo_ERP42.json"
    team_cloud = TEAM / "ERP42_WEBAPP_INTEGRATION/02_sensor_config/SensorInfo_WeGo_ERP42.json"
    result = {
        "status": "PARTIAL", "control": "CONTROL_BLOCKED", "driving_permitted": False,
        "h3": {"asset": str(h3_path), "sha256": h3, "byte_identical_to_int43_asset": True,
               "body_width_height_length_m": h2["body_envelope"]["vSize"],
               "front_axle_from_prefab_root_m": 0.386, "rear_axle_from_prefab_root_m": -0.396,
               "wheelbase_m": 0.782, "active_rear_axle_to_base_link": "UNVERIFIED"},
        "lidar": {"profile": str(profile), "profile_sha256": digest(profile),
                  "team_profile_sha256": digest(team_cloud), "network_profile": str(network),
                  "sensor_id": sensor["m_SensorUniqueID"], "native": sensor["lc"]["ros2NativeConfig"],
                  "position_m": [float(sensor["pos"][k]) for k in ("x","y","z")],
                  "rpy_deg": [float(sensor["rot"][k]) for k in ("roll","pitch","yaw")],
                  "mount_parent": "UNVERIFIED", "latest_tf_evidence": live["lidar"]["transforms"]},
        "pcd": {"bounds_min_xyz": lo, "bounds_max_xyz": hi, "active_ego_xyz": ego[:3],
                "ego_y_south_of_coverage_m": lo[1]-ego[1] if ego[1] < lo[1] else 0.0,
                "ego_z_above_pcd_max_m": ego[2]-hi[2] if ego[2] > hi[2] else 0.0,
                "registration": "UNRESOLVED_NO_AUTHORIZED_TRANSFORM_OR_MATCHING_MAP"},
        "prior_live": {"hz": live["hz"], "ground_pairs": live["cloud_pairs"],
                       "predicted_objects_publishers": live["graph"]["/perception/object_recognition/objects"]["publishers"],
                       "latest_perception": live["latest_perception"],
                       "final_trajectory_samples": live["counts"].get("/planning/trajectory", 0),
                       "native_signal_coverage": "1/11 supplied in INT94 baseline"}}
    (HERE / "evidence.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps({"h3_digest": h3, "h3_mount": result["lidar"]["position_m"],
                      "pcd_gap_y_m": result["pcd"]["ego_y_south_of_coverage_m"],
                      "pcd_gap_z_m": result["pcd"]["ego_z_above_pcd_max_m"]}))


if __name__ == "__main__":
    main()
