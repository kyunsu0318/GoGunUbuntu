"""Offline INT-30C regression checks. No Docker or ROS processes are started."""

import os
from pathlib import Path
import shlex
import shutil
import subprocess
import tempfile
import unittest

HERE = Path(__file__).resolve().parent
STALE_DDS = """\
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=99 ROS_LOCALHOST_ONLY=1
export ENABLE_AGNOCAST=1 CYCLONEDDS_URI=/stale/setup-profile.xml
"""
CHECK_DDS = """\
set -eu
test "$RMW_IMPLEMENTATION" = rmw_cyclonedds_cpp
test "$ROS_DOMAIN_ID" = 0
test "$ROS_LOCALHOST_ONLY" = 0
test "$ENABLE_AGNOCAST" = 0
test ! -v CYCLONEDDS_URI
"""

ROS2 = """\
case "$1 $2" in
  'pkg prefix')
    printf '%s\n' "$FIXTURE"
    ;;
  'topic info')
    [[ " $* " == *" --no-daemon "* ]]
    printf 'info %s\n' "$3" >> "$FIXTURE/trace"
    case "$MOCK_GRAPH" in
      dds)
        printf '%s\n' 'failed to increase socket receive buffer size to at least 10485760 bytes' >&2
        printf '%s\n' 'rmw_create_node: failed to create domain' >&2
        printf "Unknown topic '%s'\n" "$3" >&2
        exit 1
        ;;
      graph)
        printf '%s\n' 'graph introspection RPC failed' >&2
        exit 2
        ;;
      duplicate)
        printf 'Publisher count: 2\n'
        ;;
      *)
        if [[ "$MOCK_GRAPH" == missing || "$3" == /int30/map/markers ]]; then
          printf "Unknown topic '%s'\n" "$3" >&2
          exit 1
        fi
        printf 'Publisher count: 1\n'
        ;;
    esac
    ;;
  'topic echo')
    [[ " $* " == *" --no-daemon "* ]]
    printf 'echo %s\n' "$3" >> "$FIXTURE/trace"
    case "$MOCK_GRAPH" in
      echo-dds) printf '%s\n' 'rmw_create_node: failed to create domain' >&2; exit 2 ;;
      timeout) exit 124 ;;
    esac
    if [[ "$3" == */map_projector_info ]]; then
      printf 'Local\n---\n'
    else
      printf 'frame_id: map\n---\n'
    fi
    ;;
  *) exit 42 ;;
esac
"""


class Int30DdsTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory(prefix="int30c-dds-")
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.env = os.environ | {
            "FIXTURE": temp.name,
            "PATH": f"{temp.name}:{os.environ['PATH']}",
            "RMW_IMPLEMENTATION": "rmw_fastrtps_cpp",
            "ROS_DOMAIN_ID": "42",
            "ROS_LOCALHOST_ONLY": "1",
            "ENABLE_AGNOCAST": "1",
            "CYCLONEDDS_URI": "/stale/inherited-profile.xml",
            "INT30_CONTAINER": "autoware-morai",
            "INT30_CONTAINER_CYCLONEDDS_URI": "/stale/old-override.xml",
            "INT30_MAP_DIR": temp.name,
            "INT30_LANELET_PARAMS": str(self.root / "lanelet.param.yaml"),
            "INT30_EGO_SETUP": str(self.root / "overlay.bash"),
            "DISPLAY": ":999",
        }
        for name in ("humble.bash", "autoware.bash", "overlay.bash"):
            (self.root / name).write_text(STALE_DDS)
        for name in ("lanelet.param.yaml", "lanelet2_map.osm", "map_projector_info.yaml", "trace"):
            (self.root / name).touch()
        for name in ("dds_env.sh", "ego_marker.py", "erp42_light.rviz"):
            shutil.copyfile(HERE / name, self.root / name)

        # Keep the real control flow while redirecting setup, executables and lock writes.
        for name in ("run.sh", "map.sh"):
            script = (HERE / name).read_text()
            for real, fake in (
                ("/opt/ros/humble/setup.bash", self.root / "humble.bash"),
                ("/opt/autoware/setup.bash", self.root / "autoware.bash"),
                ("/usr/bin/python3", self.root / "ego_python"),
                ("/tmp/erp42-int30-map.domain-", self.root / "map.domain-"),
            ):
                script = script.replace(real, str(fake))
            (self.root / name).write_text(script)
        self.stub("docker", """
[[ "$1 $2 $3" == 'exec -it autoware-morai' ]] || exit 43
shift 3
""" + STALE_DDS + """
printf 'docker\n' >> "$FIXTURE/trace"
exec "$@"
""")
        self.stub("ros2", CHECK_DDS + ROS2)
        self.stub("rviz2", CHECK_DDS + 'printf "rviz %s\n" "$*" >> "$FIXTURE/trace"\n')
        self.stub("ego_python", CHECK_DDS + 'printf "ego\n" >> "$FIXTURE/trace"\n')
        for package, executable in (
            ("autoware_map_projection_loader", "autoware_map_projection_loader_node"),
            ("autoware_map_loader", "autoware_lanelet2_map_loader"),
            ("autoware_lanelet2_map_visualizer", "autoware_lanelet2_map_visualizer"),
        ):
            duration = "0.2" if "visualizer" in package else "15"
            self.stub(
                f"lib/{package}/{executable}",
                CHECK_DDS + f'printf "node {executable} %s\n" "$*" >> "$FIXTURE/trace"\n'
                + f"exec sleep {duration}\n",
            )

    def stub(self, path, body):
        target = self.root / path
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text("#!/usr/bin/env bash\n" + body)
        target.chmod(0o755)

    def run_mode(self, mode, graph="known", ego_location="host"):
        command = shlex.join(["bash", str(self.root / "run.sh"), mode])
        result = subprocess.run(
            ["script", "-qec", command, "/dev/null"],
            env=self.env | {"MOCK_GRAPH": graph, "INT30_EGO_LOCATION": ego_location},
            stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            timeout=8,
        )
        return result, (self.root / "trace").read_text()

    def test_map_reuses_publishers_and_starts_visualizer(self):
        result, trace = self.run_mode("map")
        self.assertEqual(result.returncode, 0, result.stdout)
        self.assertIn("기존 벡터 지도 발행자 재사용", result.stdout)
        self.assertIn("echo /int25/map/vector_map", trace)
        self.assertIn("node autoware_lanelet2_map_visualizer", trace)
        self.assertNotIn("node autoware_lanelet2_map_loader", trace)

    def test_map_starts_missing_publishers_with_required_remap(self):
        result, trace = self.run_mode("map", graph="missing")
        self.assertEqual(result.returncode, 0, result.stdout)
        self.assertIn("node autoware_map_projection_loader_node", trace)
        self.assertIn("node autoware_lanelet2_map_loader", trace)
        self.assertIn("/map/vector_map:=/int25/map/vector_map", trace)

    def test_map_distinguishes_errors_and_does_not_start_nodes(self):
        for graph, message in (
            ("dds", "DDS 초기화 실패"),
            ("graph", "기존 지도 발행자 확인 실패"),
            ("duplicate", "프로젝터 발행자를 단일 출처로 확인할 수 없습니다"),
            ("echo-dds", "DDS 초기화 실패"),
            ("timeout", "지도 메시지 수신 시간 초과"),
        ):
            with self.subTest(graph=graph):
                result, trace = self.run_mode("map", graph=graph)
                self.assertNotEqual(result.returncode, 0, result.stdout)
                self.assertIn(message, result.stdout)
                self.assertNotIn("node ", trace)
                if graph in ("dds", "echo-dds"):
                    self.assertNotIn("기존 지도 발행자 확인 실패", result.stdout)

    def test_host_and_container_ego(self):
        for location in ("host", "docker"):
            with self.subTest(location=location):
                (self.root / "trace").write_text("")
                result, trace = self.run_mode("ego", ego_location=location)
                self.assertEqual(result.returncode, 0, result.stdout)
                self.assertEqual(trace.splitlines(), ["ego"] if location == "host" else ["docker", "ego"])

    def test_rviz_after_setup(self):
        result, trace = self.run_mode("rviz")
        self.assertEqual(result.returncode, 0, result.stdout)
        self.assertIn("erp42_light.rviz", trace)


if __name__ == "__main__":
    unittest.main()
