# SPDX-License-Identifier: Apache-2.0
import json
import os
from pathlib import Path
import random
import signal
import struct
import subprocess
import sys
import tempfile
import time
import unittest

from ament_index_python.packages import get_package_prefix
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import NodeNameNonExistentError
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from visualization_msgs.msg import Marker, MarkerArray

from kcity_lidar_perception.msg import ObstacleArray

sys.path.insert(0, str(Path(__file__).resolve().parent))
from fixtures import INPUT, make_cloud, sensor_settings


NS = '/kcity/lidar_perception'
ROOT = Path(__file__).resolve().parents[1]
KNOWN = [(4., 0., 0., 50.), (5., 0., 0., 10.), (1., 0., 0., 0.),
         (8., 0., .55, 0.), (8.1, .1, .6, 100.), (8.2, .1, .55, 10.),
         (8.3, .1, .58, 255.)]


def configure_test_transport():
    # SHM-only Fast DDS transports keep test discovery and payloads off the network.
    for variable in ('CYCLONEDDS_URI', 'FASTRTPS_DEFAULT_PROFILES_FILE',
                     'FASTDDS_DEFAULT_PROFILES_FILE', 'ROS_DISCOVERY_SERVER',
                     'ROS_SECURITY_ENABLE', 'ROS_SECURITY_KEYSTORE'):
        os.environ.pop(variable, None)
    domains = [str(n) for n in range(130, 190) if str(n) != os.getenv('ROS_DOMAIN_ID')]
    os.environ.update(
        ROS_LOCALHOST_ONLY='0', ROS_DOMAIN_ID=random.choice(domains),
        RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
        FASTRTPS_DEFAULT_PROFILES_FILE=str(Path(__file__).resolve().parent / 'fastdds_shm.xml'),
    )


class PipelineIntegration(unittest.TestCase):
    def setUp(self):
        configure_test_transport()
        self.context = Context()
        rclpy.init(context=self.context)
        self.addCleanup(self.context.try_shutdown)
        self.node = rclpy.create_node('synthetic_lidar', context=self.context)
        self.addCleanup(self.node.destroy_node)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.addCleanup(self.executor.shutdown)
        self.source = self.node.create_publisher(PointCloud2, INPUT, qos_profile_sensor_data)
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        workspace = Path(temp.name)
        current = workspace / 'current'
        current.mkdir()
        prefix = Path(get_package_prefix('kcity_lidar_perception'))
        install = prefix.parent if (prefix.parent / '.colcon_install_layout').is_file() else prefix
        (current / 'install').symlink_to(install, target_is_directory=True)
        sensor = workspace / 'SensorInfo_2013_Hyundai_Porter2.json'
        sensor.write_text(json.dumps(sensor_settings()))
        self.run_command = [
            'bash', str(ROOT / 'scripts/run.sh'), '--workspace', str(workspace),
            '--sensor-file', str(sensor), '--input-topic', INPUT, '--timeout', '8',
        ]
        self.log = workspace / 'runner.log'

    def exchange(self, cloud, ready, timeout=9):
        end = time.monotonic() + timeout
        next_publish = 0.
        while time.monotonic() < end:
            now = time.monotonic()
            if now >= next_publish:
                self.source.publish(cloud)
                next_publish = now + .05
            self.executor.spin_once(timeout_sec=.01)
            if ready():
                return
        self.fail('Expected pipeline output was not delivered. Runner log:\n' + self.log.read_text())

    def stop_runner(self, process):
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=2)

    def perception_publishers(self, expected):
        deadline = time.monotonic() + 4
        topics = set()
        while time.monotonic() < deadline:
            try:
                discovered = self.node.get_publisher_names_and_types_by_node('perception', NS)
            except NodeNameNonExistentError:
                discovered = []
            topics = {topic for topic, _ in discovered} - {'/rosout', '/parameter_events'}
            if expected <= topics:
                break
            self.executor.spin_once(timeout_sec=.05)
        return topics

    def test_scripts_topics_coordinates_clusters_and_rejection(self):
        outputs = {}

        def handle(name):
            def receive(msg):
                outputs[name] = msg
            return receive

        point_topics = ('points_xyzirc', 'roi', 'ground', 'non_ground')
        for name in point_topics:
            self.node.create_subscription(
                PointCloud2, f'{NS}/{name}', handle(name),
                qos_profile_sensor_data)
        self.node.create_subscription(
            ObstacleArray, NS + '/obstacles', handle('obstacles'), 5)
        self.node.create_subscription(
            MarkerArray, NS + '/markers', handle('markers'), 5)

        with self.log.open('w') as log:
            process = subprocess.Popen(self.run_command, stdout=log, stderr=subprocess.STDOUT)
        self.addCleanup(self.stop_runner, process)
        sec = 1

        def started():
            return process.poll() is not None or self.node.count_publishers(NS + '/obstacles') > 0

        deadline = time.monotonic() + 14
        while not started() and time.monotonic() < deadline:
            self.source.publish(make_cloud(sec, KNOWN))
            sec += 1
            self.executor.spin_once(timeout_sec=.05)
            time.sleep(.05)
        self.assertIsNone(process.poll(), self.log.read_text())
        self.assertTrue(started(), self.log.read_text())
        self.assertIn('LiDAR 확인:', self.log.read_text())
        cloud = make_cloud(100, KNOWN)
        self.exchange(cloud, lambda: len(outputs) == 6 and
                      all((msg.markers[0].header if name == 'markers' else msg.header).stamp.sec
                          == 100 for name, msg in outputs.items()))
        self.assertEqual([outputs[name].width for name in point_topics], [7, 6, 2, 4])
        for name in (*point_topics, 'obstacles'):
            self.assertEqual(outputs[name].header.stamp, cloud.header.stamp)
            self.assertEqual(outputs[name].header.frame_id, 'base_link')
        self.assertEqual(outputs['non_ground'].data[:16],
                         outputs['points_xyzirc'].data[3*16:4*16])
        item, = outputs['obstacles'].obstacles
        self.assertAlmostEqual(item.center.x, 8.15, places=5)
        self.assertAlmostEqual(item.nearest_distance_xy_m, 8., places=5)
        self.assertEqual(item.point_count, 4)
        self.assertEqual(struct.unpack_from('<BBH', outputs['non_ground'].data, 12), (0, 0, 65535))
        self.assertEqual([m.action for m in outputs['markers'].markers], [Marker.DELETEALL, 0, 0])
        self.assertEqual(self.node.count_publishers('/ctrl_cmd'), 0)
        self.assertEqual(self.node.count_subscribers('/object_status'), 0)
        expected = {f'{NS}/{name}' for name in outputs}
        self.assertEqual(self.perception_publishers(expected), expected)

        previous = outputs.copy()
        bad = make_cloud(101, KNOWN, '/different')
        end = time.monotonic() + 1.0
        self.source.publish(bad)
        while time.monotonic() < end:
            self.executor.spin_once(timeout_sec=.05)
        self.assertEqual(outputs, previous)
        self.exchange(make_cloud(102, KNOWN[:2]), lambda:
                      outputs['obstacles'].header.stamp.sec == 102 and
                      outputs['markers'].markers[0].header.stamp.sec == 102)
        self.assertEqual(len(outputs['obstacles'].obstacles), 0)
        self.assertEqual([m.action for m in outputs['markers'].markers], [Marker.DELETEALL])

        duplicate = subprocess.run(self.run_command + ['--preflight-only'],
                                   capture_output=True, text=True, timeout=12)
        self.assertEqual(duplicate.returncode, 1)
        self.assertIn('출력 토픽이 이미 사용 중', duplicate.stderr)
