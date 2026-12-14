#!/usr/bin/python3
# SPDX-License-Identifier: Apache-2.0
"""Read-only ROS and Porter2 sensor configuration checks."""
import argparse
import json
import math
from pathlib import Path
import struct
import sys
import time

import rclpy
from rclpy.qos import QoSCompatibility, qos_check_compatible, qos_profile_sensor_data
from rclpy.exceptions import InvalidTopicNameException
from rclpy.validate_full_topic_name import validate_full_topic_name
from sensor_msgs.msg import PointCloud2
import yaml


NAMESPACE = '/kcity/lidar_perception'
OUTPUTS = ('points_xyzirc', 'roi', 'ground', 'non_ground', 'obstacles', 'markers')
TYPE = 'sensor_msgs/msg/PointCloud2'
FIELDS = {(name, i * 4, 7, 1) for i, name in enumerate(('x', 'y', 'z', 'intensity'))}
XYZI = struct.Struct('<ffff')


def require(condition, message):
    if not condition:
        raise ValueError(message)


def find_sensor_file(reference):
    name = reference['sensor_file']
    candidates = {Path.cwd() / name, Path.home() / name}
    for root in (Path.home() / 'Downloads', Path.home() / '.config'):
        candidates.update(root.glob(f'*/MoraiLauncher*_Data/SaveFile/Sensor/*/{name}'))
        candidates.update(root.glob(f'MoraiLauncher*_Data/SaveFile/Sensor/*/{name}'))
    found = {file.resolve() for file in candidates if file.is_file()}
    require(len(found) == 1, '센서 JSON을 하나로 결정할 수 없습니다. --sensor-file로 지정하세요.')
    return found.pop()


def check_settings(sensor, reference, params, topic):
    transform = params['coordinate_transform']
    require(transform['enabled'] is True and transform['extrinsics_verified'] is True,
            '검증된 센서 변환 설정이 필요합니다.')
    require(transform['expected_input_frame'] == reference['header_frame'] and
            transform['source_coordinates_frame'] == 'morai_lidar' and
            transform['output_frame'] == 'base_link', 'Porter2 프레임 설정 불일치')
    candidates = [entry for entry in sensor['Lidar3DList']
                  if (entry['m_TargetUniqueID'], entry['m_SensorUniqueID']) ==
                  (reference['target_id'], reference['sensor_id'])]
    require(len(candidates) == 1, 'Porter2의 대상 ID 0, LiDAR ID 2 항목이 필요합니다.')
    entry = candidates[0]
    settings = entry['lc']
    native = settings['ros2NativeConfig']
    require(native['ROS2MessageOnOff'] is True and native['handlerType'] == 0 and
            settings['commType'] == reference['native_comm_type'],
            'LiDAR의 ROS 2 Native 발행 설정을 확인하세요.')
    require(native['Topic'] == topic and native['frameID'] == reference['header_frame'],
            'LiDAR 저장 토픽 또는 frameID가 실행 설정과 다릅니다.')
    require(entry['m_SensorType'] == reference['sensor_type'] and
            settings['lidar3DType'] == reference['lidar3DType'] and
            settings['intensityType'] == reference['intensity_type'] and
            settings['frequencyIndex'] == reference['frequency_index'] and
            math.isclose(float(settings['sensorPeriod']), reference['sensor_period_s'],
                         abs_tol=1e-6, rel_tol=0),
            'LiDAR 기종, 강도 모드 또는 주기 설정이 참조와 다릅니다.')
    axes = ('x', 'y', 'z')
    for i, axis in enumerate(axes):
        expected = reference['position_m'][i]
        values = (float(entry['pos'][axis]), transform['translation'][axis])
        require(all(math.isclose(v, expected, abs_tol=1e-6, rel_tol=0) for v in values),
                'LiDAR 장착 위치와 좌표 변환이 불일치합니다.')
    require([float(entry['rot'][axis]) for axis in ('roll', 'pitch', 'yaw')] ==
            reference['rotation_rpy_deg'] and
            [transform['rotation'][axis] for axis in (*axes, 'w')] == [0., 0., 0., 1.],
            'LiDAR 장착 회전과 좌표 변환이 불일치합니다.')


def check_cloud(cloud, frame):
    require(cloud.header.frame_id == frame, f'수신 frame_id가 {frame!r}와 다릅니다.')
    fields = {(field.name, field.offset, field.datatype, field.count) for field in cloud.fields}
    require(not cloud.is_bigendian and cloud.point_step == XYZI.size and
            len(cloud.fields) == len(FIELDS) and fields == FIELDS,
            '수신 데이터가 little-endian FLOAT32 XYZI 16바이트 형식과 다릅니다.')
    require(cloud.width > 0 and cloud.height > 0 and cloud.row_step >= cloud.width * XYZI.size
            and len(cloud.data) == cloud.height * cloud.row_step,
            'PointCloud2의 크기, 행 또는 데이터 길이가 유효하지 않습니다.')
    data = memoryview(cloud.data)
    low, high = math.inf, -math.inf
    for row in range(cloud.height):
        start = row * cloud.row_step
        for x, y, z, intensity in XYZI.iter_unpack(data[start:start + cloud.width * XYZI.size]):
            if all(map(math.isfinite, (x, y, z, intensity))):
                low, high = min(low, intensity), max(high, intensity)
    require(low <= high, '좌표와 강도가 유한한 LiDAR 점이 없습니다.')
    stamp = (cloud.header.stamp.sec, cloud.header.stamp.nanosec)
    require(stamp >= (0, 1) and 0 <= stamp[1] < 1_000_000_000,
            'LiDAR 메시지 시각이 유효하지 않습니다.')
    return stamp, (low, high)


def check_live(topic, frame, timeout):
    rclpy.init(args=[])
    node = None
    try:
        node = rclpy.create_node(
            'preflight', namespace=NAMESPACE, enable_rosout=False,
            start_parameter_services=False)
        samples = []
        errors = []

        def receive(message):
            try:
                samples.append(check_cloud(message, frame))
            except ValueError as error:
                errors.append(error)

        publisher_gid = None
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=min(0.2, max(0.0, deadline - time.monotonic())))
            if errors:
                raise errors[0]
            publishers = node.get_publishers_info_by_topic(topic)
            require(len(publishers) <= 1, 'LiDAR 입력 토픽에 발행자가 여러 개 있습니다.')
            for output in OUTPUTS:
                require(not node.count_publishers(f'{NAMESPACE}/{output}'),
                        f'출력 토픽이 이미 사용 중입니다: {NAMESPACE}/{output}')
            if not publishers:
                require(publisher_gid is None, 'LiDAR 발행자가 점검 중 사라졌습니다.')
                continue
            publisher = publishers[0]
            require(publisher.topic_type == TYPE, f'입력 메시지 타입 불일치: {publisher.topic_type}')
            compatibility, reason = qos_check_compatible(
                publisher.qos_profile, qos_profile_sensor_data)
            require(compatibility != QoSCompatibility.ERROR, f'LiDAR QoS 불일치: {reason}')
            gid = bytes(publisher.endpoint_gid)
            if publisher_gid is None:
                publisher_gid = gid
                node.create_subscription(PointCloud2, topic, receive, qos_profile_sensor_data)
            require(gid == publisher_gid, 'LiDAR 발행자가 점검 중 변경되었습니다.')
            if len(samples) >= 2 and samples[-1][0] > samples[0][0]:
                low = min(bounds[0] for _, bounds in samples)
                high = max(bounds[1] for _, bounds in samples)
                print(f'LiDAR 확인: {topic}, {TYPE}, frame={frame}, '
                      f'QoS={publisher.qos_profile.reliability.name}/'
                      f'{publisher.qos_profile.durability.name}, 강도 관측=[{low:g}, {high:g}]')
                return
        raise ValueError(f'{timeout:g}초 내 {topic}에서 유효하고 갱신되는 프레임 2개를 받지 못했습니다. '
                         '발행 상태와 ROS_DOMAIN_ID, DDS 설정을 확인하세요.')
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--sensor-file', type=Path)
    parser.add_argument('--profile', type=Path, required=True)
    parser.add_argument('--params-file', type=Path, required=True)
    parser.add_argument('--input-topic', required=True)
    parser.add_argument('--timeout', type=float, default=12)
    args = parser.parse_args()
    try:
        validate_full_topic_name(args.input_topic)
        require(math.isfinite(args.timeout) and args.timeout > 0, 'timeout은 양수여야 합니다.')
        require(not args.input_topic.startswith(NAMESPACE + '/'), '입력 토픽과 출력 영역이 겹칩니다.')
        reference = yaml.safe_load(args.profile.read_text())
        params = yaml.safe_load(args.params_file.read_text())[f'{NAMESPACE}/perception']['ros__parameters']
        sensor_file = args.sensor_file or find_sensor_file(reference)
        require(sensor_file.name == reference['sensor_file'],
                f"Porter2 센서 저장 파일명은 {reference['sensor_file']}이어야 합니다.")
        check_settings(json.loads(sensor_file.read_text(encoding='utf-8-sig')),
                       reference, params, args.input_topic)
        print(f'Porter2 센서 저장 설정 확인: {sensor_file.name}', flush=True)
        check_live(args.input_topic, reference['header_frame'], args.timeout)
    except (OSError, ValueError, KeyError, TypeError, RuntimeError, yaml.YAMLError,
            InvalidTopicNameException) as error:
        print(f'LiDAR 사전 점검 실패: {error}', file=sys.stderr)
        return 1
    print('CONTROL_BLOCKED DRIVING_PERMITTED=false')
    return 0


if __name__ == '__main__':
    sys.exit(main())
