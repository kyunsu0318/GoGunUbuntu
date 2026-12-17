# SPDX-License-Identifier: Apache-2.0
import copy
from pathlib import Path
import sys

import pytest
import yaml

from fixtures import INPUT, make_cloud, sensor_settings

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
from preflight import check_cloud, check_settings

PROFILE = yaml.safe_load((ROOT / 'config/porter2.sensor.yaml').read_text())
PARAMS = yaml.safe_load((ROOT / 'config/porter2.param.yaml').read_text())[
    '/kcity/lidar_perception/perception']['ros__parameters']


def test_matches_porter2():
    check_settings(sensor_settings(), PROFILE, PARAMS, INPUT)


@pytest.mark.parametrize('key,value', [('m_TargetUniqueID', 4), ('m_SensorUniqueID', 3)])
def test_reject_wrong_sensor(key, value):
    sensor = sensor_settings()
    sensor['Lidar3DList'][0][key] = value
    with pytest.raises(ValueError):
        check_settings(sensor, PROFILE, PARAMS, INPUT)


def test_reject_changed_pose_or_frame():
    sensor = sensor_settings()
    sensor['Lidar3DList'][0]['pos']['x'] = '2.581'
    with pytest.raises(ValueError):
        check_settings(sensor, PROFILE, PARAMS, INPUT)
    params = copy.deepcopy(PARAMS)
    params['coordinate_transform']['output_frame'] = '/map'
    with pytest.raises(ValueError):
        check_settings(sensor_settings(), PROFILE, params, INPUT)


def test_reject_topic_and_comm_mismatch():
    sensor = sensor_settings()
    with pytest.raises(ValueError):
        check_settings(sensor, PROFILE, PARAMS, '/other')
    sensor['Lidar3DList'][0]['lc']['ros2NativeConfig']['ROS2MessageOnOff'] = False
    with pytest.raises(ValueError):
        check_settings(sensor, PROFILE, PARAMS, INPUT)


def test_accept_row_padding_and_zero_intensity():
    cloud = make_cloud(3, [(8, 0, .5, 0)])
    cloud.row_step += 4
    cloud.data.extend(b'pad!')
    assert check_cloud(cloud, '/map') == ((3, 123456), (0., 0.))


@pytest.mark.parametrize('field,value', [('is_bigendian', True), ('point_step', 24), ('row_step', 4)])
def test_reject_wrong_layout(field, value):
    cloud = make_cloud(3, [(8, 0, .5, 0)])
    setattr(cloud, field, value)
    with pytest.raises(ValueError):
        check_cloud(cloud, '/map')


def test_reject_frame_and_nonfinite():
    with pytest.raises(ValueError):
        check_cloud(make_cloud(3, [(8, 0, .5, 0)], 'map'), '/map')
    with pytest.raises(ValueError):
        check_cloud(make_cloud(3, [(8, 0, .5, float('nan'))]), '/map')
