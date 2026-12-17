# SPDX-License-Identifier: Apache-2.0
import array
import struct

from sensor_msgs.msg import PointCloud2, PointField


POSITION = (2.58, 0.0, 1.59)
INPUT = '/kcity_offline_fixture/points'


def sensor_settings(topic=INPUT):
    return {'Lidar3DList': [{
        'm_TargetUniqueID': 0, 'm_SensorUniqueID': 2, 'm_SensorType': 2,
        'pos': dict(zip('xyz', map(str, POSITION))),
        'rot': {'roll': '0', 'pitch': '0', 'yaw': '0'},
        'lc': {
            'commType': 9, 'lidar3DType': 0, 'sensorPeriod': 0.1,
            'frequencyIndex': 1, 'intensityType': 0,
            'ros2NativeConfig': {
                'handlerType': 0, 'Topic': topic, 'frameID': '/map', 'ROS2MessageOnOff': True,
            },
        },
    }]}


def make_cloud(stamp, points, frame='/map'):
    cloud = PointCloud2()
    cloud.header.frame_id = frame
    cloud.header.stamp.sec = stamp
    cloud.header.stamp.nanosec = 123456
    cloud.width = len(points)
    cloud.height = 1
    cloud.point_step = 16
    cloud.row_step = cloud.width * cloud.point_step
    cloud.fields = [PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                    for i, name in enumerate(('x', 'y', 'z', 'intensity'))]
    cloud.data = array.array('B', b''.join(
        struct.pack('<ffff', x - POSITION[0], y - POSITION[1], z - POSITION[2], intensity)
        for x, y, z, intensity in points))
    return cloud
