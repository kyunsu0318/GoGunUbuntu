"""Offline tests for the transparent Trajectory relay."""

import importlib.util
from pathlib import Path
import sys
from types import ModuleType

import pytest


class FakePublisher:
    """Record messages sent by the relay."""

    def __init__(self, message_type, topic, qos):
        """Store endpoint metadata."""
        self.message_type = message_type
        self.topic = topic
        self.qos = qos
        self.messages = []

    def publish(self, message):
        """Record a published object by identity."""
        self.messages.append(message)


class FakeNode:
    """Provide the subset of rclpy.node.Node used by TrajectoryRelay."""

    def __init__(self, name):
        """Initialize endpoint storage."""
        self.name = name
        self.publisher = None
        self.subscription = None

    def resolve_topic_name(self, topic):
        """Resolve private names to distinct fake fully qualified topics."""
        suffix = topic.removeprefix('~/')
        return f'/{self.name}/{suffix}'

    def create_publisher(self, message_type, topic, qos):
        """Create a recording publisher."""
        self.publisher = FakePublisher(message_type, topic, qos)
        return self.publisher

    def create_subscription(self, message_type, topic, callback, qos):
        """Record subscription metadata without contacting DDS."""
        self.subscription = {
            'message_type': message_type,
            'topic': topic,
            'callback': callback,
            'qos': qos,
        }
        return self.subscription

    def get_logger(self):
        """Return a logger stub."""
        return FakeLogger()


class FakeLogger:
    """Accept informational log calls without external effects."""

    def info(self, message):
        """Discard one informational message."""
        del message


class FakeQoSProfile:
    """Store QoS constructor arguments for assertions."""

    def __init__(self, **kwargs):
        """Expose each QoS setting as an attribute."""
        self.__dict__.update(kwargs)


class FakeTrajectory:
    """Stand in for autoware_planning_msgs/msg/Trajectory."""


@pytest.fixture
def relay_module(monkeypatch):
    """Import the relay with ROS modules replaced by inert stubs."""
    rclpy = ModuleType('rclpy')
    rclpy.init = lambda args=None: None
    rclpy.spin = lambda node: None
    rclpy.ok = lambda: False
    rclpy.shutdown = lambda: None

    rclpy_node = ModuleType('rclpy.node')
    rclpy_node.Node = FakeNode

    rclpy_qos = ModuleType('rclpy.qos')
    rclpy_qos.DurabilityPolicy = ModuleType('DurabilityPolicy')
    rclpy_qos.DurabilityPolicy.VOLATILE = 'volatile'
    rclpy_qos.HistoryPolicy = ModuleType('HistoryPolicy')
    rclpy_qos.HistoryPolicy.KEEP_LAST = 'keep_last'
    rclpy_qos.QoSProfile = FakeQoSProfile
    rclpy_qos.ReliabilityPolicy = ModuleType('ReliabilityPolicy')
    rclpy_qos.ReliabilityPolicy.RELIABLE = 'reliable'

    planning_msgs = ModuleType('autoware_planning_msgs')
    planning_msgs_msg = ModuleType('autoware_planning_msgs.msg')
    planning_msgs_msg.Trajectory = FakeTrajectory

    monkeypatch.setitem(sys.modules, 'rclpy', rclpy)
    monkeypatch.setitem(sys.modules, 'rclpy.node', rclpy_node)
    monkeypatch.setitem(sys.modules, 'rclpy.qos', rclpy_qos)
    monkeypatch.setitem(sys.modules, 'autoware_planning_msgs', planning_msgs)
    monkeypatch.setitem(
        sys.modules,
        'autoware_planning_msgs.msg',
        planning_msgs_msg,
    )

    module_name = 'kcity_planning_control_relay.trajectory_relay'
    monkeypatch.delitem(sys.modules, module_name, raising=False)
    module_path = (
        Path(__file__).resolve().parents[1]
        / 'kcity_planning_control_relay'
        / 'trajectory_relay.py'
    )
    spec = importlib.util.spec_from_file_location(module_name, module_path)
    module = importlib.util.module_from_spec(spec)
    monkeypatch.setitem(sys.modules, module_name, module)
    spec.loader.exec_module(module)
    return module


def test_qos_matches_existing_endpoints(relay_module):
    """Use reliable, volatile, keep-last-one QoS on both endpoints."""
    qos = relay_module.trajectory_qos_profile()
    assert qos.history == 'keep_last'
    assert qos.depth == 1
    assert qos.reliability == 'reliable'
    assert qos.durability == 'volatile'


def test_message_is_republished_without_conversion(relay_module):
    """Forward the exact Trajectory object received by the callback."""
    node = relay_module.TrajectoryRelay()
    message = relay_module.Trajectory()

    node._relay(message)

    assert node._publisher.topic == '~/output/trajectory'
    assert node._subscription['topic'] == '~/input/trajectory'
    assert node._publisher.messages == [message]
    assert node._publisher.messages[0] is message


def test_equal_input_and_output_are_rejected(relay_module, monkeypatch):
    """Prevent an accidental self-relay loop after remapping."""
    monkeypatch.setattr(
        FakeNode,
        'resolve_topic_name',
        lambda self, topic: '/same/trajectory',
    )

    with pytest.raises(RuntimeError, match='same topic'):
        relay_module.TrajectoryRelay()


def test_launch_file_remaps_expected_endpoints():
    """Connect the two required topics through private relay endpoints."""
    launch_file = (
        Path(__file__).resolve().parents[1]
        / 'launch'
        / 'planning_to_control.launch.py'
    )
    source = launch_file.read_text(encoding='utf-8')

    assert "default_value='/kcity_autoware/motion_trajectory'" in source
    assert "default_value='/planning/trajectory'" in source
    assert "('~/input/trajectory', source_topic)" in source
    assert "('~/output/trajectory', target_topic)" in source
