"""The node wiring with message injection: scheme -> subscriptions / file reads, handshake -> waiting for missions.

No ROS needed: minimal stand-ins for rclpy and the message packages are installed in sys.modules for each test
(also when a real ROS is installed), and delivery_node is imported fresh against them.
"""
import builtins
import importlib
import json
import re
import sys
import types
from pathlib import Path

import pytest

from restaurant_delivery_student import contract as C

PACKAGE = Path(__file__).resolve().parents[1]
SHA = '8a4e5825ea7c56f281d96a0ff68b28b4ecb6c8eb6767373557ce42243afc7203'


class Message:
    def __init__(self, data='', **fields):
        self.data = data
        self.__dict__.update(fields)


class Vector:
    x = y = z = 0.0


class Twist:
    def __init__(self):
        self.linear, self.angular = Vector(), Vector()


class Publisher:
    def __init__(self):
        self.sent = []

    def publish(self, message):
        self.sent.append(message)

    def json(self):
        return [json.loads(m.data) for m in self.sent]


class Logger:
    def __init__(self):
        self.lines = []

    def _log(self, text, **_):
        self.lines.append(text)

    info = warning = error = _log


class FakeNode:
    overrides = {}

    def __init__(self, name):
        self.name, self.subscriptions, self.publishers, self.logger = name, {}, {}, Logger()

    def declare_parameter(self, name, default):
        return types.SimpleNamespace(value=self.overrides.get(name, default))

    def create_subscription(self, message_type, topic, callback, qos):
        assert topic not in self.subscriptions, topic
        self.subscriptions[topic] = (message_type, callback)

    def create_publisher(self, message_type, topic, qos):
        self.publishers[topic] = Publisher()
        return self.publishers[topic]

    def create_timer(self, period, callback, clock=None):
        return None

    def get_logger(self):
        return self.logger

    def inject(self, topic, data):
        self.subscriptions[topic][1](Message(data))


def fake_modules():
    def module(name, **attrs):
        value = types.ModuleType(name)
        value.__dict__.update(attrs)
        return value
    cls = lambda name: type(name, (Message,), {})  # noqa: E731
    return {
        'rclpy': module('rclpy', init=lambda args=None: None, ok=lambda: False, spin=lambda node: None,
                        shutdown=lambda: None),
        'rclpy.node': module('rclpy.node', Node=FakeNode),
        'rclpy.qos': module('rclpy.qos', QoSProfile=lambda **kw: kw,
                            ReliabilityPolicy=types.SimpleNamespace(BEST_EFFORT='best_effort')),
        'rclpy.clock': module('rclpy.clock', Clock=lambda **kw: kw, ClockType=types.SimpleNamespace(STEADY_TIME=1)),
        'geometry_msgs': module('geometry_msgs'), 'geometry_msgs.msg': module('geometry_msgs.msg', Twist=Twist),
        'rosgraph_msgs': module('rosgraph_msgs'), 'rosgraph_msgs.msg': module('rosgraph_msgs.msg', Clock=cls('Clock')),
        'sensor_msgs': module('sensor_msgs'),
        'sensor_msgs.msg': module('sensor_msgs.msg', CameraInfo=cls('CameraInfo'), Image=cls('Image'),
                                  PointCloud2=cls('PointCloud2')),
        'std_msgs': module('std_msgs'), 'std_msgs.msg': module('std_msgs.msg', String=Message),
    }


@pytest.fixture
def make_node(monkeypatch):
    for name, value in fake_modules().items():
        monkeypatch.setitem(sys.modules, name, value)
    monkeypatch.delitem(sys.modules, 'restaurant_delivery_student.delivery_node', raising=False)
    delivery_node = importlib.import_module('restaurant_delivery_student.delivery_node')

    def make(**overrides):
        monkeypatch.setattr(FakeNode, 'overrides', overrides)
        return delivery_node.DeliveryStudentNode()
    yield make
    sys.modules.pop('restaurant_delivery_student.delivery_node', None)


@pytest.fixture
def prior_dir(tmp_path):
    (tmp_path / 'map.json').write_text(json.dumps({'frame_id': 'map', 'stops': {}}), 'utf-8')
    (tmp_path / 'map_identity.json').write_text(json.dumps({'map_sha256': SHA, 'layout_revision': 1}), 'utf-8')
    return tmp_path


def default_parameters():
    """The shipped config/delivery.yaml (what compose passes with --params-file); flat scalars only, no PyYAML."""
    values = {}
    for line in (PACKAGE / 'config' / 'delivery.yaml').read_text('utf-8').splitlines():
        match = re.fullmatch(r"    ([a-z_]+): *(.+?) *", line.split(' #')[0])
        if match:
            raw = match.group(2)
            values[match.group(1)] = (raw.strip("'\"") if raw[0] in "'\"" else
                                      {'true': True, 'false': False}.get(raw) if raw in ('true', 'false') else
                                      float(raw) if '.' in raw else int(raw))
    return values


def unity_session(sha=SHA, sid='sim-7', generation=2):
    return json.dumps(dict(session_id=sid, generation=generation, robot_id='go2-ros', map_sha256=sha,
                           layout_revision=1, world_revision=0, nonce='', ready=False))


def handshake(node, sha=SHA, sid='sim-7', generation=2):
    """Play Unity's side: session -> (read the node's nonce) -> ready echo."""
    node.inject(C.LAYOUT_SESSION_TOPIC, unity_session(sha, sid, generation))
    nav = node.publishers[C.LAYOUT_NAVIGATION_STATUS_TOPIC].json()[-1]
    assert nav['startup_ready'] is False and re.fullmatch(r'[0-9a-f]{32}', nav['nonce'])
    ack = json.loads(unity_session(sha, sid, generation))
    ack.update(nonce=nav['nonce'], ready=True)
    node.inject(C.LAYOUT_READY_TOPIC, json.dumps(ack))
    return nav


def last(node, topic):
    return node.publishers[topic].json()[-1]


def test_default_config_handshakes_and_waits_for_a_mission(make_node, prior_dir):
    params = default_parameters()
    assert params['scheme'] == 'prior_lidar' and params['prior_map_path'] == '/prior/restaurant_prior_v4/map.json'
    assert params['subscribe_lidar_cloud'] is False and params['tick_period_s'] == 0.1 and params['use_sim_time'] is False
    params['prior_map_path'] = str(prior_dir / 'map.json')     # the container path, relocated for the test
    node = make_node(**params)
    assert set(node.subscriptions) == set(C.input_topics('prior_lidar'))
    assert C.LAYOUT_NAVIGATION_STATUS_TOPIC in node.publishers
    node.tick()
    assert last(node, C.STATUS_TOPIC)['phase'] == 'session_handshake'
    nav = handshake(node)
    assert (nav['session_id'], nav['generation'], nav['robot_id'], nav['map_sha256'], nav['layout_revision']) == \
        ('sim-7', 2, 'go2-ros', SHA, 1)
    node.tick()
    status = last(node, C.STATUS_TOPIC)
    assert (status['state'], status['phase'], status['request_id']) == ('idle', 'waiting_mission', '')
    assert status['session'] == {'session_id': 'sim-7', 'startup_ready': True} and status['scheme'] == 'prior_lidar'
    ready = last(node, C.LAYOUT_NAVIGATION_STATUS_TOPIC)
    assert ready['startup_ready'] is True and ready['nonce'] == nav['nonce']   # Unity's IsReady follows this flag
    node.inject(C.MISSION_TOPIC, json.dumps(dict(mission_id='sim-7.g2.mission-1', marker_id=5)))
    task = node.publishers[C.TASK_TOPIC].json()[-1]
    assert task == dict(request_id='sim-7.g2.mission-1.1.pickup', mission_id='sim-7.g2.mission-1', leg='pickup',
                        marker_id=49)
    assert last(node, C.STATUS_TOPIC)['state'] == 'not_implemented'


def test_prior_lidar_rejects_a_session_for_another_map(make_node, prior_dir):
    node = make_node(scheme='prior_lidar', prior_map_path=str(prior_dir / 'map.json'))
    node.inject(C.LAYOUT_SESSION_TOPIC, unity_session(sha='b' * 64))
    nav = last(node, C.LAYOUT_NAVIGATION_STATUS_TOPIC) if node.publishers[C.LAYOUT_NAVIGATION_STATUS_TOPIC].sent else None
    assert nav is None and node.handshake.session is None
    node.tick()
    assert 'map identity' in last(node, C.LAYOUT_NAVIGATION_STATUS_TOPIC)['error']


def test_prior_lidar_without_prior_files_fails_to_start(make_node, tmp_path):
    with pytest.raises(ValueError, match='prior_map_path'):
        make_node(scheme='prior_lidar', prior_map_path='')
    with pytest.raises(OSError):
        make_node(scheme='prior_lidar', prior_map_path=str(tmp_path / 'missing' / 'map.json'))


def test_vision_only_has_no_lidar_input_and_reads_no_file(make_node, prior_dir, monkeypatch):
    opened = []
    real_open = builtins.open
    monkeypatch.setattr(builtins, 'open', lambda path, *a, **k: opened.append(str(path)) or real_open(path, *a, **k))
    params = dict(default_parameters(), scheme='vision_only', prior_map_path=str(prior_dir / 'map.json'))
    node = make_node(**params)
    assert opened == [] and node.prior_map == {}
    assert set(node.subscriptions) == set(C.input_topics('vision_only'))
    assert not set(node.subscriptions) & set(C.LIDAR_TOPICS)
    nav = handshake(node, sha='c' * 64)                         # any map id from Unity is echoed, not compared
    assert nav['map_sha256'] == 'c' * 64
    node.tick()
    status = last(node, C.STATUS_TOPIC)
    assert (status['phase'], status['scheme']) == ('waiting_mission', 'vision_only')
    assert last(node, C.LAYOUT_NAVIGATION_STATUS_TOPIC)['startup_ready'] is True
    assert opened == []
    make_node(**dict(params, scheme='prior_lidar'))             # the spy does see the reads of problem 1
    assert sorted(Path(p).name for p in opened) == ['map.json', 'map_identity.json']


@pytest.mark.parametrize('overrides, message', [
    (dict(scheme='both'), 'scheme must be one of'),
    (dict(scheme=''), 'scheme must be one of'),
    (dict(scheme='vision_only', subscribe_lidar_cloud=True), 'vision_only'),
])
def test_invalid_configuration_stops_the_node(make_node, overrides, message):
    with pytest.raises(ValueError, match=message):
        make_node(**overrides)


def test_reset_and_new_session(make_node, prior_dir):
    node = make_node(scheme='prior_lidar', prior_map_path=str(prior_dir / 'map.json'))
    nav = handshake(node)
    node.inject(C.MISSION_TOPIC, json.dumps(dict(mission_id='sim-7.g2.mission-1', marker_id=3)))
    assert node.flow.active
    node.inject(C.RESET_TOPIC, 'reset')
    assert node.flow.stage == 'cancelled' and node.handshake.startup_ready is False
    assert last(node, C.LAYOUT_NAVIGATION_STATUS_TOPIC)['nonce'] != nav['nonce']
    ack = json.loads(unity_session())
    ack.update(nonce=node.handshake.nonce, ready=True)
    node.inject(C.LAYOUT_READY_TOPIC, json.dumps(ack))
    assert node.handshake.startup_ready is True
    node.inject(C.MISSION_TOPIC, json.dumps(dict(mission_id='sim-7.g2.mission-2', marker_id=3)))
    assert node.flow.active
    handshake(node, sid='sim-8', generation=0)                  # a new motion lease: the old mission is dropped
    assert node.flow.stage == 'cancelled' and node.flow.failure == 'layout_session_changed'


def test_subscriptions_are_only_created_from_the_scheme_table():
    """Static evidence: the node has one create_subscription call, inside the loop over C.input_topics()."""
    source = (PACKAGE / 'restaurant_delivery_student' / 'delivery_node.py').read_text('utf-8')
    assert source.count('create_subscription(') == 1
    assert 'for topic in topics:' in source and 'topics = C.input_topics(self.scheme' in source
    assert source.count('load_prior(') == 2 and 'if C.USES_PRIOR_MAP[self.scheme]:' in source
