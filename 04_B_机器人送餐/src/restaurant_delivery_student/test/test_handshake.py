"""Session handshake (contract sections 4.1 and 5.5) and scheme selection (section 8). Pure Python, no ROS."""
import re

import pytest

from restaurant_delivery_student import contract as C
from restaurant_delivery_student.handshake import SessionHandshake

SHA = 'a' * 64


def session(sid='s1', generation=0, robot='go2-ros', sha=SHA, layout=1, world=0):
    # Unity's JsonUtility also sends empty nonce/ready fields on the session topic.
    return dict(session_id=sid, generation=generation, robot_id=robot, map_sha256=sha,
                layout_revision=layout, world_revision=world, nonce='', ready=False)


def ack_for(handshake, **changes):
    value = dict(handshake.session, nonce=handshake.nonce, ready=True)
    value.update(changes)
    return value


def test_full_handshake_echoes_identity_and_becomes_ready():
    hs = SessionHandshake()
    before = hs.status()
    assert before['session_id'] == '' and before['startup_ready'] is False
    assert hs.bind(session()) is True
    status = hs.status()
    assert set(C.NAVIGATION_STATUS_FIELDS) <= set(status)
    assert (status['session_id'], status['generation'], status['robot_id']) == ('s1', 0, 'go2-ros')
    assert (status['map_sha256'], status['layout_revision']) == (SHA, 1)   # echoed for Unity's comparison
    assert re.fullmatch(r'[0-9a-f]{32}', status['nonce']) and status['startup_ready'] is False
    assert hs.bind(session()) is False                                    # the 2 Hz repeat is idempotent
    assert hs.acknowledge(ack_for(hs, nonce='0' * 32)) is False           # wrong nonce
    assert hs.acknowledge(ack_for(hs, ready=False)) is False
    assert hs.acknowledge(ack_for(hs, world_revision=1)) is False
    assert hs.acknowledge(ack_for(hs)) is True
    assert hs.status()['startup_ready'] is True and hs.status()['nonce'] == status['nonce']


def test_expected_identity_is_enforced_for_prior_lidar():
    hs = SessionHandshake(expected_identity=(SHA, 1))
    with pytest.raises(ValueError, match='map identity'):
        hs.bind(session(sha='b' * 64))
    with pytest.raises(ValueError, match='map identity'):
        hs.bind(session(layout=2))
    assert hs.session is None and 'map identity' in hs.status()['error']
    assert hs.bind(session()) is True and hs.status()['error'] == ''


@pytest.mark.parametrize('bad', [
    'not a dict', session(sid=''), session(sid='a b'), session(generation=-1), session(generation=True),
    session(robot=''), session(sha='A' * 64), session(sha='a' * 63), session(layout='1'), session(world=None),
])
def test_invalid_sessions_are_rejected(bad):
    with pytest.raises(ValueError):
        SessionHandshake().bind(bad)


def test_new_session_or_reset_requires_a_new_ack():
    hs = SessionHandshake()
    hs.bind(session())
    hs.acknowledge(ack_for(hs))
    nonce = hs.nonce
    hs.invalidate()                                                       # /go2/training/reset
    assert hs.startup_ready is False and hs.nonce != nonce
    assert hs.acknowledge(ack_for(hs)) is True
    assert hs.bind(session(generation=1)) is True and hs.startup_ready is False
    with pytest.raises(ValueError, match='retired'):
        hs.bind(session(generation=0))                                    # older generation of the same lease
    assert hs.bind(session(sid='s2')) is True
    with pytest.raises(ValueError, match='retired'):
        hs.bind(session(generation=1))


def test_schemes_and_subscriptions():
    assert C.SCHEMES == ('prior_lidar', 'vision_only')
    prior = C.input_topics('prior_lidar')
    vision = C.input_topics('vision_only')
    assert C.LIDAR_RANGES_TOPIC in prior and C.LIDAR_CLOUD_TOPIC not in prior
    assert C.LIDAR_CLOUD_TOPIC in C.input_topics('prior_lidar', True)
    assert not set(vision) & set(C.LIDAR_TOPICS)
    assert C.LIDAR_ATTITUDE_TOPIC in vision                               # roll/pitch allowed in both problems
    for topics in (prior, vision):
        assert {C.LAYOUT_SESSION_TOPIC, C.LAYOUT_READY_TOPIC, C.MISSION_TOPIC, C.IMAGE_TOPIC} <= set(topics)
    assert C.USES_PRIOR_MAP == {'prior_lidar': True, 'vision_only': False}
    # Own velocity commands are allowed in both problems; the starter just does not subscribe to them.
    assert C.SIMULATION_COMMAND_TOPIC == '/go2/simulation/command'
    assert C.SIMULATION_COMMAND_TOPIC not in prior + vision and C.SIMULATION_COMMAND_TOPIC not in C.LIDAR_TOPICS


@pytest.mark.parametrize('bad', ['', 'both', 'PRIOR_LIDAR', 'vision', None, 1])
def test_invalid_scheme_is_an_error(bad):
    with pytest.raises(ValueError, match='scheme must be one of'):
        C.input_topics(bad)


def test_vision_only_refuses_the_lidar_cloud():
    with pytest.raises(ValueError, match='vision_only'):
        C.input_topics('vision_only', subscribe_lidar_cloud=True)
    with pytest.raises(ValueError):
        C.input_topics('prior_lidar', subscribe_lidar_cloud='yes')
