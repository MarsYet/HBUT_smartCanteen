"""Contract self-checks for the provided mission bookkeeping and the velocity clamp (no ROS needed)."""
import json

from restaurant_delivery_student.contract import clamp_command
from restaurant_delivery_student.delivery_legs import MissionFlow


def arrival(flow, success=True):
    goal = flow.goal
    return dict(event='arrival', request_id=goal.request_id, marker_id=goal.marker_id, success=success)


def test_full_mission_legs():
    flow = MissionFlow(handoff_s=1.0)
    assert flow.on_mission(json.dumps(dict(mission_id='s1.mission-1', marker_id=5)), 0.0)
    task = flow.step(0.0)
    assert task['leg'] == 'pickup' and task['marker_id'] == 49 and task['request_id'] == 's1.mission-1.1.pickup'
    assert flow.on_evaluation(arrival(flow), 10.0) and flow.stage == 'loading'
    assert flow.step(10.5) is None
    assert flow.step(11.0)['leg'] == 'delivery'
    assert flow.on_evaluation(arrival(flow), 20.0) and flow.stage == 'unloading'
    assert flow.step(21.0)['leg'] == 'return'
    assert flow.on_evaluation(arrival(flow), 30.0) and flow.stage == 'completed'
    flow.cancel('late cancel', 31.0)
    assert flow.stage == 'completed' and not flow.failure


def test_rejections_and_failure():
    flow = MissionFlow()
    for bad in ('{}', '{"mission_id":"a","marker_id":49}', '{"mission_id":"a b","marker_id":1}', 'nonsense'):
        try:
            flow.on_mission(bad, 0.0)
        except ValueError:
            continue
        raise AssertionError(bad)
    flow.on_mission('{"mission_id":"a.m","marker_id":1}', 0.0)
    flow.step(0.0)
    assert flow.on_evaluation(arrival(flow, success=False), 1.0) and flow.stage == 'failed'


def test_clamp_axis_separation():
    assert clamp_command(0.5, 0.0) == (0.1, 0.0)
    assert clamp_command(-1.0, 0.0) == (0.0, 0.0)
    assert clamp_command(0.1, 0.5) == (0.0, 0.2)
    assert clamp_command(float('nan'), 0.0) == (0.0, 0.0)


def test_clamp_accepts_sensor_precision_real_numbers():
    import numpy as np

    assert clamp_command(np.float32(0.125), np.float32(0)) == (0.1, 0.0)
    assert clamp_command(10**400, 0.0) == (0.0, 0.0)

def test_teacher_demo_runs_only_delivery_leg():
    flow = MissionFlow()
    assert flow.on_mission('{"mission_id":"a.m","marker_id":1,"direct_delivery":true}', 0.0)
    assert flow.step(0.0)['leg'] == 'delivery'
    assert flow.on_evaluation(arrival(flow), 2.0)
    assert flow.stage == 'completed' and flow.step(2.1) is None
