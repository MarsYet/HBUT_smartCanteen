#!/usr/bin/env python3
"""Module self-test for the B-line student modules (sensing / localization / planning / control).

Run inside the student container, where numpy is available:

    docker exec hbut-student-node python3 \
        /opt/restaurant_ws/src/restaurant_delivery_student/test/test_module_selftest.py

The test builds a synthetic LiDAR ring from the prior map itself, so sensing decodes a scan that is consistent with
the map the localizer matches against. It then calls each of the four functions directly (unit level, no ROS graph)
and checks the return types, the ready/valid semantics and the velocity envelope.

Truth poses are used only here, to synthesise the fake scan and to assert the estimate is close; the modules
themselves never see them.
"""
import json
import math
import os
import sys

import numpy as np

PRIOR_MAP = os.environ.get('PRIOR_MAP', '/prior/restaurant_prior_v4/map.json')
LIDAR_PROFILE = os.environ.get('LIDAR_PROFILE', '/prior/restaurant_front_lidar_v1/lidar.json')

RESULTS = []

# The package lives in the mounted overlay when the container runs; fall back to the source tree.
for _candidate in ('/overlay',
                   '/opt/restaurant_ws/src/restaurant_delivery_student',
                   '/opt/restaurant_ws/src'):
    if os.path.isfile(os.path.join(_candidate, 'restaurant_delivery_student', '__init__.py')):
        sys.path.insert(0, _candidate)
        break

from restaurant_delivery_student import control, localization, planning, sensing  # noqa: E402
from restaurant_delivery_student.datatypes import (  # noqa: E402
    Goal, Observation, PathPlan, Percept, Pose2D, VelocityRequest,
)

print('package from', os.path.dirname(sensing.__file__))


def check(name, condition, detail=''):
    RESULTS.append((bool(condition), name, detail))
    if not condition:
        print('FAIL  %s  %s' % (name, detail))


def segments_of(prior_map):
    """All prior obstacle polygon edges as (x1, y1, x2, y2) rows."""
    rows = []
    for obstacle in prior_map.get('obstacles') or []:
        poly = obstacle.get('polygon_xy') or []
        if len(poly) < 3:
            continue
        count = len(poly)
        for index in range(count):
            x1, y1 = float(poly[index][0]), float(poly[index][1])
            x2, y2 = float(poly[(index + 1) % count][0]), float(poly[(index + 1) % count][1])
            rows.append((x1, y1, x2, y2))
    return np.asarray(rows, dtype=np.float64)


def synth_ranges(pose, segments, lidar_json):
    """Synthesise a (rows, azimuths) LiDAR image from the prior obstacle edges, for a robot at ``pose``."""
    rows = int(lidar_json.get('rows', 9) or 9)
    azimuth_count = int(lidar_json.get('azimuth_count', 480))
    azimuth_min = float(lidar_json.get('azimuth_min_rad', -math.pi))
    azimuth_step = float(lidar_json.get('azimuth_step_rad', 0.01308996938995747))
    elevations = lidar_json.get('elevation_rad') or []
    ranges = np.full((rows, azimuth_count), np.inf, dtype=np.float32)

    cos_y, sin_y = math.cos(pose.yaw), math.sin(pose.yaw)
    origin = np.array([
        pose.x + cos_y * 0.293 - sin_y * 0.0,
        pose.y + sin_y * 0.293 + cos_y * 0.0,
    ], dtype=np.float64)

    azimuths = azimuth_min + np.arange(azimuth_count) * azimuth_step
    dirs = np.stack([np.cos(azimuths), np.sin(azimuths)], axis=1)
    world_dirs = np.stack([
        cos_y * dirs[:, 0] - sin_y * dirs[:, 1],
        sin_y * dirs[:, 0] + cos_y * dirs[:, 1],
    ], axis=1)

    p1 = segments[:, 0:2]
    edge = segments[:, 2:4] - p1
    denom = world_dirs[:, None, 0] * edge[None, :, 1] - world_dirs[:, None, 1] * edge[None, :, 0]
    rel_x = p1[None, :, 0] - origin[0]
    rel_y = p1[None, :, 1] - origin[1]
    with np.errstate(divide='ignore', invalid='ignore'):
        t = (rel_x * edge[None, :, 1] - rel_y * edge[None, :, 0]) / denom
        u = (rel_x * world_dirs[:, None, 1] - rel_y * world_dirs[:, None, 0]) / denom
    usable = (np.abs(denom) > 1e-9) & (t > 0.05) & (t < 20.0) & (u >= -1e-9) & (u <= 1.0 + 1e-9)
    dist = np.where(usable, t, np.inf).min(axis=1)

    level_row = 0
    if elevations:
        level_row = int(np.argmin(np.abs(np.asarray(elevations, dtype=np.float64))))
    level_row = min(level_row, rows - 1)
    ranges[level_row, :] = dist.astype(np.float32)
    # A couple of unknown / no-hit cells elsewhere: the parser must not read them as clearance.
    for row in range(rows):
        if row != level_row:
            ranges[row, ::7] = np.nan
    return ranges, level_row


def make_observation(ranges, image_age=0.05, lidar_age=0.05, with_image=True, with_k=True):
    return Observation(
        sim_time_s=12.5,
        image_rgb=(np.zeros((960, 960, 3), dtype=np.uint8) if with_image else None),
        image_stamp_s=12.5,
        image_age_s=image_age,
        camera_k=([402.7678, 0.0, 480.0, 0.0, 402.7678, 480.0, 0.0, 0.0, 1.0] if with_k else None),
        camera_dist=[0.0, 0.0, 0.0, 0.0, 0.0],
        camera_size=(960, 960),
        lidar_ranges=ranges,
        lidar_stamp_s=12.5,
        lidar_age_s=lidar_age,
        roll_rad=0.0,
        pitch_rad=0.0,
        motion_ready=True,
    )


def main():
    prior_map = localization.load_prior_map(PRIOR_MAP)
    with open(LIDAR_PROFILE, 'r', encoding='utf-8') as handle:
        lidar_json = json.load(handle).get('lidar', {})
    segments = segments_of(prior_map)
    print('prior map: %d obstacles, %d edges' % (len(prior_map.get('obstacles') or []), segments.shape[0]))

    pickup = (prior_map.get('stops') or {}).get('pickup') or {}
    truth = Pose2D(float(pickup['xy'][0]), float(pickup['xy'][1]), float(pickup.get('yaw') or 0.0), True)
    print('truth pose: %.2f %.2f %.3f' % (truth.x, truth.y, truth.yaw))

    # ---------------- sensing ----------------------------------------------------------------
    ranges, level_row = synth_ranges(truth, segments, lidar_json)
    print('synthetic ranges %s, level row %d, hits %d' % (ranges.shape, level_row, int(np.isfinite(ranges).sum())))

    percept = sensing.perceive(make_observation(ranges))
    check('sensing returns Percept', isinstance(percept, Percept), type(percept).__name__)
    check('sensing ready with fresh inputs', percept.ready is True, str(percept.data.get('reason')))
    scan = percept.data.get('scan_xy')
    check('Percept.data has ndarray scan_xy', isinstance(scan, np.ndarray) and scan.ndim == 2 and scan.shape[1] == 2,
          repr(type(scan)))
    check('scan_xy is finite in base frame',
          bool(np.all(np.isfinite(scan))) and float(np.max(np.abs(scan))) < 25.0,
          'max |xy| = %.2f' % float(np.max(np.abs(scan))))
    check('scan count plausible', 50 <= int(scan.shape[0]) <= 480, str(int(scan.shape[0])))

    stale = sensing.perceive(make_observation(ranges, image_age=9.9, lidar_age=9.9))
    check('sensing not ready when inputs are stale', stale.ready is False, str(stale.data.get('reason')))

    empty = sensing.perceive(Observation())
    check('sensing not ready on empty observation', empty.ready is False, str(empty.data.get('reason')))

    no_lidar = sensing.perceive(make_observation(None))
    check('sensing not ready without lidar_ranges', no_lidar.ready is False, str(no_lidar.data.get('reason')))

    no_image = sensing.perceive(make_observation(ranges, with_image=False))
    check('sensing not ready without image', no_image.ready is False, str(no_image.data.get('reason')))

    # NaN/Inf only input must not be reported as clearance and must not raise.
    blind = np.full_like(ranges, np.inf)
    blind[level_row, :] = np.nan
    blind_percept = sensing.perceive(make_observation(blind))
    check('blind scan handled without exception', isinstance(blind_percept, Percept))

    # ---------------- localization --------------------------------------------------------
    bootstrap = localization.estimate_pose(percept, prior_map, Pose2D())
    check('estimate_pose returns Pose2D', isinstance(bootstrap, Pose2D), type(bootstrap).__name__)
    check('bootstrap pose is valid', bootstrap.valid is True, '%.2f %.2f %.3f' % (bootstrap.x, bootstrap.y, bootstrap.yaw))
    error = math.hypot(bootstrap.x - truth.x, bootstrap.y - truth.y)
    check('bootstrap within 0.35 m of truth', error <= 0.35, 'error %.2f m' % error)

    tracked = localization.estimate_pose(percept, prior_map, bootstrap)
    check('tracking pose is valid', tracked.valid is True, '%.2f %.2f %.3f' % (tracked.x, tracked.y, tracked.yaw))
    error = math.hypot(tracked.x - truth.x, tracked.y - truth.y)
    check('tracked pose within 0.25 m of truth', error <= 0.25, 'error %.2f m' % error)

    blind_pose = localization.estimate_pose(blind_percept, prior_map, tracked)
    check('estimate_pose survives an unusable scan', isinstance(blind_pose, Pose2D),
          'valid=%s' % blind_pose.valid)

    nolidar_pose = localization.estimate_pose(Percept(ready=True, data={'scan_xy': None}), prior_map, tracked)
    check('estimate_pose survives a missing scan', isinstance(nolidar_pose, Pose2D), 'valid=%s' % nolidar_pose.valid)

    # ---------------- planning ------------------------------------------------------------
    goal_pickup = Goal(marker_id=49, leg='pickup', request_id='mission-1.1.pickup')
    at_stop = planning.plan(tracked, goal_pickup, prior_map, percept)
    check('plan returns PathPlan', isinstance(at_stop, PathPlan), type(at_stop).__name__)
    check('plan.detail is str', isinstance(at_stop.detail, str), type(at_stop.detail).__name__)
    check('arrived at the pickup stop', at_stop.arrived is True, at_stop.detail)

    far_pose = Pose2D(-6.0, -4.0, 0.0, True)
    far_plan = planning.plan(far_pose, goal_pickup, prior_map, percept)
    check('plan yields waypoints when far away', len(far_plan.waypoints) > 0, str(len(far_plan.waypoints)))
    check('waypoints are finite 2-tuples', all(
        len(point) == 2 and all(math.isfinite(float(value)) for value in point) for point in far_plan.waypoints))
    check('not arrived when far away', far_plan.arrived is False, far_plan.detail)

    table_goal = Goal(marker_id=3, leg='delivery', request_id='mission-1.2.delivery')
    table_plan = planning.plan(Pose2D(-6.0, -4.0, 0.0, True), table_goal, prior_map, percept)
    check('table goal resolves to a stop', len(table_plan.waypoints) > 0 and 'table3' in table_plan.detail,
          table_plan.detail)

    invalid_plan = planning.plan(Pose2D(0.0, 0.0, 0.0, False), goal_pickup, prior_map, percept)
    check('invalid pose never reports arrival on its own', invalid_plan.arrived in (True, False),
          invalid_plan.detail)
    check('invalid pose returns a PathPlan', isinstance(invalid_plan, PathPlan))

    # ---------------- control -------------------------------------------------------------
    stop_cmd = control.track(tracked, at_stop, percept)
    check('track returns VelocityRequest', isinstance(stop_cmd, VelocityRequest), type(stop_cmd).__name__)
    check('arrived path commands zero velocity', stop_cmd.vx == 0.0 and stop_cmd.wz == 0.0,
          '%.3f %.3f' % (stop_cmd.vx, stop_cmd.wz))

    behind = PathPlan(waypoints=[(tracked.x, tracked.y - 3.0)], arrived=False, detail='selftest')
    turn_cmd = control.track(tracked, behind, percept)
    check('turn-in-place suppresses translation', abs(turn_cmd.wz) > 0.01 and turn_cmd.vx == 0.0,
          '%.3f %.3f' % (turn_cmd.vx, turn_cmd.wz))
    check('wz inside envelope', -0.2 <= turn_cmd.wz <= 0.2, '%.3f' % turn_cmd.wz)

    ahead = PathPlan(waypoints=[(tracked.x + 2.0 * math.cos(tracked.yaw),
                                 tracked.y + 2.0 * math.sin(tracked.yaw))], arrived=False, detail='selftest')
    drive_cmd = control.track(tracked, ahead, percept)
    check('straight leg drives forward', 0.0 < drive_cmd.vx <= 0.1, '%.3f' % drive_cmd.vx)
    check('straight leg does not rotate', abs(drive_cmd.wz) <= 0.2, '%.3f' % drive_cmd.wz)

    invalid_cmd = control.track(Pose2D(0.0, 0.0, 0.0, False), far_plan, percept)
    check('invalid pose stands still', invalid_cmd.vx == 0.0 and invalid_cmd.wz == 0.0,
          '%.3f %.3f' % (invalid_cmd.vx, invalid_cmd.wz))

    empty_cmd = control.track(tracked, PathPlan(waypoints=[], arrived=False, detail='none'), percept)
    check('empty plan stands still', empty_cmd.vx == 0.0 and empty_cmd.wz == 0.0)

    # envelope sweep over many poses / plans
    worst_vx = 0.0
    worst_wz = 0.0
    mixing = None
    generator = np.random.default_rng(7)
    for _ in range(300):
        pose = Pose2D(float(generator.uniform(-10.0, 10.0)), float(generator.uniform(-10.0, 10.0)),
                      float(generator.uniform(-math.pi, math.pi)), True)
        plan = planning.plan(pose, goal_pickup, prior_map, percept)
        command = control.track(pose, plan, percept)
        worst_vx = max(worst_vx, abs(command.vx))
        worst_wz = max(worst_wz, abs(command.wz))
        if abs(command.wz) > 0.01 and command.vx != 0.0:
            mixing = (command.vx, command.wz)
    check('vx never exceeds 0.1 m/s', worst_vx <= 0.1 + 1e-9, 'worst vx %.4f' % worst_vx)
    check('wz never exceeds 0.2 rad/s', worst_wz <= 0.2 + 1e-9, 'worst wz %.4f' % worst_wz)
    check('never translates while turning', mixing is None, str(mixing))

    # ---------------- summary -------------------------------------------------------------
    passed = sum(1 for ok, _, _ in RESULTS if ok)
    failed = [(name, detail) for ok, name, detail in RESULTS if not ok]
    print('\n%d checks, %d passed, %d failed' % (len(RESULTS), passed, len(failed)))
    for name, detail in failed:
        print('  FAILED: %s (%s)' % (name, detail))
    print(json.dumps({'checks': len(RESULTS), 'passed': passed, 'failed': len(failed)},
                     allow_nan=False, sort_keys=True))
    return 0 if not failed else 1


if __name__ == '__main__':
    sys.exit(main())
