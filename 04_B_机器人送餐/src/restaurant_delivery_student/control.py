"""Module 4/4 - control: velocity setpoint towards the next waypoint, obeying the motion envelope.

Course: the published command is clamped by contract.clamp_command(), so the logic itself must already respect
``vx in [0, 0.1] m/s`` and ``wz in [-0.2, 0.2] rad/s``, and must never mix translation with rotation: whenever
``|wz| > 0.01`` the forward speed is forced to zero (turn in place first, then drive straight).

Implementation notes
--------------------
* Bearing error drives wz only; forward speed is gated on ``|bearing| <= 0.10 rad`` (well inside the "no mixing"
  rule) so the robot straightens up before it moves.
* Approach speed follows a proportional law, ``min(0.1, 0.7 * remaining)``, which gives roughly 10 cm of travel per
  second near the goal and lets a 10 Hz tick stop within a couple of centimetres. The last 6 cm of a waypoint is
  treated as reached, which keeps us clear of setpoint chatter.
* ``path.arrived`` means planning already put us inside the docking pocket: command exactly zero and stay still.
* An untrusted pose (``pose.valid`` False) stops the robot instead of driving it on a stale estimate.
* A forward range gate (only while there is still more than 0.8 m to go) refuses to drive into a cluster that
  sensing sees right in front of the bumper. The final approach is left alone, because the docking pocket itself is
  surrounded by the table and the stop's own clearance ring.
"""
from __future__ import annotations

import math

import numpy as np

from .datatypes import PathPlan, Percept, Pose2D, VelocityRequest

# --- envelope (must match contract.py) ----------------------------------------------------------
MAX_VX = 0.1
MAX_WZ = 0.2
TURN_GATE_RAD = 0.10          # above this bearing error: rotate in place, no forward motion
TURN_ONLY_WZ_RAD = 0.01       # contract threshold that suppresses translation
TURN_GAIN = 1.30
MIN_TURN_WZ = 0.035           # below this the base barely moves, so it is treated as straight
SPEED_GAIN = 0.70
MIN_APPROACH_VX = 0.018       # keep creeping instead of stalling 30 cm out
WAYPOINT_REACHED_M = 0.06
FINAL_WAYPOINT_REACHED_M = 0.10
LOOKAHEAD_SKIP_M = 0.25       # skip waypoints this close to the robot to avoid orbiting them
FORWARD_BLOCK_M = 0.32        # bumper gate
FORWARD_GATE_MIN_REMAINING_M = 0.80

# Turn-direction hysteresis: a bearing flip smaller than this does not get to flip the turn.
TURN_SIGN_HYSTERESIS_RAD = 0.30
# Minimum consecutive ticks a REVERSED bearing must persist before it may flip the turn.
# Measured on 2026-12-07 with yaw_gain=0.5: the commanded wz sign flipped 124 times in
# 115 s (median run 0.3 s) while the base only swept 3.6 deg, i.e. it oscillated in
# place instead of turning. A one-tick flip is pose noise, not a new target side.
TURN_FLIP_HOLD_TICKS = 12
# Pulse gating for in-place rotation. Continuous wz on the diag trot gait produces a symmetric
# left-right sway whose net yaw cancels inside one gait cycle (v8: 906 positive vs 974 negative
# yaw-rate frames over 115 s, net -0.01 deg). Fire short turn bursts separated by silent ticks so
# the sway can decay and the residual heading change accumulates.
TURN_PULSE_TICKS = 3
PULSE_PERIOD_TICKS = 8
_PULSE = {'n': 0}

# Sign of the wz commanded on the previous tick (+1 / -1 / 0). Module-level on purpose: track()
# is a pure-perception function otherwise, and this is the only bit of memory it keeps.
_TURN = {'sign': 0, 'raw': 0, 'raw_n': 0}


def _wrap(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def _clamp(value: float, low: float, high: float) -> float:
    return low if value < low else (high if value > high else value)


def _clamp_velocity(vx: float, wz: float) -> VelocityRequest:
    """Enforce the envelope and the turn-in-place rule in one place."""
    wz = _clamp(float(wz), -MAX_WZ, MAX_WZ)
    vx = _clamp(float(vx), 0.0, MAX_VX)
    if abs(wz) > TURN_ONLY_WZ_RAD:
        vx = 0.0
    return VelocityRequest(vx=vx, wz=wz)


def _remember_turn(wz: float) -> None:
    """Store the sign of the wz we just commanded, so the next tick can reject a tiny flip."""
    if abs(wz) > TURN_ONLY_WZ_RAD:
        _TURN['sign'] = 1 if wz > 0.0 else -1
    else:
        _TURN['sign'] = 0


def _hold() -> VelocityRequest:
    """Stand still and forget the previous turn direction."""
    _TURN['sign'] = 0
    return VelocityRequest(vx=0.0, wz=0.0)


def _pick_waypoint(pose: Pose2D, waypoints):
    """First waypoint that is not already on top of the robot."""
    if not waypoints:
        return None, False
    last_index = len(waypoints) - 1
    for index, point in enumerate(waypoints):
        try:
            dx = float(point[0]) - pose.x
            dy = float(point[1]) - pose.y
        except (TypeError, ValueError, IndexError):
            continue
        if math.hypot(dx, dy) < LOOKAHEAD_SKIP_M and index < last_index:
            continue
        return (float(point[0]), float(point[1])), index == last_index
    try:
        return (float(waypoints[-1][0]), float(waypoints[-1][1])), True
    except (TypeError, ValueError, IndexError):
        return None, True


def _forward_clearance(percept: Percept):
    """Nearest decoded obstacle straight ahead of the bumper, or None when the scan says nothing."""
    data = percept.data if isinstance(percept, Percept) and isinstance(percept.data, dict) else {}
    scan = data.get('scan_xy')
    if not isinstance(scan, np.ndarray) or scan.ndim != 2 or scan.shape[0] == 0:
        return None
    front = (scan[:, 0] > 0.0) & (scan[:, 0] < 1.2) & (np.abs(scan[:, 1]) < 0.32)
    if not np.any(front):
        return None
    return float(np.min(scan[front, 0]))


def track(pose: Pose2D, path: PathPlan, percept: Percept) -> VelocityRequest:
    """Return the velocity setpoint for this tick."""
    pose = pose if isinstance(pose, Pose2D) else Pose2D()
    path = path if isinstance(path, PathPlan) else PathPlan()

    # Planning already declared the docking pocket reached: brake and hold.
    if bool(path.arrived):
        return _hold()

    waypoints = list(path.waypoints or [])
    if not waypoints:
        return _hold()

    # No trustworthy pose: stand still rather than drive on a stale estimate.
    if not pose.valid or not all(math.isfinite(v) for v in (pose.x, pose.y, pose.yaw)):
        return _hold()

    target, is_final = _pick_waypoint(pose, waypoints)
    if target is None:
        return _hold()

    dx = target[0] - pose.x
    dy = target[1] - pose.y
    remaining = math.hypot(dx, dy)
    reach = FINAL_WAYPOINT_REACHED_M if is_final else WAYPOINT_REACHED_M
    if remaining <= reach:
        return _hold()

    # Bearing of the target in the base frame (yaw is CCW-positive about +z).
    bearing = _wrap(math.atan2(dy, dx) - pose.yaw)

    # --- turn-direction hysteresis ------------------------------------------------------------
    # A bearing flip inside +-TURN_SIGN_HYSTERESIS_RAD is far more likely to be pose noise than a
    # real change of target side. Keep the previous rotation direction and only reuse the magnitude
    # of |bearing|; a genuine reversal (>= 0.30 rad) still flips the sign normally.
    raw_sign = 1 if bearing > 0.0 else (-1 if bearing < 0.0 else 0)
    if raw_sign != 0:
        if raw_sign == _TURN['raw']:
            _TURN['raw_n'] += 1
        else:
            _TURN['raw'] = raw_sign
            _TURN['raw_n'] = 1
    last_sign = _TURN['sign']
    if last_sign != 0 and raw_sign != 0 and raw_sign != last_sign:
        # Hold the committed turn unless the reversal survives TURN_FLIP_HOLD_TICKS.
        if _TURN['raw_n'] < TURN_FLIP_HOLD_TICKS:
            bearing = abs(bearing) * (1.0 if last_sign > 0 else -1.0)
        else:
            _TURN['raw_n'] = 0

    # --- rotation first -----------------------------------------------------------------------
    if abs(bearing) > TURN_GATE_RAD:
        _PULSE['n'] += 1
        if (_PULSE['n'] % PULSE_PERIOD_TICKS) >= TURN_PULSE_TICKS:
            # Silent tick: keep the committed direction, output no rotation and let the gait sway
            # settle before the next pulse.
            return _clamp_velocity(0.0, 0.0)
        wz = _clamp(bearing * TURN_GAIN, -MAX_WZ, MAX_WZ)
        if abs(wz) < TURN_ONLY_WZ_RAD:
            wz = math.copysign(min(MIN_TURN_WZ, MAX_WZ), bearing if bearing != 0.0 else 1.0)
        _remember_turn(wz)
        return _clamp_velocity(0.0, wz)

    # --- then translation ---------------------------------------------------------------------
    vx = min(MAX_VX, SPEED_GAIN * remaining)
    # Bleed speed off as the heading error grows inside the gate, so we do not cut corners.
    vx *= max(0.35, 1.0 - abs(bearing) / TURN_GATE_RAD * 0.6)
    # Never overshoot the remaining distance within one tick.
    vx = min(vx, max(MIN_APPROACH_VX, remaining / 2.0)) if remaining > 0.12 else min(vx, remaining / 1.5)
    vx = _clamp(vx, 0.0, MAX_VX)

    if remaining > FORWARD_GATE_MIN_REMAINING_M:
        clearance = _forward_clearance(percept)
        if clearance is not None and clearance < FORWARD_BLOCK_M:
            return _hold()

    _remember_turn(0.0)
    return _clamp_velocity(vx, 0.0)
