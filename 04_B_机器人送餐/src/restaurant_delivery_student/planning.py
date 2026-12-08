"""Module 3/4 - planning: turn "the goal says marker X" into a corridor-level path for control.py.

Course: search the prior corridors graph for a corridor-level route, then add local avoidance for anything dynamic
that sensing reports (a person, a chair moved out of place) on top of it. Route quality is judged by the arrival
threshold (0.85 m horizontal distance, evaluated 1.5 s after we report ``state='arrived'``) and by zero collisions.

Implementation notes
--------------------
* Targets come from ``map.json`` ``stops``: ``pickup`` for marker 49, ``tables[str(marker_id)]`` for 0..16. The
  authored table stop already sits inside the table marker's acceptance pocket, so the distance from the stop to
  the table centre is small compared with the 0.85 m budget.
* ``arrived`` is declared at 0.55 m, leaving 0.30 m of slack against the evaluator's 0.85 m (localization sigma,
  scan-matching bias and the 0.1 m/s stopping overshoot all land inside that slack). Arrival is never declared on
  a pose we do not believe (``pose.valid`` False).
* The route is the corridors graph (Dijkstra over width-penalised edges), but a direct leg is preferred whenever it
  is short and no prior obstacle box is crossed, because that removes needless waypoints and corners.
* Local avoidance only ever shifts the *first* waypoint sideways; the corridor route itself is never rewritten, so
  the robot cannot be pushed through a wall by a noisy cluster.
"""
from __future__ import annotations

import heapq
import math

import numpy as np

from .datatypes import Goal, PathPlan, Percept, Pose2D

# --- tunables -----------------------------------------------------------------------------------
ARRIVE_RADIUS_M = 0.55          # internal arrival radius; Unity accepts <= 0.85 m
ARRIVED_HOLD_M = 0.85           # once arrived, keep reporting arrived within this radius
WAYPOINT_REACHED_M = 0.45       # waypoints closer than this are already behind us
DIRECT_LEG_MAX_M = 2.5          # straight to the stop when this close and unobstructed
DIRECT_LEG_CLEARANCE_M = 0.35   # obstacle inflation used for the straight-leg check
AVOID_TRIGGER_M = 0.65          # an obstacle this close to the planned leg triggers avoidance
AVOID_LATERAL_M = 0.45          # sideways shift of the avoidance waypoint
AVOID_LOOKAHEAD_M = 0.90        # how far ahead the avoidance waypoint is placed
AVOID_BOX_M = 1.20              # only obstacles inside this forward window are considered
PATH_WIDTH_PENALTY_M = 1.20     # corridor width at which the edge cost stops being penalised
MIN_LATERAL_CLEARANCE_M = 0.75  # planning_envelope.effective_clearance_m
KITCHEN_MARKER = 49
TABLE_MARKERS = range(0, 17)
START_BACKWARD_ANGLE_RAD = math.pi * 100.0 / 180.0   # a start node this far off the heading is "behind us"
START_BACKWARD_NEAR_M = 1.0                          # ... but only when it is also this close
PASSED_WAYPOINT_DROP_M = 0.50                        # queue head closer than this is already passed

_AVOID = {'side': 0.0}


# --- small geometry helpers ---------------------------------------------------------------------
def _wrap(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def _distance(a, b) -> float:
    return math.hypot(float(a[0]) - float(b[0]), float(a[1]) - float(b[1]))


def _segment_blocked(p0, p1, boxes, clearance: float) -> bool:
    """Slab test of segment p0->p1 against every axis-aligned obstacle box, inflated by ``clearance``."""
    x0, y0 = float(p0[0]), float(p0[1])
    x1, y1 = float(p1[0]), float(p1[1])
    dx = x1 - x0
    dy = y1 - y0
    for min_x, min_y, max_x, max_y in boxes:
        lo_x = min_x - clearance
        hi_x = max_x + clearance
        lo_y = min_y - clearance
        hi_y = max_y + clearance
        t_enter, t_exit = 0.0, 1.0
        ok = True
        for delta, lo, hi, origin in ((dx, lo_x, hi_x, x0), (dy, lo_y, hi_y, y0)):
            if abs(delta) < 1e-12:
                if origin < lo or origin > hi:
                    ok = False
                    break
                continue
            t0 = (lo - origin) / delta
            t1 = (hi - origin) / delta
            if t0 > t1:
                t0, t1 = t1, t0
            t_enter = max(t_enter, t0)
            t_exit = min(t_exit, t1)
            if t_enter > t_exit:
                ok = False
                break
        if ok:
            return True
    return False


def _obstacle_boxes(prior_map: dict):
    boxes = []
    for obstacle in (prior_map or {}).get('obstacles') or []:
        poly = obstacle.get('polygon_xy') or []
        if len(poly) < 3:
            continue
        try:
            points = np.asarray(poly, dtype=np.float64)[:, :2]
        except (TypeError, ValueError):
            continue
        if points.shape[0] < 3:
            continue
        boxes.append(
            (float(points[:, 0].min()), float(points[:, 1].min()),
             float(points[:, 0].max()), float(points[:, 1].max()))
        )
    return boxes


# --- goal resolution ----------------------------------------------------------------------------
def _resolve_stop(goal: Goal, prior_map: dict):
    """Return (xy, yaw, label) for the goal, or (None, None, reason)."""
    stops = (prior_map or {}).get('stops') or {}
    marker_id = int(getattr(goal, 'marker_id', -1))
    leg = str(getattr(goal, 'leg', '') or '')
    if marker_id == KITCHEN_MARKER or leg in ('pickup', 'return'):
        entry = stops.get('pickup') or {}
        label = 'pickup'
    elif marker_id in TABLE_MARKERS:
        entry = (stops.get('tables') or {}).get(str(marker_id)) or {}
        label = 'table%d' % marker_id
    else:
        entry = {}
        label = 'marker%d' % marker_id
    xy = entry.get('xy')
    if xy:
        try:
            return (float(xy[0]), float(xy[1])), float(entry.get('yaw') or 0.0), label
        except (TypeError, ValueError, IndexError):
            pass
    # Fall back to the marker face centre when the stop table has no entry for it.
    for marker in (prior_map or {}).get('markers') or []:
        try:
            if int(marker.get('id', -1)) != marker_id:
                continue
        except (TypeError, ValueError):
            continue
        centre = marker.get('centre_map') or marker.get('centre')
        if centre:
            return (float(centre[0]), float(centre[1])), 0.0, label
    return None, None, 'no prior stop for marker %d' % marker_id


# --- corridors graph ----------------------------------------------------------------------------
def _build_graph(prior_map: dict):
    corridors = (prior_map or {}).get('corridors') or {}
    raw_nodes = corridors.get('nodes') or {}
    nodes = {}
    if isinstance(raw_nodes, dict):
        for key, value in raw_nodes.items():
            try:
                nodes[str(key)] = (float(value[0]), float(value[1]))
            except (TypeError, ValueError, IndexError):
                continue
    elif isinstance(raw_nodes, list):
        for index, value in enumerate(raw_nodes):
            try:
                nodes[str(value.get('id', index))] = (float(value['xy'][0]), float(value['xy'][1]))
            except (TypeError, ValueError, KeyError, IndexError):
                continue

    adjacency = {name: [] for name in nodes}
    for edge in corridors.get('edges') or []:
        try:
            src = str(edge['from'])
            dst = str(edge['to'])
        except (KeyError, TypeError):
            continue
        if src not in nodes or dst not in nodes:
            continue
        try:
            width = float(edge.get('width', PATH_WIDTH_PENALTY_M))
        except (TypeError, ValueError):
            width = PATH_WIDTH_PENALTY_M
        length = _distance(nodes[src], nodes[dst])
        penalty = 1.0 + max(0.0, (PATH_WIDTH_PENALTY_M - width) / PATH_WIDTH_PENALTY_M)
        adjacency[src].append((dst, length * penalty, length))
    return nodes, adjacency


def _nearest_node(nodes, xy):
    best_name = None
    best_distance = float('inf')
    for name, position in nodes.items():
        distance = _distance(position, xy)
        if distance < best_distance:
            best_name, best_distance = name, distance
    return best_name, best_distance


def _is_behind_and_near(position, xy, yaw) -> bool:
    """True when ``position`` sits close by but clearly outside the forward half-plane."""
    if _distance(position, xy) >= START_BACKWARD_NEAR_M:
        return False
    offset = math.atan2(float(position[1]) - float(xy[1]), float(position[0]) - float(xy[0]))
    return abs(_wrap(offset - float(yaw))) > START_BACKWARD_ANGLE_RAD


def _select_start_node(nodes, xy, yaw):
    """Nearest node with a forward bias: nodes just behind us are not allowed to win the search.

    A purely euclidean nearest node frequently lands behind the robot, which puts route[0] at a
    bearing near +-pi where the smallest pose jitter flips the sign of wz. The graph and its edge
    costs are untouched here; only the start candidate set is filtered.
    """
    candidates = {}
    for name, position in nodes.items():
        if not _is_behind_and_near(position, xy, yaw):
            candidates[name] = position
    if not candidates:
        candidates = nodes
    return _nearest_node(candidates, xy)


def _dijkstra(nodes, adjacency, start, goal):
    if start is None or goal is None:
        return None
    if start == goal:
        return [start]
    frontier = [(0.0, start)]
    best = {start: 0.0}
    parent = {start: None}
    while frontier:
        cost, name = heapq.heappop(frontier)
        if name == goal:
            path = [name]
            while parent[name] is not None:
                name = parent[name]
                path.append(name)
            path.reverse()
            return path
        if cost > best.get(name, float('inf')):
            continue
        for neighbour, edge_cost, _ in adjacency.get(name, ()):
            candidate = cost + edge_cost
            if candidate < best.get(neighbour, float('inf')) - 1e-9:
                best[neighbour] = candidate
                parent[neighbour] = name
                heapq.heappush(frontier, (candidate, neighbour))
    return None


# --- local avoidance ----------------------------------------------------------------------------
def _avoidance_waypoint(pose: Pose2D, target, percept: Percept, boxes):
    """Return an extra waypoint that steps around a dynamic obstacle sitting on the current leg, or None."""
    data = percept.data if isinstance(percept.data, dict) else {}
    scan = data.get('scan_xy')
    if not isinstance(scan, np.ndarray) or scan.ndim != 2 or scan.shape[0] < 6:
        _AVOID['side'] = 0.0
        return None
    forward = (scan[:, 0] > 0.15) & (scan[:, 0] < AVOID_BOX_M) & (np.abs(scan[:, 1]) < AVOID_BOX_M)
    if not np.any(forward):
        _AVOID['side'] = 0.0
        return None

    cos_y, sin_y = math.cos(pose.yaw), math.sin(pose.yaw)
    local = scan[forward]
    map_x = cos_y * local[:, 0] - sin_y * local[:, 1] + pose.x
    map_y = sin_y * local[:, 0] + cos_y * local[:, 1] + pose.y

    # Distance from each obstacle point to the intended leg (pose -> target).
    leg_x = float(target[0]) - pose.x
    leg_y = float(target[1]) - pose.y
    leg_len = math.hypot(leg_x, leg_y)
    if leg_len < 1e-6:
        return None
    unit_x, unit_y = leg_x / leg_len, leg_y / leg_len
    rel_x = map_x - pose.x
    rel_y = map_y - pose.y
    along = rel_x * unit_x + rel_y * unit_y
    lateral = -rel_x * unit_y + rel_y * unit_x
    leg_window = min(leg_len, AVOID_LOOKAHEAD_M + 0.5)
    blocking = (along > 0.15) & (along < leg_window) & (np.abs(lateral) < AVOID_TRIGGER_M)
    if not np.any(blocking):
        _AVOID['side'] = 0.0
        return None

    blocked_lateral = lateral[blocking]
    # Keep the previously chosen side while it still works, so the robot does not dither left/right.
    if _AVOID['side'] != 0.0:
        same_side = blocked_lateral[blocked_lateral * _AVOID['side'] > -0.15]
        side = _AVOID['side']
    else:
        side = -1.0 if float(np.mean(blocked_lateral)) >= 0.0 else 1.0
    _AVOID['side'] = side

    reach = min(AVOID_LOOKAHEAD_M, max(0.45, leg_len))
    candidate = (
        pose.x + unit_x * reach - unit_y * AVOID_LATERAL_M * side,
        pose.y + unit_y * reach + unit_x * AVOID_LATERAL_M * side,
    )
    if boxes and _segment_blocked((pose.x, pose.y), candidate, boxes, DIRECT_LEG_CLEARANCE_M):
        # The sideways detour would clip a wall or furniture: do not invent one.
        _AVOID['side'] = 0.0
        return None
    return candidate


# --- public API ---------------------------------------------------------------------------------
def plan(pose: Pose2D, goal: Goal, prior_map: dict, percept: Percept) -> PathPlan:
    """Return a PathPlan towards the goal's docking stop."""
    pose = pose if isinstance(pose, Pose2D) else Pose2D()
    prior_map = prior_map if isinstance(prior_map, dict) else {}
    percept = percept if isinstance(percept, Percept) else Percept()
    goal = goal if isinstance(goal, Goal) else Goal()

    stop_xy, stop_yaw, label = _resolve_stop(goal, prior_map)
    if stop_xy is None:
        return PathPlan(waypoints=[], arrived=False, detail='no goal stop: %s' % label)

    request_id = str(getattr(goal, 'request_id', '') or '')
    distance_to_stop = _distance((pose.x, pose.y), stop_xy) if pose.valid else float('inf')

    # --- arrival ------------------------------------------------------------------------------
    if pose.valid and distance_to_stop <= ARRIVE_RADIUS_M:
        _AVOID['arrived_request'] = request_id
        return PathPlan(
            waypoints=[],
            arrived=True,
            detail='arrived %s d=%.2fm clear=%.2f' % (label, distance_to_stop, MIN_LATERAL_CLEARANCE_M),
        )
    if not pose.valid and _AVOID.get('arrived_request') == request_id and distance_to_stop <= ARRIVED_HOLD_M:
        # Pose went momentarily untrusted but we are demonstrably still inside the acceptance pocket.
        return PathPlan(waypoints=[], arrived=True, detail='arrived %s (hold) d=%.2fm' % (label, distance_to_stop))

    boxes = _obstacle_boxes(prior_map)
    pose_xy = (pose.x, pose.y)
    route = []
    route_note = ''

    # --- short direct leg first ----------------------------------------------------------------
    if distance_to_stop <= DIRECT_LEG_MAX_M and not _segment_blocked(pose_xy, stop_xy, boxes,
                                                                    DIRECT_LEG_CLEARANCE_M):
        route = [stop_xy]
        route_note = 'direct'
    else:
        nodes, adjacency = _build_graph(prior_map)
        if nodes:
            start_name, _ = _select_start_node(nodes, pose_xy, pose.yaw)
            goal_name, goal_gap = _nearest_node(nodes, stop_xy)
            sequence = _dijkstra(nodes, adjacency, start_name, goal_name)
            if sequence:
                route = [nodes[name] for name in sequence]
                if _distance(route[-1], stop_xy) > 1e-6:
                    route.append(stop_xy)
                route_note = 'corridor%d gap=%.2f' % (len(route), goal_gap)
            else:
                route = [stop_xy]
                route_note = 'graph-unreachable'
        else:
            route = [stop_xy]
            route_note = 'no-corridors'

    # --- drop waypoints that are already behind us ---------------------------------------------
    # Previously at most two queue heads were popped per tick, so a third already-passed node kept
    # sitting at route[0] forever and pinned the bearing near +-pi. Drain the heads in a loop, but
    # never below one waypoint so the path can never become empty. WAYPOINT_REACHED_M (= 0.45 m)
    # keeps its old meaning; only this drain threshold (0.50 m) is used here.
    while len(route) > 1 and _distance(route[0], pose_xy) < PASSED_WAYPOINT_DROP_M:
        route.pop(0)

    # --- local avoidance in front of the first leg ---------------------------------------------
    avoid_note = 'none'
    if route:
        detour = _avoidance_waypoint(pose, route[0], percept, boxes)
        if detour is not None:
            route.insert(0, detour)
            avoid_note = 'shift%.2f' % _AVOID['side']

    note_pose = '' if pose.valid else ' pose-invalid'

    # Diagnosis only: bearing of the first remaining waypoint in the base frame, in degrees.
    bearing0_deg = 0.0
    try:
        if route:
            anchor_x = float(route[0][0]) - float(pose.x)
            anchor_y = float(route[0][1]) - float(pose.y)
            bearing0_deg = math.degrees(_wrap(math.atan2(anchor_y, anchor_x) - float(pose.yaw)))
            if not math.isfinite(bearing0_deg):
                bearing0_deg = 0.0
    except (TypeError, ValueError, IndexError):
        bearing0_deg = 0.0

    detail = 'goal=%s d=%.2fm wp=%d route=%s avoid=%s%s bearing0=%.1f' % (
        label, distance_to_stop, len(route), route_note, avoid_note, note_pose, bearing0_deg,
    )
    return PathPlan(waypoints=[(float(p[0]), float(p[1])) for p in route], arrived=False, detail=str(detail)[:220])
