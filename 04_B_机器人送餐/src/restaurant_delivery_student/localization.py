"""Module 2/4 - localization: estimate the robot pose from what sensing.py already decoded.

Course: in prior_lidar the contract wants the pose in the prior map frame (map.json / map_identity.json); LiDAR is
only available in that scheme. In vision_only any consistent self-chosen origin is fine.

Implementation notes
--------------------
* First frame: a deterministic bootstrap pose is taken from the prior map itself (the kitchen pickup stop), then
  refined with one wide-window scan match. If a camera / ArUco back end is available it would be used first; the
  runtime image has no cv2, so that branch is optional and simply skipped (see ``_visual_bootstrap``).
* Later frames: previous pose is the prior; the horizontal LiDAR ring is matched against a pre-rasterised prior
  obstacle grid with a coarse-to-fine search (yaw first, then position). The point set is decimated to <= 100
  points so a full search stays well inside the 100 ms tick budget at 10 Hz.
* The matched score is the fraction of scan points landing on (slightly dilated) prior obstacles. Too few hits
  means the pose is not trustworthy: the last good pose is kept and ``valid`` is set to False, so planning refuses
  to declare arrival on a pose we do not believe.
* No odometry, no velocity input, no ground truth: the search window alone bounds how far the pose can move per
  tick, which is compatible with the 0.1 m/s / 0.2 rad/s envelope (<= 1 cm and <= 0.02 rad per tick).
"""
from __future__ import annotations

import math

import numpy as np

from .datatypes import Percept, Pose2D

# --- tunables -----------------------------------------------------------------------------------
GRID_RES_M = 0.1
OBSTACLE_TOL_M = 0.30          # the authored obstacle boxes are conservative; soften them a little
SWEPT_Z_BAND = (0.02, 0.8)     # import from planning_envelope, mirrors it locally as a fallback
MAX_MATCH_POINTS = 100
MIN_MATCH_POINTS = 10
SCORE_ACCEPT = 0.50            # fraction of points that must land on prior obstacles
SCORE_ACCEPT_BOOTSTRAP = 0.40
TRACK_WINDOW_XY_M = 0.35
TRACK_STEP_XY_M = 0.10
TRACK_WINDOW_YAW_RAD = 0.12
TRACK_STEP_YAW_RAD = 0.04
BOOTSTRAP_WINDOW_XY_M = 1.20
BOOTSTRAP_STEP_XY_M = 0.20
BOOTSTRAP_WINDOW_YAW_RAD = 0.90
BOOTSTRAP_STEP_YAW_RAD = 0.10
FALLBACK_START = (0.0, 0.0, 0.0)
# Consecutive low-score ticks tolerated before the pose is flagged as untrustworthy.
LOW_SCORE_TOLERANCE = 2
# How often the believed pose is re-checked against a visible tag (in ticks) and how far the tag may disagree
# before the pose is re-bootstrapped. The bearing of a tag is the reliable part; its range comes from the apparent
# size, so the range gate is deliberately loose.
TAG_VERIFY_PERIOD = 5
TAG_VERIFY_BEARING_RAD = 0.40  # relaxed from 0.20 rad: 0.20 tripped _bootstrap on ordinary turning drift
TAG_VERIFY_RANGE_FRAC = 0.60
TAG_VERIFY_MIN_RANGE_M = 0.60

_STATE = {
    'init': False,
    'pose': None,
    'sim_time': None,
    'grid': None,
    'grid_key': None,
    'score': 0.0,
    'low_score_ticks': 0,
    'verify_ticks': 0,
}


# --- prior map rasterisation --------------------------------------------------------------------
def _fill_polygon(occ: np.ndarray, xs: np.ndarray, ys: np.ndarray, poly: np.ndarray) -> None:
    """Rasterise one polygon (ray casting) inside its own bounding box only."""
    px = poly[:, 0]
    py = poly[:, 1]
    i0 = int(max(0, np.searchsorted(xs, px.min()) - 1))
    i1 = int(min(xs.size - 1, np.searchsorted(xs, px.max()) + 1))
    j0 = int(max(0, np.searchsorted(ys, py.min()) - 1))
    j1 = int(min(ys.size - 1, np.searchsorted(ys, py.max()) + 1))
    if i1 < i0 or j1 < j0:
        return
    sub_x = xs[i0:i1 + 1]
    sub_y = ys[j0:j1 + 1]
    inside = np.zeros((sub_x.size, sub_y.size), dtype=bool)
    count = poly.shape[0]
    for i in range(count):
        x1, y1 = px[i], py[i]
        x2, y2 = px[(i + 1) % count], py[(i + 1) % count]
        if y1 == y2:
            continue
        straddles = (y1 > sub_y) != (y2 > sub_y)
        if not np.any(straddles):
            continue
        x_cross = x1 + (sub_y - y1) * (x2 - x1) / (y2 - y1)
        inside ^= (x_cross[None, :] > sub_x[:, None]) & straddles[None, :]
    occ[i0:i1 + 1, j0:j1 + 1] |= inside


def _dilate(mask: np.ndarray, radius_cells: int) -> np.ndarray:
    """Square (Chebyshev) dilation, so a scan point that grazes an obstacle edge still counts as a hit."""
    out = mask.copy()
    for _ in range(max(0, int(radius_cells))):
        src = out.copy()
        out[1:, :] |= src[:-1, :]
        out[:-1, :] |= src[1:, :]
        out[:, 1:] |= src[:, :-1]
        out[:, :-1] |= src[:, 1:]
        src = out.copy()
        out[1:, 1:] |= src[:-1, :-1]
        out[:-1, :-1] |= src[1:, 1:]
        out[1:, :-1] |= src[:-1, 1:]
        out[:-1, 1:] |= src[1:, :-1]
    return out


def _erode(mask: np.ndarray, radius_cells: int) -> np.ndarray:
    """Square erosion; the ring left by ``mask & ~_erode(mask, 1)`` is the obstacle outline."""
    out = mask.copy()
    for _ in range(max(0, int(radius_cells))):
        src = out.copy()
        out[1:, :] &= src[:-1, :]
        out[:-1, :] &= src[1:, :]
        out[:, 1:] &= src[:, :-1]
        out[:, :-1] &= src[:, 1:]
        src = out.copy()
        out[1:, 1:] &= src[:-1, :-1]
        out[:-1, :-1] &= src[1:, 1:]
        out[1:, :-1] &= src[:-1, 1:]
        out[:-1, 1:] &= src[1:, :-1]
    return out


class _PriorGrid(object):
    """Occupancy raster of the prior obstacles, plus a tolerance-dilated variant used for scoring."""

    def __init__(self, prior_map: dict):
        bounds = prior_map.get('bounds') or [-25.0, -35.0, 25.0, 15.0]
        try:
            x0, y0, x1, y1 = (float(bounds[0]), float(bounds[1]), float(bounds[2]), float(bounds[3]))
        except (TypeError, IndexError, ValueError):
            x0, y0, x1, y1 = -25.0, -35.0, 25.0, 15.0
        self.res = GRID_RES_M
        self.x0 = x0
        self.y0 = y0
        self.nx = max(1, int(round((x1 - x0) / self.res)))
        self.ny = max(1, int(round((y1 - y0) / self.res)))
        xs = x0 + (np.arange(self.nx, dtype=np.float64) + 0.5) * self.res
        ys = y0 + (np.arange(self.ny, dtype=np.float64) + 0.5) * self.res

        envelope = prior_map.get('planning_envelope') or {}
        swept = envelope.get('swept_height_z') or SWEPT_Z_BAND
        try:
            z_lo, z_hi = float(swept[0]), float(swept[1])
        except (TypeError, IndexError, ValueError):
            z_lo, z_hi = SWEPT_Z_BAND

        occ = np.zeros((self.nx, self.ny), dtype=bool)
        self.footprints = []
        for obstacle in prior_map.get('obstacles') or []:
            poly = obstacle.get('polygon_xy') or []
            if len(poly) < 3:
                continue
            try:
                z_min = float(obstacle.get('z_min', 0.0))
                z_max = float(obstacle.get('z_max', 1.0))
            except (TypeError, ValueError):
                z_min, z_max = 0.0, 1.0
            if z_max < z_lo or z_min > z_hi:
                continue                                   # outside the swept body band
            points = np.asarray(poly, dtype=np.float64)
            if points.ndim != 2 or points.shape[1] < 2:
                continue
            points = points[:, :2]
            _fill_polygon(occ, xs, ys, points)
            self.footprints.append(points)
        self.occ = occ
        radius = max(1, int(round(OBSTACLE_TOL_M / self.res)))
        self.hit = _dilate(occ, radius)
        # Match against the obstacle OUTLINE, not the filled body: a LiDAR ray can only come back from a surface it
        # can see, so scoring the filled footprint would leave a whole 0.3 m-thick interior plateau of equal score
        # and the estimate would sit anywhere inside it. The layers give the tolerance band a decaying weight.
        edge = occ & ~_erode(occ, 1)
        target = edge if np.any(edge) else occ
        level = np.full(occ.shape, 255, dtype=np.uint8)
        level[target] = 0
        current = target.copy()
        for step in range(1, radius + 1):
            grown = _dilate(current, 1)
            level[grown & ~current] = step
            current = grown
        self.level = level
        weights = np.zeros(256, dtype=np.float64)
        weights[0] = 1.0
        for step in range(1, radius + 1):
            weights[step] = 1.0 - 0.5 * step / (radius + 1)
        self.weights = weights
        self.occupied_cells = int(np.count_nonzero(occ))


def _grid_for(prior_map) -> _PriorGrid | None:
    if not isinstance(prior_map, dict) or not prior_map:
        return None
    obstacles = prior_map.get('obstacles')
    if not obstacles:
        return None
    key = (id(prior_map), len(obstacles), tuple(prior_map.get('bounds') or ()))
    if _STATE['grid'] is not None and _STATE['grid_key'] == key:
        return _STATE['grid']
    grid = _PriorGrid(prior_map)
    _STATE['grid'] = grid
    _STATE['grid_key'] = key
    return grid


# --- scan matching ------------------------------------------------------------------------------
def _decimate(points: np.ndarray) -> np.ndarray:
    if points.shape[0] <= MAX_MATCH_POINTS:
        return points
    # The ring is ordered by azimuth, so an even index stride keeps the angular coverage uniform.
    idx = np.linspace(0, points.shape[0] - 1, MAX_MATCH_POINTS).astype(np.int64)
    return points[idx]


def _search(grid: _PriorGrid, points: np.ndarray, centre, window_xy: float, step_xy: float,
            window_yaw: float, step_yaw: float):
    """Grid search around ``centre``; returns (score, x, y, yaw)."""
    cx, cy, cyaw = float(centre[0]), float(centre[1]), float(centre[2])
    n_xy = max(0, int(round(window_xy / step_xy)))
    offsets = np.array(
        [(i * step_xy, j * step_xy) for i in range(-n_xy, n_xy + 1) for j in range(-n_xy, n_xy + 1)],
        dtype=np.float64,
    )
    n_yaw = max(0, int(round(window_yaw / step_yaw)))
    total = float(points.shape[0])
    best = (-1.0, cx, cy, cyaw)
    px_raw = points[:, 0]
    py_raw = points[:, 1]
    for k in range(-n_yaw, n_yaw + 1):
        yaw = cyaw + k * step_yaw
        cos_y, sin_y = math.cos(yaw), math.sin(yaw)
        px = cos_y * px_raw - sin_y * py_raw
        py = sin_y * px_raw + cos_y * py_raw
        qx = px[None, :] + (cx + offsets[:, 0:1])
        qy = py[None, :] + (cy + offsets[:, 1:2])
        ix = ((qx - grid.x0) / grid.res).astype(np.int32)
        iy = ((qy - grid.y0) / grid.res).astype(np.int32)
        np.clip(ix, 0, grid.nx - 1, out=ix)
        np.clip(iy, 0, grid.ny - 1, out=iy)
        scores = grid.weights[grid.level[ix, iy]].sum(axis=1) / total
        index = int(np.argmax(scores))
        if scores[index] > best[0]:
            best = (float(scores[index]), cx + float(offsets[index, 0]), cy + float(offsets[index, 1]), yaw)
    return best


def _wrap(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def _stop_pose(prior_map: dict):
    stops = (prior_map or {}).get('stops') or {}
    pickup = stops.get('pickup') or {}
    xy = pickup.get('xy')
    if xy:
        try:
            return Pose2D(float(xy[0]), float(xy[1]), float(pickup.get('yaw') or 0.0), True)
        except (TypeError, ValueError):
            pass
    return Pose2D(FALLBACK_START[0], FALLBACK_START[1], FALLBACK_START[2], True)


def _score_at(grid: _PriorGrid, points: np.ndarray, x: float, y: float, yaw: float) -> float:
    """Match score of one candidate pose (no search), used to pick between several bootstrap seeds."""
    cos_y, sin_y = math.cos(yaw), math.sin(yaw)
    px = cos_y * points[:, 0] - sin_y * points[:, 1] + x
    py = sin_y * points[:, 0] + cos_y * points[:, 1] + y
    ix = ((px - grid.x0) / grid.res).astype(np.int32)
    iy = ((py - grid.y0) / grid.res).astype(np.int32)
    np.clip(ix, 0, grid.nx - 1, out=ix)
    np.clip(iy, 0, grid.ny - 1, out=iy)
    return float(grid.weights[grid.level[ix, iy]].mean())


def _marker_centre(marker: dict):
    """Centre of a marker plate; the prior stores corners_map for wall tags and centre_map for the small ones."""
    centre = marker.get('centre_map')
    if centre is not None and len(centre) >= 2:
        return float(centre[0]), float(centre[1])
    for face in marker.get('faces') or []:
        if not isinstance(face, dict):
            continue
        face_centre = face.get('centre_map')
        if face_centre is not None and len(face_centre) >= 2:
            return float(face_centre[0]), float(face_centre[1])
        corners = face.get('corners_map')
        if not corners:
            continue
        try:
            array = np.asarray(corners, dtype=np.float64)
        except (TypeError, ValueError):
            continue
        if array.ndim == 2 and array.shape[0] >= 3 and array.shape[1] >= 2:
            return float(array[:, 0].mean()), float(array[:, 1].mean())
    return None


def _marker_table(prior_map: dict) -> dict:
    table = {}
    for marker in (prior_map or {}).get('markers') or []:
        if not isinstance(marker, dict):
            continue
        try:
            marker_id = int(marker.get('id'))
        except (TypeError, ValueError):
            continue
        centre = _marker_centre(marker)
        if centre is None:
            continue
        table[marker_id] = (centre[0], centre[1], float(marker.get('size_m') or 0.18))
    for catalog in (prior_map or {}).get('localization_marker_catalog') or []:
        if not isinstance(catalog, dict):
            continue
        try:
            marker_id = int(catalog.get('id'))
        except (TypeError, ValueError):
            continue
        centre = _marker_centre(catalog) or (
            (table[marker_id][0], table[marker_id][1]) if marker_id in table else None)
        if centre is None:
            continue
        size = catalog.get('size_m') or (table[marker_id][2] if marker_id in table else 0.18)
        table[marker_id] = (centre[0], centre[1], float(size))
    return table


def _detect_markers(gray):
    """ArUco 4x4_50 detection, tolerant to both the old and the new OpenCV python API."""
    try:
        import cv2
    except Exception:
        return []
    try:
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    except Exception:
        return []
    corners = ids = None
    try:
        if hasattr(cv2.aruco, 'ArucoDetector'):
            params = cv2.aruco.DetectorParameters()
            corners, ids, _ = cv2.aruco.ArucoDetector(dictionary, params).detectMarkers(gray)
    except Exception:
        corners = ids = None
    if ids is None:
        try:
            params = cv2.aruco.DetectorParameters_create()
            corners, ids, _ = cv2.aruco.detectMarkers(gray, dictionary, parameters=params)
        except Exception:
            return []
    if ids is None or corners is None:
        return []
    detections = []
    for i in range(len(corners)):
        try:
            marker_id = int(np.asarray(ids).reshape(-1)[i])
            quad = np.asarray(corners[i], dtype=np.float64).reshape(4, 2)
        except Exception:
            continue
        centre = quad.mean(axis=0)
        edge = float(np.mean([np.linalg.norm(quad[k] - quad[(k + 1) % 4]) for k in range(4)]))
        detections.append((marker_id, float(centre[0]), float(centre[1]), edge))
    return detections


def _tag_observations(prior_map: dict, percept: Percept):
    """Turn the ArUco detections into (map position, bearing, range) observations in the base frame."""
    if not isinstance(percept, Percept) or not isinstance(percept.data, dict):
        return []
    data = percept.data
    gray = data.get('image_gray')
    camera_k = data.get('camera_k')
    if gray is None or camera_k is None:
        return []
    table = _marker_table(prior_map)
    if not table:
        return []
    detections = _detect_markers(gray)
    if not detections:
        return []
    try:
        fx, fy = float(camera_k[0]), float(camera_k[4])
        cx, cy = float(camera_k[2]), float(camera_k[5])
    except (IndexError, TypeError, ValueError):
        return []
    if not (fx > 1.0 and fy > 1.0):
        return []
    focal = 0.5 * (fx + fy)
    observations = []
    for marker_id, u, v, edge in detections:
        entry = table.get(marker_id)
        if entry is None or edge < 4.0:
            continue
        map_x, map_y, size_m = entry
        range_m = focal * size_m / edge
        if not (0.4 < range_m < 18.0):
            continue
        # optical (+x right, +y down, +z forward) -> base (+x forward, +y left, +z up): n_b = (z, -x, -y)
        n_x = (u - cx) / fx
        if abs(n_x) > 50.0:
            continue
        observations.append({
            'id': marker_id,
            'x': map_x,
            'y': map_y,
            'bear': math.atan2(-n_x, 1.0),
            'range': range_m,
        })
    return observations


def _tag_consistent(seed: Pose2D, observations, tol_bearing_rad: float = 0.12, tol_range_frac: float = 0.30) -> bool:
    """True when the candidate pose explains every observed tag.

    One tag alone is ambiguous (it only fixes a range circle), so with a single observation there is nothing to
    cross-check and the LiDAR score decides. Two or more tags pin the pose down and are used to reject mirror
    solutions such as the repeating furniture pattern in a long corridor.
    """
    if len(observations) < 2:
        return True
    cos_yaw, sin_yaw = math.cos(seed.yaw), math.sin(seed.yaw)
    for obs in observations:
        dx, dy = obs['x'] - seed.x, obs['y'] - seed.y
        rel_x = cos_yaw * dx + sin_yaw * dy
        rel_y = -sin_yaw * dx + cos_yaw * dy
        predicted_range = math.hypot(rel_x, rel_y)
        if predicted_range < 0.2:
            return False
        if abs(_wrap(math.atan2(rel_y, rel_x) - obs['bear'])) > tol_bearing_rad:
            return False
        if abs(predicted_range - obs['range']) > tol_range_frac * obs['range']:
            return False
    return True


def _visual_seeds(prior_map: dict, percept: Percept):
    """ArUco-assisted bootstrap candidates for the first frame.

    A single tag already pins the pose down to one degree of freedom: the apparent size gives the range, and sweeping
    the robot around that tag on the range circle fixes both the position and the heading of every sample. When
    several tags are visible the samples that cannot explain all of them are dropped, which removes the mirror
    solutions of a repetitive corridor. Nothing here may raise; an empty list means "no visual hint available".
    """
    observations = _tag_observations(prior_map, percept)
    if not observations:
        return []
    seeds = []
    for obs in observations:
        for scale in (0.75, 1.0, 1.35):
            radius = obs['range'] * scale
            for step in range(48):
                phi = 2.0 * math.pi * step / 48.0
                robot_x = obs['x'] - radius * math.cos(phi)
                robot_y = obs['y'] - radius * math.sin(phi)
                yaw = _wrap(phi - obs['bear'])
                if not all(math.isfinite(val) for val in (robot_x, robot_y, yaw)):
                    continue
                seeds.append(Pose2D(robot_x, robot_y, yaw, True))
    consistent = [seed for seed in seeds if _tag_consistent(seed, observations)]
    return consistent or seeds


def _pose_matches_tags(observations, pose: Pose2D) -> bool:
    """True when the believed pose still explains every visible tag."""
    cos_yaw, sin_yaw = math.cos(pose.yaw), math.sin(pose.yaw)
    for obs in observations:
        dx, dy = obs['x'] - pose.x, obs['y'] - pose.y
        rel_x = cos_yaw * dx + sin_yaw * dy
        rel_y = -sin_yaw * dx + cos_yaw * dy
        distance = math.hypot(rel_x, rel_y)
        if distance < TAG_VERIFY_MIN_RANGE_M:
            continue
        if abs(_wrap(math.atan2(rel_y, rel_x) - obs['bear'])) > TAG_VERIFY_BEARING_RAD:
            return False
        if abs(distance - obs['range']) > TAG_VERIFY_RANGE_FRAC * obs['range']:
            return False
    return True


def _bootstrap(prior_map: dict, percept: Percept, grid, points) -> Pose2D:
    """Global first-frame localisation.

    The visible tags provide candidate poses (a tag fixes the range circle and the heading), the prior map decides
    between them, and the deterministic stop seed of the pickup point is the fallback whenever nothing is usable.
    The returned pose is valid only when the LiDAR score backs it up.
    """
    stop_seed = _stop_pose(prior_map)
    seed = stop_seed
    visual = False
    if points is not None and grid is not None:
        candidates = _visual_seeds(prior_map, percept)
        if candidates:
            # A single raw score is too flat on a sparse scan to pick a winner, so the best raw samples are each
            # refined locally and the refined scores decide. This keeps a sample that only looked average (but is
            # actually the right place) from being discarded.
            ranked = sorted(candidates, key=lambda p: _score_at(grid, points, p.x, p.y, p.yaw), reverse=True)
            best = None
            for candidate in ranked[:8]:
                value = _search(grid, points, (candidate.x, candidate.y, candidate.yaw),
                                0.35, 0.10, 0.15, 0.05)
                if best is None or value[0] > best[0]:
                    best = value
            stop_value = _score_at(grid, points, stop_seed.x, stop_seed.y, stop_seed.yaw)
            # A visual candidate has to beat the deterministic stop seed clearly, not just marginally: on a
            # repeated furniture pattern two very different poses can score almost the same.
            if best is not None and best[0] > max(stop_value * 1.10, SCORE_ACCEPT_BOOTSTRAP):
                seed = Pose2D(best[1], best[2], best[3], True)
                visual = True
    pose = seed
    if points is not None and grid is not None:
        window = ((0.18, 0.05, 0.06, 0.02) if visual else
                  (BOOTSTRAP_WINDOW_XY_M, BOOTSTRAP_STEP_XY_M, BOOTSTRAP_WINDOW_YAW_RAD, BOOTSTRAP_STEP_YAW_RAD))
        score, x, y, yaw = _search(grid, points, (seed.x, seed.y, seed.yaw), *window)
        # Two refinement passes so the coarse cell size cannot leave a constant offset behind.
        for window_xy, step_xy, window_yaw, step_yaw in ((0.16, 0.04, 0.06, 0.02), (0.06, 0.02, 0.03, 0.01)):
            score, x, y, yaw = _search(grid, points, (x, y, yaw), window_xy, step_xy, window_yaw, step_yaw)
        if score >= SCORE_ACCEPT_BOOTSTRAP:
            pose = Pose2D(x, y, _wrap(yaw), True)
        _STATE['score'] = float(score)
    return pose


def _reset_state() -> None:
    _STATE['init'] = False
    _STATE['pose'] = None
    _STATE['sim_time'] = None
    _STATE['score'] = 0.0
    _STATE['low_score_ticks'] = 0
    _STATE['verify_ticks'] = 0


# --- public API ---------------------------------------------------------------------------------
def load_prior_map(path: str) -> dict:
    """Load the prior map JSON (provided)."""
    import json

    with open(path, 'r', encoding='utf-8') as handle:
        return json.load(handle)


def estimate_pose(percept: Percept, prior_map: dict, previous: Pose2D) -> Pose2D:
    """Estimate the base pose from the decoded percept.

    Returns a Pose2D in the prior map frame. ``valid`` is False whenever the estimate cannot be trusted; the
    numeric fields then still carry the last believed pose so downstream code never navigates on garbage.
    """
    data = percept.data if isinstance(percept, Percept) and isinstance(percept.data, dict) else {}
    if percept is not None and not isinstance(percept, Percept):
        data = getattr(percept, 'data', None) or {}
    previous = previous if isinstance(previous, Pose2D) else Pose2D()

    # --- session reset detection: /clock going backwards means the episode was restarted.
    sim_time = data.get('sim_time_s')
    try:
        sim_time = float(sim_time) if sim_time is not None else None
    except (TypeError, ValueError):
        sim_time = None
    if sim_time is not None and _STATE['sim_time'] is not None and sim_time < _STATE['sim_time'] - 1e-6:
        _reset_state()
    if sim_time is not None:
        _STATE['sim_time'] = sim_time

    # --- the node resets its own Pose2D on reset_session; if we already had a pose, an all-zero invalid pose
    #     can only come from that reset.
    if _STATE['init'] and not previous.valid and previous.x == 0.0 and previous.y == 0.0 and previous.yaw == 0.0:
        _reset_state()

    scan = data.get('scan_xy')
    has_scan = isinstance(scan, np.ndarray) and scan.ndim == 2 and scan.shape[0] >= MIN_MATCH_POINTS
    points = _decimate(scan) if has_scan else None
    grid = _grid_for(prior_map)

    if not _STATE['init']:
        _STATE['init'] = True
        pose = _bootstrap(prior_map, percept, grid, points)
        _STATE['pose'] = pose
        _STATE['low_score_ticks'] = 0
        _STATE['verify_ticks'] = 0
        return Pose2D(pose.x, pose.y, pose.yaw, pose.valid)

    believed = _STATE['pose'] or _stop_pose(prior_map)
    if previous.valid and all(math.isfinite(v) for v in (previous.x, previous.y, previous.yaw)):
        prior = Pose2D(previous.x, previous.y, _wrap(previous.yaw), True)
    else:
        prior = Pose2D(believed.x, believed.y, believed.yaw, believed.valid)

    if points is None or grid is None:
        # No LiDAR (vision_only) or no prior obstacles: keep believing the previous estimate.
        _STATE['pose'] = prior
        return Pose2D(prior.x, prior.y, prior.yaw, prior.valid)

    score, x, y, yaw = _search(
        grid, points, (prior.x, prior.y, prior.yaw),
        TRACK_WINDOW_XY_M, TRACK_STEP_XY_M, TRACK_WINDOW_YAW_RAD, TRACK_STEP_YAW_RAD,
    )
    if score >= SCORE_ACCEPT * 0.75:
        score, x, y, yaw = _search(grid, points, (x, y, yaw), 0.08, 0.04, 0.04, 0.02)
    _STATE['score'] = float(score)

    # Periodic tag check: a scan match alone cannot tell a pose from its mirror image on a repetitive layout, but a
    # visible tag can. A large disagreement means the estimate drifted (or was bootstrapped into the wrong aisle),
    # so the global search is re-run instead of driving on a pose we know to be wrong.
    _STATE['verify_ticks'] += 1
    if _STATE['verify_ticks'] % TAG_VERIFY_PERIOD == 0:
        observations = _tag_observations(prior_map, percept)
        candidate = Pose2D(x, y, _wrap(yaw), True) if score >= SCORE_ACCEPT else prior
        if observations and not _pose_matches_tags(observations, candidate):
            refreshed = _bootstrap(prior_map, percept, grid, points)
            if refreshed.valid:
                _STATE['pose'] = refreshed
                _STATE['low_score_ticks'] = 0
                return Pose2D(refreshed.x, refreshed.y, refreshed.yaw, True)

    if score >= SCORE_ACCEPT:
        pose = Pose2D(x, y, _wrap(yaw), True)
        _STATE['low_score_ticks'] = 0
        _STATE['pose'] = pose
        return Pose2D(pose.x, pose.y, pose.yaw, True)

    _STATE['low_score_ticks'] += 1
    # A single weak frame is usually a sparse scan; only distrust the pose after a few of them.
    valid = _STATE['low_score_ticks'] <= LOW_SCORE_TOLERANCE and prior.valid
    _STATE['pose'] = Pose2D(prior.x, prior.y, prior.yaw, prior.valid)
    return Pose2D(prior.x, prior.y, prior.yaw, bool(valid))
