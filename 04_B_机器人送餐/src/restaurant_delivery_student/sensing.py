"""Module 1/4 - sensing: turn raw camera / LiDAR data into something the other modules can use.

Allowed inputs: Observation (front RGB + CameraInfo, LiDAR roll/pitch, /clock; LiDAR ranges only in prior_lidar -
with scheme vision_only the LiDAR fields stay None). Contract section 8 is the authoritative list.
Forbidden: any ground truth from Unity or MuJoCo (obstacle/person poses, root pose, joints, world geometry).
Ideas to explore (not required): ArUco markers on tables and the localization markers 18-21 (their mapped poses are
prior_lidar only), floor segmentation, object detection, LiDAR range clustering (prior_lidar), a free-space grid.

Implementation notes
--------------------
* The LiDAR frame is decoded into a single horizontal 2D ring in the *base* frame (x forward, y left): this is the
  layer that actually sees furniture sides and people, and it is what the scan matcher in localization.py consumes.
* ``+inf`` means "no hit within range" and ``NaN`` means "unknown". Neither is ever treated as free space: both are
  simply dropped. Only finite returns inside [MIN_RANGE_M, MAX_RANGE_M] become points.
* The elevation ladder shipped in ``restaurant_front_lidar_v1/lidar.json`` has one entry per row, but the decoder
  never trusts that: if the received row count differs from the ladder length the ladder is rebuilt by linear
  interpolation, and the row index is clamped, so an unexpected message layout can never raise IndexError.
* The LiDAR mounting offset (``translation_b_l``) and the levelling roll/pitch are applied here, so every point in
  ``Percept.data['scan_xy']`` is already expressed in the base frame. The pose estimation therefore estimates the
  base pose, not the LiDAR pose.
"""
from __future__ import annotations

import math

import numpy as np

from .datatypes import Observation, Percept

# --- tunables -----------------------------------------------------------------------------------
MAX_IMAGE_AGE_S = 0.6      # camera runs at 5 Hz (0.2 s period), 0.6 s = three missed frames
MAX_LIDAR_AGE_S = 0.6      # at most one scan per strictly new /clock stamp, i.e. <= 5 Hz
MIN_RANGE_M = 0.25         # drop self returns from the head / legs
MAX_RANGE_M = 20.0         # lidar.json range_max_m
AZIMUTH_MIN_RAD = -math.pi
AZIMUTH_STEP_RAD = 0.01308996938995747
# lidar.json elevation_rad: -45 deg .. +45 deg, 11.25 deg step; index 4 is the horizontal ring.
ELEVATION_LADDER_RAD = (
    -0.7853981633974483, -0.5890486225480862, -0.39269908169872414, -0.19634954084936207,
    0.0, 0.19634954084936207, 0.39269908169872414, 0.5890486225480862, 0.7853981633974483,
)
# lidar.json translation_b_l: the TwoD ring sits 0.293 m ahead of and 0.06 m below the base origin.
LIDAR_TRANSLATION_B_L = (0.293, 0.0, -0.06)
FORWARD_PROBE_X_M = 1.6
FORWARD_PROBE_HALF_WIDTH_M = 0.32
MIN_SCAN_POINTS = 12
NO_HIT_CLEARANCE_M = 99.0

# The node does not tell us which scheme is active, so remember whether the LiDAR ever produced data. That keeps
# "vision_only, no LiDAR by design" distinguishable from "prior_lidar, the scan went quiet".
_STATE = {'lidar_seen': False}


# --- helpers ------------------------------------------------------------------------------------
def _finite(value) -> bool:
    try:
        return math.isfinite(float(value))
    except (TypeError, ValueError):
        return False


def _row_elevations(rows: int) -> np.ndarray:
    """Elevation (rad) for every delivered row, without trusting the ladder length."""
    ladder = np.asarray(ELEVATION_LADDER_RAD, dtype=np.float64)
    if rows <= 0:
        return np.zeros(0, dtype=np.float64)
    if rows == ladder.size:
        return ladder.copy()
    if rows == 1:
        return np.zeros(1, dtype=np.float64)
    # Unknown layout: assume a symmetric fan across the documented +/-45 deg span.
    return np.linspace(ladder[0], ladder[-1], rows)


def _apply_levelling(xyz: np.ndarray, roll: float, pitch: float) -> np.ndarray:
    """Rotate LiDAR points by the reported roll/pitch (contract: attitude carries no yaw)."""
    out = xyz.copy()
    if roll:
        c, s = math.cos(roll), math.sin(roll)
        y = out[:, 1] * c - out[:, 2] * s
        z = out[:, 1] * s + out[:, 2] * c
        out[:, 1] = y
        out[:, 2] = z
    if pitch:
        c, s = math.cos(pitch), math.sin(pitch)
        x = out[:, 0] * c + out[:, 2] * s
        z = -out[:, 0] * s + out[:, 2] * c
        out[:, 0] = x
        out[:, 2] = z
    return out


def _check_image(observation: Observation):
    """Return (ok, reason, info) for the RGB / CameraInfo chain."""
    info = {}
    image = observation.image_rgb
    if image is None:
        return False, 'image_rgb is None', info
    age = observation.image_age_s
    if age is not None:
        if not _finite(age):
            return False, 'image age is not finite', info
        if float(age) > MAX_IMAGE_AGE_S:
            return False, 'image stale (%.2f s > %.2f s)' % (float(age), MAX_IMAGE_AGE_S), info
        info['image_age_s'] = float(age)
    else:
        info['image_age_unknown'] = True
    if observation.camera_k is None:
        return False, 'camera_k is None', info
    k = observation.camera_k
    try:
        if len(k) != 9 or not all(_finite(v) for v in k):
            return False, 'camera_k is not a finite 3x3', info
    except TypeError:
        return False, 'camera_k is not a sequence', info
    try:
        shape = np.asarray(image).shape
    except Exception as exc:                                  # pragma: no cover - defensive
        return False, 'image_rgb not array-like: %s' % exc, info
    if len(shape) < 2 or shape[0] < 8 or shape[1] < 8:
        return False, 'image_rgb has an unusable shape %s' % (shape,), info
    height, width = int(shape[0]), int(shape[1])
    if observation.camera_size is not None:
        try:
            cam_w, cam_h = int(observation.camera_size[0]), int(observation.camera_size[1])
        except (TypeError, IndexError, ValueError):
            cam_w = cam_h = -1
        if (cam_w, cam_h) != (width, height):
            # Intrinsics belong to a different resolution than the frame we hold; refuse to mix them.
            return False, 'image %dx%d differs from CameraInfo %dx%d' % (width, height, cam_w, cam_h), info
    info['image_size'] = (width, height)
    info['camera_k'] = [float(v) for v in k]
    return True, 'image ok', info


def _parse_lidar(observation: Observation):
    """Decode the horizontal LiDAR ring into base-frame 2D points. Returns (ok, reason, info)."""
    info = {}
    ranges = observation.lidar_ranges
    if ranges is None:
        return False, 'lidar_ranges is None', info
    age = observation.lidar_age_s
    if age is not None:
        if not _finite(age):
            return False, 'lidar age is not finite', info
        if float(age) > MAX_LIDAR_AGE_S:
            return False, 'lidar scan stale (%.2f s > %.2f s)' % (float(age), MAX_LIDAR_AGE_S), info
        info['lidar_age_s'] = float(age)
    try:
        arr = np.asarray(ranges, dtype=np.float64)
    except Exception as exc:                                  # pragma: no cover - defensive
        return False, 'lidar_ranges not array-like: %s' % exc, info
    if arr.ndim == 1:
        arr = arr.reshape(1, -1)
    if arr.ndim != 2 or arr.size == 0:
        return False, 'lidar_ranges has an unusable shape %s' % (arr.shape,), info

    rows, cols = int(arr.shape[0]), int(arr.shape[1])
    elevations = _row_elevations(rows)
    level_index = int(np.argmin(np.abs(elevations)))           # the horizontal ring (elevation ~ 0)
    level_index = max(0, min(rows - 1, level_index))           # never index past the delivered rows
    level_elev = float(elevations[level_index])

    ring = arr[level_index, :]
    valid = np.isfinite(ring) & (ring >= MIN_RANGE_M) & (ring <= MAX_RANGE_M)
    hits = int(np.count_nonzero(valid))
    info['lidar_rows'] = rows
    info['lidar_cols'] = cols
    info['scan_row_index'] = level_index
    info['scan_elevation_rad'] = level_elev
    info['scan_returns'] = hits
    info['scan_rejected_non_finite'] = int(np.count_nonzero(~np.isfinite(ring)))
    if hits < MIN_SCAN_POINTS:
        return False, 'only %d usable returns (< %d)' % (hits, MIN_SCAN_POINTS), info

    azimuth = AZIMUTH_MIN_RAD + np.arange(cols, dtype=np.float64) * AZIMUTH_STEP_RAD
    radius = ring[valid]
    bearing = azimuth[valid]
    cos_elev = math.cos(level_elev)
    xyz = np.stack(
        (
            radius * cos_elev * np.cos(bearing),
            radius * cos_elev * np.sin(bearing),
            radius * math.sin(level_elev),
        ),
        axis=1,
    )

    roll = float(observation.roll_rad) if _finite(observation.roll_rad) else 0.0
    pitch = float(observation.pitch_rad) if _finite(observation.pitch_rad) else 0.0
    xyz = _apply_levelling(xyz, roll, pitch)
    xyz[:, 0] += LIDAR_TRANSLATION_B_L[0]
    xyz[:, 1] += LIDAR_TRANSLATION_B_L[1]
    xyz[:, 2] += LIDAR_TRANSLATION_B_L[2]

    scan_xy = np.ascontiguousarray(xyz[:, :2], dtype=np.float32)
    info['scan_xy'] = scan_xy
    info['scan_count'] = int(scan_xy.shape[0])
    info['roll_rad'] = roll
    info['pitch_rad'] = pitch
    if observation.lidar_stamp_s is not None and _finite(observation.lidar_stamp_s):
        info['scan_stamp_s'] = float(observation.lidar_stamp_s)

    # Forward clearance for the controller: nearest return inside a narrow corridor ahead of the base origin.
    ahead = (scan_xy[:, 0] > 0.0) & (scan_xy[:, 0] < FORWARD_PROBE_X_M) & \
            (np.abs(scan_xy[:, 1]) < FORWARD_PROBE_HALF_WIDTH_M)
    if np.any(ahead):
        info['forward_clearance_m'] = float(np.min(scan_xy[ahead, 0]))
    else:
        info['forward_clearance_m'] = NO_HIT_CLEARANCE_M

    # Cheap lateral profile, handy for the planner's avoidance step.
    side = (scan_xy[:, 0] > 0.2) & (scan_xy[:, 0] < 2.0)
    if np.any(side):
        info['lateral_min_m'] = float(np.min(scan_xy[side, 1]))
        info['lateral_max_m'] = float(np.max(scan_xy[side, 1]))
    return True, 'lidar ok', info


def _to_gray(image):
    """Luma conversion of the rgb8 frame; returns None instead of raising on unexpected shapes."""
    try:
        array = np.asarray(image)
    except Exception:
        return None
    if array.ndim == 2:
        return array.astype(np.uint8, copy=False)
    if array.ndim == 3 and array.shape[2] >= 3:
        luma = 0.299 * array[..., 0] + 0.587 * array[..., 1] + 0.114 * array[..., 2]
        return luma.astype(np.uint8)
    return None


# --- public API ---------------------------------------------------------------------------------
def perceive(observation: Observation) -> Percept:
    """Return a Percept for the current observation.

    Called at the node tick rate with the *latest* inputs; anything may be missing or stale, which is reported
    through ``Percept.ready`` instead of an exception. ``ready`` is the switch the command gateway reads as
    ``model_loaded``: when it is False the gateway zeroes our velocity no matter what control asks for.
    """
    data = {}
    if observation is None:
        return Percept(ready=False, data={'reason': 'no observation'})
    if not isinstance(observation, Observation):
        # Duck-typed inputs are fine as long as the attributes exist; anything else is a hard no.
        if not hasattr(observation, 'lidar_ranges'):
            return Percept(ready=False, data={'reason': 'observation lacks expected fields'})

    image_ok, image_reason, image_info = _check_image(observation)
    data.update(image_info)
    data['image_ok'] = bool(image_ok)
    data['image_reason'] = image_reason
    if image_ok:
        # Grayscale + intrinsics are handed downstream so the localizer can look for the ArUco landmarks; converting
        # here keeps a single copy per tick and avoids re-deriving the calibration in every module.
        data['image_gray'] = _to_gray(observation.image_rgb)
        data['camera_k'] = [float(v) for v in observation.camera_k]

    lidar_ok, lidar_reason, lidar_info = _parse_lidar(observation)
    if observation.lidar_ranges is not None:
        _STATE['lidar_seen'] = True
    lidar_required = bool(_STATE['lidar_seen'])

    data['lidar_ok'] = bool(lidar_ok)
    data['lidar_reason'] = lidar_reason
    data['lidar_required'] = lidar_required
    data['scan_xy'] = lidar_info.pop('scan_xy', None)
    data.update(lidar_info)

    if observation.sim_time_s is not None and _finite(observation.sim_time_s):
        data['sim_time_s'] = float(observation.sim_time_s)
    data['motion_ready'] = bool(getattr(observation, 'motion_ready', False))

    ready = bool(image_ok and (lidar_ok or not lidar_required))
    if not image_ok:
        reason = 'image: ' + image_reason
    elif lidar_required and not lidar_ok:
        reason = 'lidar: ' + lidar_reason
    else:
        reason = 'ok'
    data['reason'] = reason
    return Percept(ready=ready, data=data)
