"""
Blend the start of a new action chunk into the chunk already executing, so re-plans do not step the reference.

A policy re-plans from fresh observations, so each new chunk's first waypoints sit a few millimetres and degrees
away from where the previous chunk's path is at the same instant. The streaming controller splices the new chunk
in as it arrives, and that offset becomes a step in its reference, which a stiff impedance law turns into a jerk at
every re-plan (on the key-turn this lands against a 0.05 rad rotational clip). Cross-fading the first ``n_blend``
waypoints from the old path to the new one (a linear weight ramp, position interpolated, orientation slerped) keeps
the reference continuous; waypoints after the fade are the policy's own.
"""

from __future__ import annotations

import numpy as np
from scipy.spatial.transform import Rotation, Slerp


def path_pose_at(times: np.ndarray, poses: np.ndarray, t: float) -> np.ndarray:
    """
    The pose on a timed path at instant ``t``: interpolated between its waypoints, held at the ends.

    :param times: ``[N]`` waypoint due times (s), increasing.
    :param poses: ``[N, 7]`` ``x y z qx qy qz qw``.
    """
    if t <= times[0]:
        return poses[0]
    if t >= times[-1]:
        return poses[-1]
    i = int(np.searchsorted(times, t)) - 1
    a = (t - times[i]) / max(times[i + 1] - times[i], 1e-9)
    pos = (1 - a) * poses[i, :3] + a * poses[i + 1, :3]
    rot = Slerp([0.0, 1.0], Rotation.from_quat(poses[i : i + 2, 3:7]))([a]).as_quat()[0]
    return np.concatenate([pos, rot])


def blend_chunk(prev_times, prev_poses, new_times, new_poses, n_blend: int, mode: str = 'rotation') -> np.ndarray:
    """
    Return ``new_poses`` with its first ``n_blend`` waypoints cross-faded from the previous chunk's path.

    Waypoint ``k`` (``k < n_blend``) becomes ``(1 - w) * old + w * new`` with ``w = (k + 1) / (n_blend + 1)``, where
    ``old`` is the previous path at that waypoint's due time. ``mode`` is ``'rotation'`` (orientation only: the
    policy's positions, which carry the insertion's lateral corrections, are published as predicted), ``'position'``
    or ``'both'``. With no previous path, or ``n_blend <= 0``, the chunk is returned unchanged. Anything past
    column 7 is kept from ``new_poses``.
    """
    new_poses = np.asarray(new_poses, dtype=float)
    if n_blend <= 0 or prev_times is None or len(prev_times) == 0:
        return new_poses
    prev_times = np.asarray(prev_times, dtype=float)
    prev_poses = np.asarray(prev_poses, dtype=float)
    out = new_poses.copy()
    for k in range(min(int(n_blend), len(new_poses))):
        w = (k + 1) / (n_blend + 1)
        old = path_pose_at(prev_times, prev_poses, float(new_times[k]))
        if mode in ('position', 'both'):
            out[k, :3] = (1 - w) * old[:3] + w * new_poses[k, :3]
        if mode in ('rotation', 'both'):
            out[k, 3:7] = Slerp([0.0, 1.0], Rotation.from_quat([old[3:7], new_poses[k, 3:7]]))([w]).as_quat()[0]
    return out
