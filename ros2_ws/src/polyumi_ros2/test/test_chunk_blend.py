"""Unit tests for the chunk cross-fade (ROS-free)."""

import numpy as np
from scipy.spatial.transform import Rotation

from polyumi_ros2.chunk_blend import blend_chunk, path_pose_at


def _path(t0, n, dt, x0, dx, yaw0, dyaw):
    times = t0 + dt * np.arange(n)
    poses = np.zeros((n, 7))
    for i in range(n):
        poses[i, :3] = [x0 + dx * i, 0.0, 0.0]
        poses[i, 3:7] = Rotation.from_euler('z', yaw0 + dyaw * i, degrees=True).as_quat()
    return times, poses


def test_path_pose_at_interpolates_and_holds_the_ends():
    t, p = _path(0.0, 4, 0.1, 0.0, 0.01, 0.0, 10.0)
    mid = path_pose_at(t, p, 0.15)
    assert abs(mid[0] - 0.015) < 1e-9
    assert abs(Rotation.from_quat(mid[3:7]).as_euler('zyx', degrees=True)[0] - 15.0) < 1e-6
    assert np.allclose(path_pose_at(t, p, -1.0), p[0]) and np.allclose(path_pose_at(t, p, 9.0), p[-1])


def test_blend_removes_the_step_and_converges_to_the_new_chunk():
    prev_t, prev_p = _path(0.0, 16, 0.1, 0.0, 0.001, 0.0, 1.0)  # a path at 10 mm/s, 10 deg/s
    new_t, new_p = _path(0.8, 16, 0.1, 0.8 * 0.01 + 0.005, 0.001, 8.0 + 5.0, 1.0)  # 5 mm / 5 deg ahead of it
    out = blend_chunk(prev_t, prev_p, new_t, new_p, n_blend=4, mode='both')
    old0 = path_pose_at(prev_t, prev_p, new_t[0])
    step_before = np.linalg.norm(new_p[0, :3] - old0[:3])
    step_after = np.linalg.norm(out[0, :3] - old0[:3])
    assert step_after < step_before / 4  # the first blended point is 1/5 of the way: 1 mm instead of 5
    yaw = lambda q: Rotation.from_quat(q).as_euler('zyx', degrees=True)[0]  # noqa: E731
    assert abs(yaw(out[0, 3:7]) - (yaw(old0[3:7]) + 1.0)) < 0.05  # 1 deg of the 5 deg step
    assert np.allclose(out[4:], new_p[4:])  # past the fade the policy's chunk is untouched
    assert np.allclose(blend_chunk(None, None, new_t, new_p, 4), new_p)  # no previous path: unchanged
    assert np.allclose(blend_chunk(prev_t, prev_p, new_t, new_p, 0), new_p)  # disabled: unchanged


def test_rotation_mode_leaves_positions_as_predicted():
    prev_t, prev_p = _path(0.0, 16, 0.1, 0.0, 0.001, 0.0, 1.0)
    new_t, new_p = _path(0.8, 16, 0.1, 0.8 * 0.01 + 0.005, 0.001, 8.0 + 5.0, 1.0)
    out = blend_chunk(prev_t, prev_p, new_t, new_p, n_blend=4, mode='rotation')
    assert np.allclose(out[:, :3], new_p[:, :3])
    assert not np.allclose(out[0, 3:7], new_p[0, 3:7])
