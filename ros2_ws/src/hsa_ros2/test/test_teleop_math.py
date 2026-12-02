"""
Unit tests for the ROS-free teleop arithmetic.

Run in any venv with numpy + scipy (no ROS needed):

    cd ~/hsa-ws/HSA-UMI/ros2_ws/src/hsa_ros2 && PYTHONPATH=. pytest test/test_teleop_math.py -q
"""

import numpy as np
import pytest
import scipy.spatial.transform as st

from hsa_ros2.teleop_math import (
    extrapolate_chunk,
    clamp_workspace,
    fake_sine_axes,
    integrate_target,
    key_frame_axes,
    swing_rate,
    map_spacemouse_axes,
    pose6_to_quat,
    quat_to_rotvec,
)

BOX = dict(x_min=0.2, x_max=0.9, y_min=-0.4, y_max=0.4, z_min=0.05, z_max=0.5)


def test_frame_map_is_the_old_scripts_permutation():
    """'legacy' maps the device axes to robot = [-z, x, y], for translation and rotation alike (tx_zup_spnav)."""
    axes = map_spacemouse_axes([0.1, 0.2, 0.3, 0.4, 0.5, 0.6], operator_facing='legacy')
    assert np.allclose(axes[:3], [-0.3, 0.1, 0.2])
    assert np.allclose(axes[3:], [-0.6, 0.4, 0.5])


def test_deadzone_zeroes_small_readings():
    """Zero out readings below the deadzone."""
    axes = map_spacemouse_axes([0.05, -0.05, 0.05, 0.0, 0.0, 0.0], deadzone=0.1)
    assert np.allclose(axes, 0.0)


def test_translation_only_without_rotation_button():
    """Translate only, with rotation locked, while the rotation button is not held."""
    target = np.array([0.5, 0.0, 0.3, np.pi, 0.0, 0.0])
    axes = np.array([1.0, 0.0, 0.0, 1.0, 0.0, 0.0])  # full x push AND full roll
    new = integrate_target(
        target, axes, max_pos_speed=0.2, max_rot_speed=0.15, hz=10.0, rotation_mode=False, z_enabled=False
    )
    assert np.isclose(new[0] - target[0], 0.02)  # 0.2 m/s / 10 Hz
    assert np.allclose(new[3:], target[3:])  # rotation locked


def test_rotation_mode_locks_translation():
    """Rotate about the base axes only, with translation locked, while the rotation button is held."""
    target = np.array([0.5, 0.0, 0.3, 0.0, 0.0, 0.0])
    axes = np.array([1.0, 0.0, 0.0, 0.0, 0.0, 1.0])  # push AND yaw
    new = integrate_target(
        target, axes, max_pos_speed=0.2, max_rot_speed=0.15, hz=10.0, rotation_mode=True, z_enabled=True
    )
    assert np.allclose(new[:3], target[:3])  # translation locked
    yaw = st.Rotation.from_rotvec(new[3:]).as_euler('xyz')[2]
    assert np.isclose(yaw, 0.015)  # 0.15 rad/s / 10 Hz about base z


def test_z_locked_unless_enabled():
    """Lock z unless the z button is held."""
    target = np.array([0.5, 0.0, 0.3, 0.0, 0.0, 0.0])
    axes = np.array([0.0, 0.0, 1.0, 0.0, 0.0, 0.0])
    locked = integrate_target(
        target, axes, max_pos_speed=0.2, max_rot_speed=0.15, hz=10.0, rotation_mode=False, z_enabled=False
    )
    free = integrate_target(
        target, axes, max_pos_speed=0.2, max_rot_speed=0.15, hz=10.0, rotation_mode=False, z_enabled=True
    )
    assert np.isclose(locked[2], 0.3) and np.isclose(free[2], 0.32)


def test_clamp_keeps_pose_inside_box():
    """Clip the position into the box."""
    out = clamp_workspace(np.array([1.5, -0.9, -0.1, 0.0, 0.0, 0.0]), BOX)
    assert np.allclose(out[:3], [0.9, -0.4, 0.05])


def test_quaternion_round_trip():
    """Convert a rotation vector to a quaternion and back."""
    pose = np.array([0.0, 0.0, 0.0, 0.3, -0.2, 1.1])
    q = pose6_to_quat(pose)
    assert np.allclose(quat_to_rotvec(*q), pose[3:])


def test_fake_sine_is_bounded_and_planar():
    """Keep the fake sine within the amplitude and in the x-y plane."""
    for t in np.linspace(0, 12, 50):
        a = fake_sine_axes(t)
        assert np.all(np.abs(a) <= 0.4 + 1e-9) and np.allclose(a[2:], 0.0)


CHUNK_BOX = {'x_min': 0.2, 'x_max': 0.7, 'y_min': -0.4, 'y_max': 0.4, 'z_min': 0.05, 'z_max': 0.5}


def test_chunk_continues_along_the_last_step():
    """Waypoint k sits k steps past the target, so the reference keeps the puck's velocity between ticks."""
    prev = np.array([0.49, 0.0, 0.3, 0.0, 0.0, 0.0])
    target = np.array([0.50, 0.0, 0.3, 0.0, 0.0, 0.0])

    chunk = extrapolate_chunk(target, prev, 3, CHUNK_BOX)

    assert [round(p[0], 6) for p in chunk] == [0.50, 0.51, 0.52]
    assert all(np.allclose(p[1:], target[1:]) for p in chunk)


def test_chunk_is_a_hold_without_a_previous_target_or_without_motion():
    """A fresh seed, a snapped target, or a still puck must not invent a velocity."""
    target = np.array([0.5, 0.1, 0.3, 0.0, 0.0, 0.0])

    assert all(np.array_equal(p, target) for p in extrapolate_chunk(target, None, 3, CHUNK_BOX))
    assert all(np.array_equal(p, target) for p in extrapolate_chunk(target, target, 3, CHUNK_BOX))
    assert len(extrapolate_chunk(target, None, 1, CHUNK_BOX)) == 1


def test_chunk_composes_the_last_rotation_step():
    """A 0.1 rad yaw step per tick extrapolates to 0.2 and 0.3 rad, about the same axis."""
    prev = np.array([0.5, 0.0, 0.3, 0.0, 0.0, 0.0])
    target = np.array([0.5, 0.0, 0.3, 0.0, 0.0, 0.1])

    chunk = extrapolate_chunk(target, prev, 3, CHUNK_BOX)

    assert [round(p[5], 6) for p in chunk] == [0.1, 0.2, 0.3]


def test_chunk_stays_inside_the_workspace_box():
    """Extrapolation past the box edge is clipped like the target itself."""
    prev = np.array([0.68, 0.0, 0.3, 0.0, 0.0, 0.0])
    target = np.array([0.69, 0.0, 0.3, 0.0, 0.0, 0.0])

    chunk = extrapolate_chunk(target, prev, 4, CHUNK_BOX)

    assert [round(p[0], 6) for p in chunk] == [0.69, 0.70, 0.70, 0.70]


def test_tool_twist_translates_in_xyz_and_spins_about_the_tool_axis():
    """tool_twist: all three translations at once, and the twist rotates about the tool's own z axis."""
    from scipy.spatial.transform import Rotation as R

    start_rot = R.from_euler('x', 90, degrees=True)  # tool z points along base -y
    target = np.concatenate([[0.5, 0.0, 0.3], start_rot.as_rotvec()])
    axes = np.array([1.0, 1.0, 1.0, 1.0, 1.0, 1.0])  # tilts set too: they must be ignored
    out = integrate_target(
        target, axes, max_pos_speed=0.1, max_rot_speed=1.0, hz=10.0,
        rotation_mode=False, z_enabled=True, rotation_style='tool_twist',
    )  # fmt: skip
    assert np.allclose(out[:3], [0.51, 0.01, 0.31])
    rel = start_rot.inv() * R.from_rotvec(out[3:])
    assert np.allclose(rel.as_rotvec(), [0.0, 0.0, 0.1]), 'a pure spin about the tool z axis'
    # the tool z axis itself does not move
    assert np.allclose(R.from_rotvec(out[3:]).apply([0, 0, 1]), start_rot.apply([0, 0, 1]))


def test_tool_twist_sign_and_z_lock_and_button_fallback():
    """twist_sign flips the spin; z stays locked when not enabled; the button gives base-frame rotation."""
    target = np.zeros(6)
    axes = np.array([0.0, 0.0, 1.0, 0.0, 0.0, 1.0])
    kw = dict(max_pos_speed=0.1, max_rot_speed=1.0, hz=10.0, rotation_style='tool_twist')
    plus = integrate_target(target, axes, rotation_mode=False, z_enabled=False, **kw)
    minus = integrate_target(target, axes, rotation_mode=False, z_enabled=False, twist_sign=-1.0, **kw)
    assert plus[2] == 0.0 and np.allclose(plus[3:], -minus[3:])
    held = integrate_target(target, axes, rotation_mode=True, z_enabled=True, **kw)
    assert np.allclose(held[:3], 0.0), 'button held: translation locked, as in base mode'



def test_operator_facing_minus_x_moves_the_tcp_with_the_hand():
    """Operator in front of the robot facing its base: away = -x, right = +y, up = +z, twist = about z."""
    away = map_spacemouse_axes([0, 1, 0, 0, 0, 0], operator_facing='-x')
    right = map_spacemouse_axes([1, 0, 0, 0, 0, 0], operator_facing='-x')
    up = map_spacemouse_axes([0, 0, 1, 0, 0, 0], operator_facing='-x')
    twist = map_spacemouse_axes([0, 0, 0, 0, 0, 1], operator_facing='-x')
    assert np.allclose(away[:3], [-1, 0, 0]) and np.allclose(right[:3], [0, 1, 0]) and np.allclose(up[:3], [0, 0, 1])
    assert np.allclose(twist[:5], 0) and abs(twist[5]) == 1, 'the knob twist drives only the rotation about up'


def test_operator_facing_plus_x_and_bad_value():
    """Behind the base: away = +x, right = -y; an unknown facing is refused."""
    assert np.allclose(map_spacemouse_axes([0, 1, 0, 0, 0, 0], operator_facing='+x')[:3], [1, 0, 0])
    assert np.allclose(map_spacemouse_axes([1, 0, 0, 0, 0, 0], operator_facing='+x')[:3], [0, -1, 0])
    with pytest.raises(ValueError):
        map_spacemouse_axes(np.zeros(6), operator_facing='north')


def _key_pointing(direction):
    """A tool orientation whose z axis (the key) points along ``direction`` (base frame)."""
    z = np.asarray(direction, dtype=float) / np.linalg.norm(direction)
    rot, _ = st.Rotation.align_vectors([z], [[0.0, 0.0, 1.0]])
    return rot.as_rotvec()


def test_key_frame_push_slides_along_the_key_and_up_stays_world_z():
    # Key level along -y (toward a door on the robot's right), tilted 20 deg down: push stays level.
    key = np.array([0.0, -np.cos(np.radians(20)), -np.sin(np.radians(20))])
    rv = _key_pointing(key)
    raw_push = [0.0, 1.0, 0.0, 0.0, 0.0, 0.0]
    out = key_frame_axes(map_spacemouse_axes(raw_push, operator_facing='key'), rv)
    np.testing.assert_allclose(out[:3], [0.0, -1.0, 0.0], atol=1e-9)
    out = key_frame_axes(map_spacemouse_axes([0.0, 0.0, 1.0, 0, 0, 0], operator_facing='key'), rv)
    np.testing.assert_allclose(out[:3], [0.0, 0.0, 1.0], atol=1e-9)
    # right = forward x up: looking along -y with z up, right is -x
    out = key_frame_axes(map_spacemouse_axes([1.0, 0.0, 0.0, 0, 0, 0], operator_facing='key'), rv)
    np.testing.assert_allclose(out[:3], [-1.0, 0.0, 0.0], atol=1e-9)


def test_key_frame_twist_matches_the_fixed_facing_and_spins_the_key():
    rv = _key_pointing([1.0, 0.0, 0.0])
    raw = [0.0, 0.0, 0.0, 0.0, 0.0, 0.7]
    keyed = key_frame_axes(map_spacemouse_axes(raw, operator_facing='key'), rv)
    fixed = map_spacemouse_axes(raw, operator_facing='-x')
    assert keyed[5] == pytest.approx(fixed[5])
    target = np.r_[0.5, 0.0, 0.3, rv]
    new = integrate_target(target, keyed, max_pos_speed=0.1, max_rot_speed=0.5, hz=50.0, rotation_mode=False,
                           z_enabled=True, rotation_style='tool_twist')
    np.testing.assert_allclose(new[:3], target[:3])
    z_before = st.Rotation.from_rotvec(rv).apply([0, 0, 1])
    np.testing.assert_allclose(st.Rotation.from_rotvec(new[3:]).apply([0, 0, 1]), z_before, atol=1e-9)


def test_key_frame_falls_back_when_the_key_points_down():
    rv = _key_pointing([0.0, 0.05, -1.0])
    raw = [0.3, 0.5, 0.2, 0.0, 0.0, 0.0]
    out = key_frame_axes(map_spacemouse_axes(raw, operator_facing='key'), rv)
    np.testing.assert_allclose(out, map_spacemouse_axes(raw, operator_facing='-x'), atol=1e-9)


def test_swing_rate_deadzone_and_direction():
    assert swing_rate(0.2, 0.3) == 0.0
    assert swing_rate(-0.3, 0.3) == 0.0
    assert swing_rate(1.0, 0.3) == pytest.approx(-1.0)  # tilt right -> clockwise from above
    assert swing_rate(-0.65, 0.3) == pytest.approx(0.5)
    assert swing_rate(1.0, 0.3, sign=-1.0) == pytest.approx(1.0)


def test_swing_turns_the_key_heading_about_world_z_and_keeps_the_tip():
    rv = _key_pointing([1.0, 0.0, 0.0])
    target = np.r_[0.5, 0.0, 0.3, rv]
    hz, w = 50.0, 0.5
    new = target
    for _ in range(50):  # 1 s at full swing, positive = counter-clockwise from above
        new = integrate_target(new, np.zeros(6), max_pos_speed=0.1, max_rot_speed=w, hz=hz, rotation_mode=False,
                               z_enabled=True, rotation_style='tool_twist', swing=1.0)
    np.testing.assert_allclose(new[:3], target[:3])
    key = st.Rotation.from_rotvec(new[3:]).apply([0, 0, 1])
    np.testing.assert_allclose(key, [np.cos(w), np.sin(w), 0.0], atol=1e-9)
    # the push direction follows the new heading
    out = key_frame_axes(map_spacemouse_axes([0.0, 1.0, 0.0, 0, 0, 0], operator_facing='key'), new[3:])
    np.testing.assert_allclose(out[:3], [np.cos(w), np.sin(w), 0.0], atol=1e-9)
