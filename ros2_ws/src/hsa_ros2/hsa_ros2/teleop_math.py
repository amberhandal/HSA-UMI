"""
The pure arithmetic of SpaceMouse teleoperation.

Numpy in, numpy out, so it is unit-testable in a plain venv (``pytest test/test_teleop_math.py``) without
ROS, a robot or a SpaceMouse; spacemouse_teleop.py reads the inputs and publishes the results.

Pose convention: a 6-vector ``[x, y, z, rx, ry, rz]`` in meters and a *rotation vector*
(axis-angle, scipy's ``rotvec``) expressed in the robot base frame.
"""

from __future__ import annotations

import numpy as np
import scipy.spatial.transform as st

# pyspacemouse's default (LEGACY) convention, as seen from the operator: x right, y away from the operator,
# z up; roll = tilt about the forward axis, pitch = minus the tilt about the right axis, yaw = minus the twist
# about the up axis (from its HID remap: roll <- -HID pitch, pitch <- -HID roll, yaw <- HID yaw, HID z down).

# The operator's (right, forward, up) axes in the robot base frame, for each direction the operator faces.
_OPERATOR_AXES = {
    '+x': ((0.0, -1.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0)),  # behind the base, looking along +x
    '-x': ((0.0, 1.0, 0.0), (-1.0, 0.0, 0.0), (0.0, 0.0, 1.0)),  # in front of the robot, facing the base
    '+y': ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)),
    '-y': ((-1.0, 0.0, 0.0), (0.0, -1.0, 0.0), (0.0, 0.0, 1.0)),
}

# The mapping of the original UMI scripts, robot = [-z, x, y] of the device (spacenav's y-up convention).
# With pyspacemouse's z-up axes it swaps forward/back with up/down; kept only as operator_facing 'legacy'.
SPACEMOUSE_TO_ROBOT = np.array(
    [
        [0.0, 0.0, -1.0],
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
    ]
)

OPERATOR_FACINGS = (*_OPERATOR_AXES, 'legacy', 'key')

# 'key': the operator looks down the key. map_spacemouse_axes returns the puck's own (right, forward, up) axes and
# key_frame_axes turns them into the base frame each tick from the target's orientation.
_DEVICE_AXES = '+y'  # right = x, forward = y, up = z: the puck's frame unchanged


def map_spacemouse_axes(raw: np.ndarray, deadzone: float = 0.0, operator_facing: str = 'legacy') -> np.ndarray:
    """
    Turn a raw SpaceMouse reading into a 6-vector of normalized velocities in the robot frame.

    :param raw: ``[x, y, z, roll, pitch, yaw]`` as pyspacemouse reports them, each in [-1, 1].
    :param deadzone: readings with |value| below this are zeroed, so a resting puck sends nothing.
    :param operator_facing: which robot axis the operator looks along ('+x', '-x', '+y', '-y'): pushing the
        puck away moves the TCP that way, right moves it to the operator's right, up moves it up, a tilt or
        twist rotates about the matching axis. 'legacy' is the original UMI permutation.
    :returns: ``[vx, vy, vz, wx, wy, wz]`` in [-1, 1], robot base axes; ``wz`` follows the knob's twist.
    """
    raw = np.asarray(raw, dtype=np.float64).copy()
    raw[np.abs(raw) < deadzone] = 0.0
    out = np.zeros(6)
    if operator_facing == 'legacy':
        out[:3] = SPACEMOUSE_TO_ROBOT @ raw[:3]
        out[3:] = SPACEMOUSE_TO_ROBOT @ raw[3:]
        return out
    try:
        facing = _DEVICE_AXES if operator_facing == 'key' else operator_facing
        right, forward, up = (np.asarray(v) for v in _OPERATOR_AXES[facing])
    except KeyError:
        raise ValueError(f'operator_facing must be one of {OPERATOR_FACINGS}, not {operator_facing!r}') from None
    x, y, z, roll, pitch, yaw = raw
    out[:3] = x * right + y * forward + z * up
    # Rotation rates about the operator's axes: tilt about right, tilt about forward, twist about up.
    out[3:] = (-pitch) * right + roll * forward + (-yaw) * up
    return out


def key_frame_axes(axes: np.ndarray, target_rotvec: np.ndarray, fallback_facing: str = '-x') -> np.ndarray:
    """
    Re-express puck axes from ``map_spacemouse_axes(..., 'key')`` as seen looking down the key.

    forward = the tool's z axis (the key, flange to tip) flattened onto the horizontal plane, so pushing the puck
    away slides the key toward the hole and pulling it back withdraws it, at constant height; up = base z;
    right = forward x up, the right of the image from a camera above the key. The twist stays about base z
    in the vector, and tool_twist spins the key about its own axis as before. With the key within ~12 deg
    of vertical the flattened axis is undefined: the ``fallback_facing`` fixed mapping is used instead.

    :param axes: ``[vx, vy, vz, wx, wy, wz]`` in the puck's (right, forward, up) frame.
    :param target_rotvec: the commanded tool orientation, a base-frame rotation vector.
    """
    axes = np.asarray(axes, dtype=np.float64)
    up = np.array([0.0, 0.0, 1.0])
    key = st.Rotation.from_rotvec(target_rotvec).apply([0.0, 0.0, 1.0])
    flat = np.array([key[0], key[1], 0.0])
    n = float(np.linalg.norm(flat))
    if n < 0.2:
        right, forward, up = (np.asarray(v) for v in _OPERATOR_AXES[fallback_facing])
    else:
        forward = flat / n
        right = np.cross(forward, up)
    frame = np.column_stack([right, forward, up])  # puck frame -> base frame
    out = np.empty(6)
    out[:3] = frame @ axes[:3]
    out[3:] = frame @ axes[3:]
    return out


def swing_rate(raw_roll: float, deadzone: float, sign: float = 1.0) -> float:
    """
    Turn the puck's left/right tilt into a swing rate about base z for ``integrate_target(swing=...)``.

    Tilts below ``deadzone`` are dropped and the rest rescaled to [0, 1], so the small tilt a sideways slide
    brings with it does not turn the key. With ``sign`` +1 a tilt to the right (positive roll from
    ``map_spacemouse_axes(..., 'key')``, index 4) swings the key's heading to the operator's right, i.e.
    clockwise seen from above (a negative rate).
    """
    mag = abs(float(raw_roll))
    if mag <= deadzone:
        return 0.0
    return -float(np.sign(raw_roll)) * sign * min(1.0, (mag - deadzone) / max(1e-9, 1.0 - deadzone))


def integrate_target(
    target: np.ndarray,
    axes: np.ndarray,
    *,
    max_pos_speed: float,
    max_rot_speed: float,
    hz: float,
    rotation_mode: bool,
    z_enabled: bool,
    rotation_style: str = 'base',
    twist_sign: float = 1.0,
    swing: float = 0.0,
) -> np.ndarray:
    """
    Advance the commanded target pose by one control tick.

    The SpaceMouse is a velocity device: full deflection moves the target by ``max_speed / hz`` per tick.
    ``rotation_mode`` (left button held) rotates the tool about the base axes and locks translation.
    ``z_enabled`` allows vertical motion; otherwise z is locked so an accidental push does not drive the
    tool into the table.

    ``rotation_style='tool_twist'``: without the button, translation and a twist of the knob act together,
    and the twist (the puck's vertical-axis rotation, ``axes[5]``) spins the tool about its own z axis, the
    flange axis; tilts are ignored. With the button held it behaves like ``'base'``.

    :param target: current ``[x, y, z, rx, ry, rz]`` target.
    :param axes: output of :func:`map_spacemouse_axes`.
    :param twist_sign: +1 or -1, flips the direction the knob's twist spins the tool.
    :param swing: tool_twist only: rate in [-1, 1] (of ``max_rot_speed``) to turn the tool about the base z axis
        through the TCP, composed on the left so the key's heading changes and its tip stays put
        (see :func:`swing_rate`). Positive = counter-clockwise seen from above.
    :returns: the new target (a new array; the input is not modified).
    """
    target = np.asarray(target, dtype=np.float64).copy()
    dpos = axes[:3] * (max_pos_speed / hz)
    drot = axes[3:] * (max_rot_speed / hz)
    if rotation_style == 'tool_twist' and not rotation_mode:
        if not z_enabled:
            dpos[2] = 0.0
        target[:3] += dpos
        spin = st.Rotation.from_rotvec([0.0, 0.0, twist_sign * drot[2]])
        # Compose ON THE RIGHT: rotate about the tool's own z axis, wherever it points.
        heading = st.Rotation.from_rotvec([0.0, 0.0, swing * (max_rot_speed / hz)])
        target[3:] = (heading * st.Rotation.from_rotvec(target[3:]) * spin).as_rotvec()
        return target
    if rotation_style not in ('base', 'tool_twist'):
        raise ValueError(f"rotation_style must be 'base' or 'tool_twist', not {rotation_style!r}")
    if rotation_mode:
        dpos[:] = 0.0
    else:
        drot[:] = 0.0
    if not z_enabled:
        dpos[2] = 0.0
    target[:3] += dpos
    # Compose the small rotation ON THE LEFT: rotate about the base-frame
    # axes the puck names, rather than about the tool's own axes.
    delta = st.Rotation.from_euler('xyz', drot)
    target[3:] = (delta * st.Rotation.from_rotvec(target[3:])).as_rotvec()
    return target


def clamp_workspace(target: np.ndarray, box: dict) -> np.ndarray:
    """
    Clip the target position into an axis-aligned box in the base frame.

    :param box: ``{'x_min', 'x_max', 'y_min', 'y_max', 'z_min', 'z_max'}`` in meters.
    """
    target = np.asarray(target, dtype=np.float64).copy()
    target[0] = np.clip(target[0], box['x_min'], box['x_max'])
    target[1] = np.clip(target[1], box['y_min'], box['y_max'])
    target[2] = np.clip(target[2], box['z_min'], box['z_max'])
    return target


def extrapolate_chunk(target: np.ndarray, prev_target: np.ndarray | None, n: int, box: dict) -> list[np.ndarray]:
    """
    Build the ``n`` waypoints of a chunk: the target, then the target continued along its last step.

    Waypoint ``k`` is the target moved by ``k`` times the last tick's displacement (position linearly,
    orientation by composing the last tick's rotation ``k`` times), clipped to the box. A chunk that
    merely repeats the target hands the controller's monotone interpolant a zero tangent, so the
    reference would decelerate to a stop every tick; continuing along the velocity keeps it
    velocity-continuous, as a policy's chunk is. With no previous target (a fresh seed) or a zero step
    the chunk is a plain hold.
    """
    target = np.asarray(target, dtype=np.float64)
    if n <= 1 or prev_target is None:
        return [target.copy() for _ in range(max(1, n))]
    prev = np.asarray(prev_target, dtype=np.float64)
    delta_pos = target[:3] - prev[:3]
    rot_t = st.Rotation.from_rotvec(target[3:])
    delta_rot = rot_t * st.Rotation.from_rotvec(prev[3:]).inv()
    chunk = []
    for k in range(n):
        pose = np.empty(6)
        pose[:3] = target[:3] + k * delta_pos
        pose[3:] = ((delta_rot**k) * rot_t).as_rotvec() if k else target[3:]
        chunk.append(clamp_workspace(pose, box))
    return chunk


def pose6_to_quat(pose6: np.ndarray) -> np.ndarray:
    """Convert a rotation-vector pose to a quaternion ``[qx, qy, qz, qw]`` (the order geometry_msgs uses)."""
    return st.Rotation.from_rotvec(np.asarray(pose6)[3:]).as_quat()


def quat_to_rotvec(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    """Convert a quaternion (geometry_msgs order) to a rotation vector."""
    return st.Rotation.from_quat([qx, qy, qz, qw]).as_rotvec()


def fake_sine_axes(t: float, period_s: float = 6.0, amplitude: float = 0.4) -> np.ndarray:
    """
    Stand in for the SpaceMouse with a slow circle in the base x-y plane, no rotation.

    ``input_source: fake_sine`` uses it to exercise the ROS plumbing on a desk with no device and, with
    ``execute: false``, no arm. Amplitude is a fraction of max speed.
    """
    w = 2.0 * np.pi / period_s
    return np.array([amplitude * np.cos(w * t), amplitude * np.sin(w * t), 0.0, 0.0, 0.0, 0.0])
