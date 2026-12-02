#!/usr/bin/env python3
"""
FR3 homing service — runs ON THE NUC (ROS 2 Humble).

Serves /polyumi/home (std_srvs/Trigger): a joint-space move to the SRDF `ready` pose, planned
and executed through the LOCAL move_group. This node must run on the NUC, not the laptop: the
laptop (rmw_cyclonedds 4.0.2, Kilted) and the NUC (rmw_cyclonedds 1.3.4, Humble) can exchange
small messages fine, but the large nested MoveIt action goals (MoveGroup.Goal /
ExecuteTrajectory.Goal) get corrupted across the rmw-major boundary ("invalid data size, at
serdata.cpp:384" -> move_group "Catastrophic failure"). Keeping the move_group calls same-rmw
(NUC-local) avoids that.

Self-contained (no PolyUMI package deps) so it runs from a plain clone on the NUC:
    source /opt/ros/humble/setup.bash
    source ~/franka_ws/install/setup.bash   # move_group + franka must be up (fr3-bringup)
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    export CYCLONEDDS_URI=file://$HOME/franka_ws/config/cyclonedds.xml
    python3 nuc/fr3_home_service.py

Serves /polyumi/set_home (std_srvs/Trigger) alongside it: record wherever the arm is standing
right now as the pose /polyumi/home drives to, persisted so it survives the next bringup. The
pair is what makes eval trials repeatable -- teach the start pose once by moving the arm there,
then begin every trial with /polyumi/home.

Callable from the laptop despite the rmw gap, as long as the type is given explicitly (the ROS
*graph* does not cross Humble<->Kilted, so `ros2 node list` and node-name lookups come back
empty, but service calls match on DDS endpoints and work fine):

    ros2 service call /polyumi/set_home std_srvs/srv/Trigger "{}"   # teach (does NOT move)
    ros2 service call /polyumi/home     std_srvs/srv/Trigger "{}"   # MOVES THE ARM
"""

import datetime
import math
import os
import pathlib
import tempfile
import threading
import time

from controller_manager_msgs.srv import SwitchController
from geometry_msgs.msg import PoseStamped, Transform
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes, RobotTrajectory
from moveit_msgs.srv import GetMotionPlan, GetPositionFK
import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.duration import Duration
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import MultiDOFJointTrajectory, MultiDOFJointTrajectoryPoint
import yaml

# The SRDF group homing plans in.
DEFAULT_GROUP = 'fr3_arm'

PLAN_TIMEOUT_S = 5.0
# How long to let a cancelled goal actually abort before giving up on it. Short: move_group stops
# the controller immediately, so this is deceleration, not motion.
CANCEL_TIMEOUT_S = 3.0

# --- Homing (the /polyumi/home service) ---
# The SRDF's own `ready` group state for fr3_arm (franka_fr3_moveit_config, group_definition.xacro).
# Overridable via the `home_joints` param when a task wants to start somewhere else.
HOME_JOINT_NAMES = [f'fr3_joint{i}' for i in range(1, 8)]
HOME_JOINTS = [0.0, -math.pi / 4, 0.0, -3 * math.pi / 4, 0.0, math.pi / 2, math.pi / 4]
# 0.002 rad is 1.5 mm at the key for the arm's 0.75 m reach; the earlier 0.01 rad put trial starts a median 5 mm
# and up to 19 mm apart (data/figure_data/paper/P9), which is the aiming error the policies cannot absorb.
HOME_TOLERANCE_RAD = 0.002
HOME_PLAN_TIME_S = 5.0
# Homing crosses the workspace, so it outlasts any short move. Generous on purpose: this is a
# wedge detector, and aborting a sweep that was merely slow is worse than waiting out a stuck one.
HOME_EXECUTE_TIMEOUT_S = 120.0

# --- Teaching the start pose (the /polyumi/set_home service) ---
# Evals need every trial to begin in the same place, and that place is task-specific rather than
# the SRDF `ready` pose. /polyumi/set_home captures wherever the arm is standing now, so the
# start pose is taught by putting the arm there once instead of being typed in as radians.
#
# Persisted beside the FAULHABER gripper's limits file and for the same reason: it is taught once
# by hand and has to survive the next bringup. Set the `home_pose_file` param to '' to keep the
# taught pose in memory only.
DEFAULT_HOME_POSE_FILE = '~/.ros/polyumi_home_pose.yaml'
# Version 2 adds the TCP pose seen at teach time (tcp_frame, tcp_pose), which the settle below drives to. A
# version 1 file (joints only) still homes; it just cannot settle.
HOME_POSE_FILE_VERSION = 2

# --- Cartesian settle after the joint move ---
# MoveIt stops inside HOME_TOLERANCE_RAD of the joints and the streaming controller then takes the arm wherever it
# stands as its reference, so nothing closes the last millimetres onto the taught pose. The settle streams one
# short chunk from the current TCP pose to the pose recorded at teach time and reports the residual, so the start
# pose repeats to the controller's steady-state error rather than the planner's goal tolerance.
DEFAULT_BASE_FRAME = 'fr3_link0'
DEFAULT_TCP_FRAME = 'polyumi_tcp'
DEFAULT_TARGET_TOPIC = '/polyumi/target_poses_traj'
DEFAULT_SETTLE_S = 2.0  # 0 turns the settle off
# A pose file that holds joints only (version 1, or taught without TF) still gets a settle target: move_group's forward
# kinematics of the taught joints for `fk_link` (the flange), composed with the fixed fk_link -> tcp_frame transform
# from TF. The TCP frame itself is not in MoveIt's robot model for the HSA tools, which is why FK stops at the flange.
DEFAULT_FK_LINK = 'fr3_link8'
# The taught TCP pose, latched for late joiners: policy_client_node takes it as the start pose every episode is checked
# against, so a new set_home needs no config edit on the laptop.
DEFAULT_HOME_POSE_TOPIC = '/polyumi/home_pose'
SETTLE_WAYPOINTS = 20
SETTLE_LEAD_S = 0.1  # first waypoint this far in the future, so the controller never sees a past instant
SETTLE_EXTRA_WAIT_S = 0.5  # after the last waypoint, before the residual is measured
SETTLE_WARN_MM = 3.0
SETTLE_WARN_DEG = 1.0
TF_TIMEOUT_S = 0.5

JOINT_STATE_TOPIC = '/joint_states'
# A taught pose is only meaningful if it describes where the arm is *now*. The broadcaster runs
# at 30 Hz+, so a cache approaching a second old means it has stopped publishing and the
# positions are from wherever the arm used to be — which would be recorded as the start pose
# with nothing on the wire to say so.
JOINT_STATE_MAX_AGE_S = 1.0

# --- Controller handover ---
# move_group executes through fr3_arm_controller; the streaming impedance controller claims the
# same <joint>/effort interfaces, so the two are mutually exclusive and homing has to borrow the
# arm back. Switching restarts the libfranka control loop (franka_hardware's
# perform_command_mode_switch calls stopRobot() then re-initialises), so it must only happen with
# the arm stationary — which, at the start and end of a home, it is.
SERVO_CONTROLLER = 'polyumi_cartesian_impedance_controller'
MOVEIT_CONTROLLER = 'fr3_arm_controller'
SWITCH_TIMEOUT_S = 5.0


def pose_offset(a: list[float], b: list[float]) -> tuple[float, float]:
    """Distance (mm) and angle (deg) between two [x y z qx qy qz qw] poses."""
    d_mm = 1e3 * math.sqrt(sum((a[i] - b[i]) ** 2 for i in range(3)))
    dot = min(1.0, abs(sum(a[i] * b[i] for i in range(3, 7))))
    return d_mm, math.degrees(2.0 * math.acos(dot))


def _qmul(a: list[float], b: list[float]) -> list[float]:
    """Hamilton product of two [x y z w] quaternions."""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return [
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ]


def _qrot(q: list[float], v: list[float]) -> list[float]:
    """Rotate vector `v` by the [x y z w] quaternion `q`."""
    return _qmul(_qmul(q, [v[0], v[1], v[2], 0.0]), [-q[0], -q[1], -q[2], q[3]])[:3]


def compose_pose(a: list[float], b: list[float]) -> list[float]:
    """Return the pose of frame C in A given A -> B (`a`) and B -> C (`b`), each [x y z qx qy qz qw]."""
    p = _qrot(a[3:7], b[:3])
    return [a[0] + p[0], a[1] + p[1], a[2] + p[2], *_qmul(a[3:7], b[3:7])]


def _slerp(q0: list[float], q1: list[float], t: float) -> list[float]:
    """Spherical interpolation between unit quaternions [x y z w], shortest arc."""
    dot = sum(a * b for a, b in zip(q0, q1))
    if dot < 0.0:
        q1 = [-v for v in q1]
        dot = -dot
    if dot > 0.9995:
        out = [a + t * (b - a) for a, b in zip(q0, q1)]
    else:
        theta = math.acos(dot)
        s0, s1 = math.sin((1 - t) * theta) / math.sin(theta), math.sin(t * theta) / math.sin(theta)
        out = [s0 * a + s1 * b for a, b in zip(q0, q1)]
    norm = math.sqrt(sum(v * v for v in out)) or 1.0
    return [v / norm for v in out]


def settle_trajectory(start, goal, *, frame_id: str, joint_name: str, stamp, duration_s: float,
                      n_points: int = SETTLE_WAYPOINTS) -> MultiDOFJointTrajectory:
    """
    Build the chunk that takes the servo from `start` to `goal` ([x y z qx qy qz qw]) over `duration_s`.

    The format is the streaming impedance controller's (franka_streaming_impedance_client.target_chunk, rebuilt here
    so the NUC needs no PolyUMI package): absolute instants `stamp + k * dt`, one transform per waypoint.
    """
    msg = MultiDOFJointTrajectory()
    msg.header.stamp = stamp.to_msg()
    msg.header.frame_id = frame_id
    msg.joint_names = [joint_name]
    dt = duration_s / max(n_points - 1, 1)
    for k in range(n_points):
        a = k / max(n_points - 1, 1)
        tr = Transform()
        tr.translation.x, tr.translation.y, tr.translation.z = (start[i] + a * (goal[i] - start[i]) for i in range(3))
        tr.rotation.x, tr.rotation.y, tr.rotation.z, tr.rotation.w = _slerp(start[3:7], goal[3:7], a)
        point = MultiDOFJointTrajectoryPoint()
        point.transforms = [tr]
        point.time_from_start = Duration(seconds=k * dt).to_msg()
        msg.points.append(point)
    return msg


class Fr3HomeService(Node):
    """Serve /polyumi/home and /polyumi/set_home: drive the FR3 to a taught start pose, and teach it."""

    def __init__(self, **kwargs):
        """Declare params, load any taught pose, and create the services and move_group clients."""
        super().__init__('fr3_home_service', **kwargs)

        self.declare_parameter('planning_group', DEFAULT_GROUP)
        self.declare_parameter('home_joints', HOME_JOINTS)
        self.declare_parameter('home_pose_file', DEFAULT_HOME_POSE_FILE)
        self.declare_parameter('base_frame', DEFAULT_BASE_FRAME)
        self.declare_parameter('tcp_frame', DEFAULT_TCP_FRAME)
        self.declare_parameter('target_topic', DEFAULT_TARGET_TOPIC)
        self.declare_parameter('settle_s', DEFAULT_SETTLE_S)
        self.declare_parameter('fk_link', DEFAULT_FK_LINK)
        self.declare_parameter('home_pose_topic', DEFAULT_HOME_POSE_TOPIC)

        self._group = self.get_parameter('planning_group').get_parameter_value().string_value
        self._base_frame = self.get_parameter('base_frame').get_parameter_value().string_value
        self._tcp_frame = self.get_parameter('tcp_frame').get_parameter_value().string_value
        self._settle_s = float(self.get_parameter('settle_s').value)
        self._fk_link = self.get_parameter('fk_link').get_parameter_value().string_value
        #: The TCP pose (base frame, [x y z qx qy qz qw]) recorded at teach time, or None for a joints-only pose.
        self._home_tcp: list[float] | None = None

        self._home_joints = list(self.get_parameter('home_joints').get_parameter_value().double_array_value)
        self._home_source = 'the home_joints parameter'

        pose_file = self.get_parameter('home_pose_file').get_parameter_value().string_value
        self._home_pose_file = pathlib.Path(pose_file).expanduser() if pose_file else None
        # A pose taught on the last run outranks the parameter default: it is the more recent and
        # more specific statement of where this task starts, and the operator who recorded it has
        # no other way to make it stick across a bringup.
        taught = self._load_home_pose()
        if taught is not None:
            self._home_joints = taught
            self._home_source = f'the taught pose in {self._home_pose_file}'

        self._cbgroup = ReentrantCallbackGroup()
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._target_pub = self.create_publisher(
            MultiDOFJointTrajectory, self.get_parameter('target_topic').get_parameter_value().string_value, 10
        )
        self._home_pose_pub = self.create_publisher(
            PoseStamped,
            self.get_parameter('home_pose_topic').get_parameter_value().string_value,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self._publish_home_pose()
        self._joint_plan = self.create_client(GetMotionPlan, 'plan_kinematic_path', callback_group=self._cbgroup)
        self._fk = self.create_client(GetPositionFK, 'compute_fk', callback_group=self._cbgroup)
        self._exec = ActionClient(self, ExecuteTrajectory, 'execute_trajectory', callback_group=self._cbgroup)
        self._switch = self.create_client(
            SwitchController, '/controller_manager/switch_controller', callback_group=self._cbgroup
        )
        self.create_service(Trigger, '/polyumi/home', self._on_home, callback_group=self._cbgroup)
        self.create_service(Trigger, '/polyumi/set_home', self._on_set_home, callback_group=self._cbgroup)

        # Cached with our own receive time rather than the message stamp: what set_home needs to
        # know is how long since we last heard anything, and that stays true even for a publisher
        # that leaves header.stamp at zero.
        self._joint_state_lock = threading.Lock()
        self._joint_state: JointState | None = None
        self._joint_state_at = None
        self.create_subscription(JointState, JOINT_STATE_TOPIC, self._on_joint_state, 10, callback_group=self._cbgroup)

        # Latest-goal, skip-while-busy: a concurrent /polyumi/home call while one is already
        # planning/executing is dropped rather than queued.
        self._busy = threading.Lock()

        # Fail loudly at startup rather than on the first /polyumi/home call.
        if not self._joint_plan.wait_for_service(timeout_sec=10.0):
            self.get_logger().error(
                'plan_kinematic_path NOT found after 10s — move_group is probably not running '
                'on this NUC. Start it first: ros2 launch nuc/launch/fr3_move_group.launch.py '
                'robot_ip:=192.168.51.20'
            )
        else:
            self.get_logger().info('move_group found (plan_kinematic_path ready).')

        if not self._exec.wait_for_server(timeout_sec=10.0):
            self.get_logger().error(
                'execute_trajectory action server NOT found after 10s — move_group is probably not '
                'running on this NUC. Start it first: ros2 launch nuc/launch/fr3_move_group.launch.py '
                'robot_ip:=192.168.51.20'
            )
        else:
            self.get_logger().info('move_group found (execute_trajectory ready).')

        self.get_logger().info(
            'fr3_home_service started — /polyumi/home and /polyumi/set_home are up (std_srvs/Trigger).'
        )
        # Logged loudly, every start: a pose taught weeks ago is indistinguishable from the
        # default once the arm is moving, and this line is the only place it is visible before
        # the first trial.
        self.get_logger().info(f'Home pose from {self._home_source}: {self._format_joints(self._home_joints)}')

    def _on_home(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        """
        Move the arm to the home joint pose. THIS MOVES THE ARM.

        An explicit, one-shot operator request, unconditional on anything else — there is no
        streamed-chunk path left for it to be confused with.

        Joint-space, not Cartesian: a Cartesian path from an arbitrary pose back to home is
        happy to drag the gripper straight through the table.
        """
        # Read once: /polyumi/set_home rebinds this attribute (atomically) from another thread,
        # and planning against a different pose than the one length-checked would be worse than
        # either outcome on its own.
        home_joints = self._home_joints
        if len(home_joints) != len(HOME_JOINT_NAMES):
            response.success = False
            response.message = f'home_joints has {len(home_joints)} values, expected {len(HOME_JOINT_NAMES)}'
            self.get_logger().error(response.message)
            return response
        if not self._busy.acquire(blocking=False):
            response.success = False
            response.message = 'busy: a plan/execute is already in flight'
            self.get_logger().warn(f'/polyumi/home refused — {response.message}')
            return response
        try:
            self.get_logger().warn(
                f'/polyumi/home called — MOVING THE ARM to the home pose from {self._home_source}: '
                f'{self._format_joints(home_joints)}'
            )
            # Borrow the arm from the streaming controller if it holds it. Not conditional on
            # having seen it start: this bridge and the controller come up independently, and a
            # switch naming an inactive controller is a no-op, so asking is cheaper than tracking.
            if self._home_tcp is None and self._settle_s > 0:
                # Joints-only pose (an older file, or taught without TF): derive the settle target once, and keep it.
                self._home_tcp = self._fk_tcp(home_joints)
                if self._home_tcp is not None:
                    self.get_logger().info(
                        f'settle target from FK of the taught joints: {self._format_pose(self._home_tcp)}'
                    )
                    if self._home_pose_file is not None and self._home_pose_file.is_file():
                        self._save_home_pose(home_joints, self._home_tcp, source='forward_kinematics')
                    self._publish_home_pose()
            handed_over = self._switch_controllers(activate=MOVEIT_CONTROLLER, deactivate=SERVO_CONTROLLER)
            try:
                trajectory = self._plan_to_joints(home_joints)
                if trajectory is None:
                    response.success = False
                    response.message = 'planning to the home pose failed — see the bridge log'
                    return response
                if self._run_execute(trajectory, HOME_EXECUTE_TIMEOUT_S):
                    response.success = True
                    response.message = f'homed to the pose from {self._home_source}'
                    self.get_logger().info('Homed.')
                else:
                    response.success = False
                    response.message = 'execution failed — see the bridge log'
                return response
            finally:
                # Hand the arm back only if we took it. Leaving the servo deactivated after a
                # failed home would look like the policy silently doing nothing — and that
                # includes a home that itself SUCCEEDED: this must still turn a true `homed`
                # response into a false one if the hand-back is what failed. Mutating `response`
                # here reaches the caller even though `return response` above already fired —
                # Python evaluates that expression to the object reference first, then runs this
                # block, then returns the (now possibly-mutated) object.
                if handed_over and not self._switch_controllers(
                    activate=SERVO_CONTROLLER, deactivate=MOVEIT_CONTROLLER
                ):
                    response.success = False
                    response.message += (
                        f' — but failed to hand the arm back to {SERVO_CONTROLLER}; it is still on '
                        f'{MOVEIT_CONTROLLER} and the policy cannot drive it. Retry the switch '
                        'manually.'
                    )
                elif handed_over and response.success:
                    # The servo now holds the arm where MoveIt left it: close the last millimetres.
                    response.message += ' — ' + self._settle()
        finally:
            self._busy.release()

    # ----------------------------------------------------------------------
    # Cartesian settle
    # ----------------------------------------------------------------------

    def _tcp_pose_now(self) -> list[float] | None:
        """Return the TCP pose in the base frame right now, [x y z qx qy qz qw], or None without TF."""
        try:
            tf = self._tf_buffer.lookup_transform(
                self._base_frame, self._tcp_frame, Time(), timeout=Duration(seconds=TF_TIMEOUT_S)
            )
        except Exception as exc:  # noqa: BLE001 — tf2 raises several unrelated types for "not there"
            self.get_logger().warn(f'no {self._base_frame} -> {self._tcp_frame} transform: {exc}')
            return None
        t, q = tf.transform.translation, tf.transform.rotation
        return [t.x, t.y, t.z, q.x, q.y, q.z, q.w]

    def _publish_home_pose(self) -> None:
        """Latch the taught TCP pose (base frame) for the policy client's start-pose check; nothing without one."""
        if self._home_tcp is None:
            return
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._base_frame
        p, q = msg.pose.position, msg.pose.orientation
        p.x, p.y, p.z, q.x, q.y, q.z, q.w = self._home_tcp
        self._home_pose_pub.publish(msg)

    def _link_to_tcp(self) -> list[float] | None:
        """Return the fixed fk_link -> tcp_frame transform [x y z qx qy qz qw] from TF, or None without it."""
        try:
            tf = self._tf_buffer.lookup_transform(
                self._fk_link, self._tcp_frame, Time(), timeout=Duration(seconds=TF_TIMEOUT_S)
            )
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f'no {self._fk_link} -> {self._tcp_frame} transform: {exc}')
            return None
        t, q = tf.transform.translation, tf.transform.rotation
        return [t.x, t.y, t.z, q.x, q.y, q.z, q.w]

    def _fk_tcp(self, joints: list[float]) -> list[float] | None:
        """Return the TCP pose [x y z qx qy qz qw] in the base frame for `joints`, via move_group's FK, or None."""
        if not self._fk.service_is_ready():
            self.get_logger().warn('compute_fk is not available (move_group down?); homing will not settle.')
            return None
        req = GetPositionFK.Request()
        req.header.frame_id = self._base_frame
        req.fk_link_names = [self._fk_link]
        req.robot_state.joint_state.name = list(HOME_JOINT_NAMES)
        req.robot_state.joint_state.position = [float(v) for v in joints]
        future = self._fk.call_async(req)
        if not self._wait(future, PLAN_TIMEOUT_S):
            self.get_logger().warn('compute_fk timed out; homing will not settle.')
            return None
        resp = future.result()
        if resp is None or resp.error_code.val != MoveItErrorCodes.SUCCESS or not resp.pose_stamped:
            code = None if resp is None else resp.error_code.val
            self.get_logger().warn(f'compute_fk failed (error_code={code}); homing will not settle.')
            return None
        p = resp.pose_stamped[0].pose
        o = p.orientation
        link = [p.position.x, p.position.y, p.position.z, o.x, o.y, o.z, o.w]
        offset = self._link_to_tcp()
        return None if offset is None else compose_pose(link, offset)

    @staticmethod
    def _format_pose(pose) -> str:
        """Render a [x y z qx qy qz qw] pose for a log line."""
        return '[' + ', '.join(f'{v:.4f}' for v in pose) + ']'

    def _settle(self) -> str:
        """
        Stream the servo from where it stands to the taught TCP pose, then measure what is left.

        Returns the clause appended to the home response. Skipped (with the reason) when the settle is off, the
        taught pose carries no TCP pose, or TF has no answer.
        """
        if self._settle_s <= 0:
            return 'settle off (settle_s = 0)'
        if self._home_tcp is None:
            return 'no settle: no TCP pose for the taught joints (TF at teach time and compute_fk both unavailable)'
        start = self._tcp_pose_now()
        if start is None:
            return 'no settle: TF has no TCP pose'
        before = pose_offset(start, self._home_tcp)
        self._target_pub.publish(
            settle_trajectory(
                start,
                self._home_tcp,
                frame_id=self._base_frame,
                joint_name=self._tcp_frame,
                stamp=self.get_clock().now() + Duration(seconds=SETTLE_LEAD_S),
                duration_s=self._settle_s,
            )
        )
        time.sleep(SETTLE_LEAD_S + self._settle_s + SETTLE_EXTRA_WAIT_S)
        now = self._tcp_pose_now()
        if now is None:
            return f'settled toward the taught TCP pose ({before[0]:.1f} mm / {before[1]:.2f} deg off before); TF lost'
        after = pose_offset(now, self._home_tcp)
        clause = (
            f'settled onto the taught TCP pose: {before[0]:.1f} mm / {before[1]:.2f} deg off after the joint move, '
            f'{after[0]:.1f} mm / {after[1]:.2f} deg after the settle'
        )
        if after[0] > SETTLE_WARN_MM or after[1] > SETTLE_WARN_DEG:
            self.get_logger().warn(
                f'{clause} — outside {SETTLE_WARN_MM} mm / {SETTLE_WARN_DEG} deg; is the servo active and the key free?'
            )
        else:
            self.get_logger().info(clause)
        return clause

    # ----------------------------------------------------------------------
    # Teaching the start pose
    # ----------------------------------------------------------------------

    def _on_joint_state(self, msg: JointState) -> None:
        """Cache the latest joint state, with the time we received it."""
        with self._joint_state_lock:
            self._joint_state = msg
            self._joint_state_at = self.get_clock().now()

    def _on_set_home(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        """
        Record the arm's current joint positions as the pose /polyumi/home drives to.

        THIS DOES NOT MOVE THE ARM. Put the arm where trials should start — by hand in Desk's
        guiding mode, or by any other means — and then call this to capture it. Whatever moved
        the arm there is irrelevant: all this reads is /joint_states.

        Joint positions, not a TCP pose, because that is what /polyumi/home replays: capturing
        Cartesian coordinates would leave the elbow free to come back in a different
        configuration, which is exactly the trial-to-trial variation this exists to remove.
        """
        # Refuse mid-home rather than record a pose the arm is merely passing through. This also
        # keeps the two services from interleaving a rebind with a plan.
        if not self._busy.acquire(blocking=False):
            response.success = False
            response.message = 'busy: a plan/execute is already in flight — the arm is moving'
            self.get_logger().warn(f'/polyumi/set_home refused — {response.message}')
            return response
        try:
            positions, problem = self._arm_joints_now()
            if positions is None:
                response.success = False
                response.message = f'cannot read the arm pose: {problem}'
                self.get_logger().error(f'/polyumi/set_home failed — {response.message}')
                return response

            self._home_joints = positions
            self._home_tcp = self._tcp_pose_now()
            self._home_source = 'the pose taught over /polyumi/set_home'
            formatted = self._format_joints(positions)
            if self._home_tcp is None:
                self.get_logger().warn(
                    'set_home: no TCP pose from TF, so /polyumi/home will not settle after the joint move'
                )
            self._publish_home_pose()

            saved, save_problem = self._save_home_pose(positions, self._home_tcp)
            if saved:
                self._home_source = f'the taught pose in {self._home_pose_file}'
            response.success = True
            response.message = f'recorded home pose: {formatted}'
            if not saved:
                # Still a success — the pose is live for this session. Only the persistence
                # failed, and an operator who is told that can re-teach after the next bringup
                # instead of discovering it when the first trial starts somewhere else.
                response.message += f' (in memory only — not saved: {save_problem})'
                self.get_logger().warn(f'/polyumi/set_home could not persist the pose: {save_problem}')
            self.get_logger().info(f'/polyumi/set_home — {response.message}')
            return response
        finally:
            self._busy.release()

    def _arm_joints_now(self) -> tuple[list[float] | None, str]:
        """Return the 7 arm joint positions from the cached joint state, or (None, why not)."""
        with self._joint_state_lock:
            msg = self._joint_state
            received_at = self._joint_state_at
        if msg is None:
            return None, (
                f'nothing has been published on {JOINT_STATE_TOPIC} — is franka_bringup up with '
                'the joint_state_broadcaster spawned?'
            )
        age_s = (self.get_clock().now() - received_at).nanoseconds / 1e9
        if age_s > JOINT_STATE_MAX_AGE_S:
            return None, (
                f'{JOINT_STATE_TOPIC} is stale ({age_s:.1f}s since the last message, limit '
                f'{JOINT_STATE_MAX_AGE_S:.1f}s) — the cached positions are not where the arm is now'
            )
        by_name = dict(zip(msg.name, msg.position))
        missing = [name for name in HOME_JOINT_NAMES if name not in by_name]
        if missing:
            return None, f'{JOINT_STATE_TOPIC} carries no {", ".join(missing)}'
        return [float(by_name[name]) for name in HOME_JOINT_NAMES], ''

    def _load_home_pose(self) -> list[float] | None:
        """Return the taught pose from disk, or None if there is none or it is unusable."""
        if self._home_pose_file is None or not self._home_pose_file.is_file():
            return None
        try:
            doc = yaml.safe_load(self._home_pose_file.read_text())
        except (OSError, yaml.YAMLError) as exc:
            self.get_logger().error(f'Ignoring {self._home_pose_file}: cannot read it ({exc}).')
            return None
        if not isinstance(doc, dict):
            self.get_logger().error(f'Ignoring {self._home_pose_file}: expected a mapping.')
            return None

        names = doc.get('joint_names')
        positions = doc.get('joint_positions')
        # Names are checked, not just the count: a file written against a different joint set
        # would otherwise be replayed onto fr3_joint1..7 by position and home somewhere else
        # entirely.
        if names != HOME_JOINT_NAMES:
            self.get_logger().error(
                f'Ignoring {self._home_pose_file}: joint_names is {names}, expected {HOME_JOINT_NAMES}.'
            )
            return None
        if not isinstance(positions, list) or len(positions) != len(HOME_JOINT_NAMES):
            self.get_logger().error(
                f'Ignoring {self._home_pose_file}: joint_positions must be {len(HOME_JOINT_NAMES)} values.'
            )
            return None
        try:
            joints = [float(value) for value in positions]
        except (TypeError, ValueError) as exc:
            self.get_logger().error(f'Ignoring {self._home_pose_file}: joint_positions is not numeric ({exc}).')
            return None
        # The TCP pose is optional (version 1 files have none) but, when present, must be the frame this node
        # servos: a pose recorded in another TCP frame would settle the arm somewhere else.
        tcp = doc.get('tcp_pose')
        if isinstance(tcp, list) and len(tcp) == 7 and doc.get('tcp_frame') == self._tcp_frame:
            try:
                self._home_tcp = [float(value) for value in tcp]
            except (TypeError, ValueError):
                self._home_tcp = None
        else:
            self._home_tcp = None
            if tcp is not None:
                self.get_logger().warn(
                    f'{self._home_pose_file}: tcp_pose is for {doc.get("tcp_frame")!r}, not {self._tcp_frame!r}; '
                    'homing will not settle. Re-teach with /polyumi/set_home.'
                )
        return joints

    def _save_home_pose(
        self, positions: list[float], tcp_pose: list[float] | None = None, source: str = 'tf_at_teach_time'
    ) -> tuple[bool, str]:
        """Persist the taught pose atomically; return (saved, why not)."""
        if self._home_pose_file is None:
            return False, 'home_pose_file is empty, so persistence is off'
        doc = {
            'version': HOME_POSE_FILE_VERSION,
            'joint_names': HOME_JOINT_NAMES,
            'joint_positions': positions,
            'recorded_at': datetime.datetime.now().astimezone().isoformat(timespec='seconds'),
        }
        if tcp_pose is not None:
            doc['base_frame'] = self._base_frame
            doc['tcp_frame'] = self._tcp_frame
            doc['tcp_pose'] = [float(v) for v in tcp_pose]  # x y z qx qy qz qw in base_frame
            doc['tcp_pose_source'] = source
        header = (
            '# PolyUMI eval start pose, written by /polyumi/set_home (nuc/fr3_home_service.py).\n'
            '# /polyumi/home drives the arm here. Delete this file to fall back to the\n'
            '# home_joints parameter (the SRDF `ready` pose by default).\n'
        )
        try:
            self._home_pose_file.parent.mkdir(parents=True, exist_ok=True)
            # Write-and-rename: a crash partway through a plain write leaves a truncated file that
            # the next startup refuses to parse, silently homing to the SRDF pose instead of the
            # taught one.
            fd, tmp_path = tempfile.mkstemp(dir=str(self._home_pose_file.parent), suffix='.tmp')
            try:
                with os.fdopen(fd, 'w') as handle:
                    handle.write(header)
                    yaml.safe_dump(doc, handle, default_flow_style=False, sort_keys=False)
                    handle.flush()
                    os.fsync(handle.fileno())
                os.replace(tmp_path, self._home_pose_file)
            except BaseException:
                # mkstemp's file outlives a failed write, and a stray .tmp beside the real file
                # is one more thing to explain later.
                try:
                    os.unlink(tmp_path)
                except OSError:
                    pass
                raise
        except OSError as exc:
            return False, f'{self._home_pose_file}: {exc}'
        return True, ''

    @staticmethod
    def _format_joints(positions) -> str:
        """Render joint positions for a log line or a service response."""
        return '[' + ', '.join(f'{value:.4f}' for value in positions) + '] rad'

    def _switch_controllers(self, *, activate: str, deactivate: str) -> bool:
        """
        Swap which controller drives the arm; return whether the switch actually happened.

        STRICT, not BEST_EFFORT: a partial switch would leave the arm with either two controllers
        claiming its effort interfaces or none at all, and the second is indistinguishable from a
        working system that has simply stopped moving.

        A False return is not always an error — asking to deactivate a controller that was never
        spawned fails the same way, which is the normal case when running without the streaming
        controller at all.
        """
        if not self._switch.wait_for_service(timeout_sec=SWITCH_TIMEOUT_S):
            self.get_logger().warn(
                'controller_manager switch_controller not available; leaving controllers as they are.'
            )
            return False

        request = SwitchController.Request()
        request.activate_controllers = [activate]
        request.deactivate_controllers = [deactivate]
        request.strictness = SwitchController.Request.STRICT
        future = self._switch.call_async(request)
        if not self._wait(future, SWITCH_TIMEOUT_S):
            self.get_logger().error(f'switch to {activate} timed out after {SWITCH_TIMEOUT_S}s')
            return False

        ok = bool(future.result() and future.result().ok)
        if ok:
            self.get_logger().info(f'Controller switched: {deactivate} -> {activate}')
        else:
            self.get_logger().info(
                f'Controller switch {deactivate} -> {activate} declined; '
                f'{deactivate} is probably not running. Continuing.'
            )
        return ok

    def _plan_to_joints(self, positions: list[float]) -> RobotTrajectory | None:
        """Plan a collision-checked joint-space move to `positions`; return the trajectory or None."""
        if not self._joint_plan.service_is_ready():
            self.get_logger().error(
                'plan_kinematic_path is NOT available — is move_group running on this NUC? '
                '(ros2 launch nuc/launch/fr3_move_group.launch.py robot_ip:=192.168.51.20)'
            )
            return None

        req = GetMotionPlan.Request()
        mpr = req.motion_plan_request
        mpr.group_name = self._group
        mpr.num_planning_attempts = 10
        mpr.allowed_planning_time = HOME_PLAN_TIME_S
        # Speed is left alone: MotionPlanRequest documents that a scaling factor outside (0,1] —
        # 0.0 included, which is what the unset field holds — is treated as 1.0, so this plans at
        # full speed against the URDF's joint velocity limits and fr3_move_group's
        # max_acceleration. Homing is an operator repositioning the arm, not a policy motion;
        # there is nothing here to run slowly for, and those two limits are the real ceiling.
        goal = Constraints()
        for name, position in zip(HOME_JOINT_NAMES, positions):
            jc = JointConstraint()
            jc.joint_name = name
            jc.position = position
            jc.tolerance_above = HOME_TOLERANCE_RAD
            jc.tolerance_below = HOME_TOLERANCE_RAD
            jc.weight = 1.0
            goal.joint_constraints.append(jc)
        mpr.goal_constraints.append(goal)

        future = self._joint_plan.call_async(req)
        if not self._wait(future, HOME_PLAN_TIME_S + PLAN_TIMEOUT_S):
            self.get_logger().warning('Joint-space planning timed out.')
            return None
        resp = future.result()
        if resp is None or resp.motion_plan_response.error_code.val != MoveItErrorCodes.SUCCESS:
            code = None if resp is None else resp.motion_plan_response.error_code.val
            self.get_logger().warning(f'Joint-space planning failed (error_code={code}).')
            return None
        return resp.motion_plan_response.trajectory

    def _run_execute(self, trajectory: RobotTrajectory, timeout_s: float) -> bool:
        """Execute a planned trajectory via ExecuteTrajectory; block until done."""
        # Same rationale as _plan_to_joints's service_is_ready() check: send_goal_async on a
        # server that isn't there hangs until PLAN_TIMEOUT_S instead of failing immediately,
        # holding the busy lock past when the caller would otherwise give up.
        if not self._exec.server_is_ready():
            self.get_logger().error(
                'execute_trajectory action server is NOT available — is move_group running on this '
                'NUC? (ros2 launch nuc/launch/fr3_move_group.launch.py robot_ip:=192.168.51.20)'
            )
            return False
        goal = ExecuteTrajectory.Goal()
        goal.trajectory = trajectory
        gf = self._exec.send_goal_async(goal)
        if not self._wait(gf, PLAN_TIMEOUT_S):
            self.get_logger().warning('Execute goal submission timed out.')
            return False
        gh = gf.result()
        if gh is None or not gh.accepted:
            self.get_logger().warning('Execute goal rejected.')
            return False
        rf = gh.get_result_async()
        if not self._wait(rf, timeout_s):
            # Cancel, and wait for the abort to land. Returning here releases the caller's busy
            # lock, and an uncancelled goal keeps driving the arm — so a follow-up /polyumi/home
            # would plan from a start state the arm has already left. Bounded, because a server
            # that ignores the cancel must not wedge the bridge instead.
            self.get_logger().warning(f'Execution timed out after {timeout_s:.0f}s — cancelling.')
            gh.cancel_goal_async()
            if not self._wait(rf, CANCEL_TIMEOUT_S):
                self.get_logger().error(
                    'Cancel did not take effect — the arm may still be moving. Stop it from the '
                    'Desk UI before sending anything else.'
                )
            return False
        res = rf.result()
        if res is None or res.result.error_code.val != MoveItErrorCodes.SUCCESS:
            code = None if res is None else res.result.error_code.val
            self.get_logger().warning(f'Execution failed (error_code={code}).')
            return False
        return True

    @staticmethod
    def _wait(future, timeout_s: float) -> bool:
        """Block until future completes or times out (node spins under a MultiThreadedExecutor)."""
        done = threading.Event()
        future.add_done_callback(lambda _f: done.set())
        return done.wait(timeout=timeout_s)


def main():
    """Spin the bridge node under a multithreaded executor."""
    rclpy.init()
    node = Fr3HomeService()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
