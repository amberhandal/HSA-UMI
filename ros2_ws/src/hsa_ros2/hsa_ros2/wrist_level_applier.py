"""
Wrist level applier: drive the ODrive HSA wrist from the policy's stiffness output during a rollout.

policy_client_node publishes the action's gripper slot as a JointTrajectory on /polyumi/target_gripper (one point
per action step, positions[0] = the policy's value; with gripper_max_width_m 1.0 in inference.yaml the value is
the level 0..1 unclamped). This node turns each chunk into a wrist command the way the sim client's ZApplier does:
the median of the chunk's executed steps is snapped to the nearest configured level, a switch is taken only when the
nearest level changes and not again within hold_s, and the command is ramped to the level's extension angle on the
wrist's joint_commands topic. The applied level (angle / top) goes out on /hsa/wrist_level every tick for the
recorder's action slot, and every switch is logged (and appended as a JSON line to log_path when set).

    python3 -m hsa_ros2.wrist_level_applier --ros-args --params-file $(ros2 pkg prefix --share hsa_ros2)/config/wrist_applier.yaml
    ... -p execute:=false     # log what it would do, command nothing (dry run; use with the client's dry run and
                              # input_topic:=/polyumi/target_gripper_preview)
"""

from __future__ import annotations

import json
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, Float32MultiArray
from trajectory_msgs.msg import JointTrajectory

from hsa_ros2.wrist_level_math import Ramp, SwitchGate, chunk_value, nearest_level

WRIST_JOINTS = [f'hsa_{i}' for i in range(1, 7)]


class WristLevelApplier(Node):
    def __init__(self):
        super().__init__('wrist_level_applier')
        p = self.declare_parameter
        p('input_topic', '/polyumi/target_gripper')  # the client's gripper-slot chunks (or _preview in a dry run)
        p('command_topic', '/hsa_odrive_control/joint_commands')  # Float32MultiArray, six extension angles (deg)
        p('state_topic', '/hsa/wrist/state')  # hsa_wrist_msgs/WristState: where the ramp starts from
        p('wrist_level_topic', '/hsa/wrist_level')  # applied level 0..1, for the recorder's action slot
        p('levels_deg', [0.0, 60.0, 120.0, 180.0, 270.0])  # the levels a policy value snaps to
        p('top_deg', 270.0)  # the angle a value of 1.0 means (the recorder's top level)
        p('ramp_deg_per_s', 120.0)
        p('hold_s', 2.5)  # no second switch within this of the last one (the longest ramp, 270->0, takes 2.25 s)
        p('points_per_chunk', 8)  # the steps executed before the next re-plan (n_action_steps)
        # Which part of the chunk to obey: 'executed' = the median of the first points_per_chunk steps, 'end' = the
        # median of the chunk's last quarter. A policy that cannot see the wrist's state predicts a switch as a ramp
        # late in every chunk ("stiffen in 1 s"); with 'executed' that switch never falls inside the executed steps
        # and is re-predicted for ever, so 'end' is the default.
        p('chunk_point', 'end')
        p('tick_hz', 50.0)
        p('execute', True)  # false: decide and log, publish nothing to the wrist
        p('start_level', -1)  # index to hold before the first chunk (-1 = leave the wrist where it is)
        p('log_path', '')  # JSON lines of every switch (empty = log only)
        # No chunk for this long = the trial is over: stop commanding the wrist (so the GUI / teleop can move it
        # between trials) and forget the level, so the next trial's first chunk is taken and the ramp re-seeds
        # from the measured extension. 0 = never release.
        p('idle_release_s', 3.0)
        # A level other than the current one is taken only when it is nearer by more than this (deg): the policy's
        # value sitting at a midpoint would otherwise flip the wrist every hold period.
        p('hysteresis_deg', 25.0)
        # A new level is taken only when it is the majority of the last `confirm_chunks` chunks' requests (a
        # diffusion policy samples one mode per re-plan; with a bimodal stiffness it would flip the wrist each chunk).
        p('confirm_chunks', 4)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self._levels = [float(v) for v in g('levels_deg')]
        self._top = float(g('top_deg'))
        self._n = int(g('points_per_chunk'))
        self._chunk_point = str(g('chunk_point'))
        self._execute = bool(g('execute'))
        self._hz = float(g('tick_hz'))
        self._gate = SwitchGate(float(g('hold_s')))
        self._ramp: Ramp | None = None
        self._rate = float(g('ramp_deg_per_s'))
        self._reported_deg: float | None = None
        self._target_deg: float | None = None
        self._last_value = float('nan')
        self._n_chunks = 0
        self._log_path = str(g('log_path'))
        self._idle_release = float(g('idle_release_s'))
        self._hyst = float(g('hysteresis_deg'))
        self._confirm = max(1, int(g('confirm_chunks')))
        self._recent: list[int] = []  # the last confirm_chunks requested levels
        self._last_sent_deg: float | None = None
        self._foreign = 0  # commands on the wrist topic that are not ours
        self._last_chunk_t: float | None = None
        self._t0 = time.time()

        self._cmd_pub = self.create_publisher(Float32MultiArray, str(g('command_topic')), 10) if self._execute else None
        self._level_pub = self.create_publisher(Float32, str(g('wrist_level_topic')), 10)
        self.create_subscription(JointTrajectory, str(g('input_topic')), self._chunk_cb, 10)
        self.create_subscription(Float32MultiArray, str(g('command_topic')), self._command_seen_cb, 10)
        try:
            from hsa_wrist_msgs.msg import WristState

            self.create_subscription(WristState, str(g('state_topic')), self._state_cb, 10)
        except ImportError:
            self.get_logger().warning(
                'hsa_wrist_msgs not importable (source the wrist_control workspace): the ramp starts from the first '
                'level instead of the measured extension'
            )
        start = int(g('start_level'))
        if 0 <= start < len(self._levels):
            self._gate.request(start, 0.0)
            self._target_deg = self._levels[start]
        self.create_timer(1.0 / self._hz, self._tick)
        self.create_timer(1.0, self._check_publishers)
        self.get_logger().info(
            f'levels {self._levels} deg (1.0 = {self._top:.0f}), ramp {self._rate:.0f} deg/s, hold {self._gate.hold_s} s, '
            f'{"EXECUTING on " + str(g("command_topic")) if self._execute else "DRY RUN (no wrist commands)"}; '
            f'listening on {g("input_topic")}'
        )

    # -- inputs --------------------------------------------------------------------------------
    def _state_cb(self, msg) -> None:
        cmd = np.asarray(msg.command_deg, dtype=float)
        ext = np.asarray(msg.extension_deg, dtype=float)
        if cmd.size and np.all(np.isfinite(cmd)):
            self._reported_deg = float(np.mean(cmd))
        elif ext.size and np.all(np.isfinite(ext)):
            self._reported_deg = float(np.mean(ext))

    def _chunk_cb(self, msg: JointTrajectory) -> None:
        values = [pt.positions[0] for pt in msg.points if pt.positions]
        if not values:
            return
        self._n_chunks += 1
        self._last_chunk_t = time.time()
        if self._chunk_point == 'end':
            tail = values[-max(1, len(values) // 4):]
            value = chunk_value(tail, len(tail))
        else:
            value = chunk_value(values, self._n)
        self._last_value = value
        level = nearest_level(value, self._levels, self._top, current=self._gate.current, hysteresis_deg=self._hyst)
        now = time.time() - self._t0
        before = self._gate.current
        self._recent = (self._recent + [level])[-self._confirm:]
        if before is not None and level != before:
            votes = self._recent.count(level)
            if len(self._recent) < self._confirm or votes * 2 <= self._confirm:
                self.get_logger().info(
                    f'chunk asks for level {level} ({self._levels[level]:.0f} deg, value {value:.3f}): '
                    f'{votes}/{len(self._recent)} of the last chunks agree, keeping {before}',
                    throttle_duration_sec=2.0,
                )
                return
        if self._gate.request(level, now):
            if self._gate.current != before:
                self._target_deg = self._levels[self._gate.current]
                self._log_switch(now, before, self._gate.current, value)
        elif self._n_chunks % 5 == 0:
            self.get_logger().info(
                f'chunk asks for level {level} ({self._levels[level]:.0f} deg, value {value:.3f}) within the hold; '
                f'keeping {self._gate.current}',
                throttle_duration_sec=2.0,
            )

    def _log_switch(self, now: float, before, after: int, value: float) -> None:
        self.get_logger().info(
            f'switch {before} -> {after}: {self._levels[after]:.0f} deg (policy value {value:.3f}) at t={now:.1f} s; '
            f'switches so far {self._gate.n_switches}'
        )
        if self._log_path:
            with open(self._log_path, 'a') as f:
                f.write(json.dumps(dict(t=round(now, 3), wall=time.time(), from_level=before, to_level=after,
                                        deg=self._levels[after], value=round(value, 4))) + '\n')

    def _command_seen_cb(self, msg: Float32MultiArray) -> None:
        """Every command on the wrist topic: one that is not the angle we last sent came from someone else."""
        if self._cmd_pub is None or self._target_deg is None or not msg.data:
            return
        if self._last_sent_deg is None or abs(float(msg.data[0]) - self._last_sent_deg) > 0.6:
            self._foreign += 1

    def _check_publishers(self) -> None:
        """Commands from another node (the joint GUI's Publishing, the teleop) fight this node: say so, loudly."""
        n, self._foreign = self._foreign, 0
        if n:
            self.get_logger().error(
                f'{n} wrist command(s)/s from ANOTHER node on {self._cmd_pub.topic_name}: the wrist is being yanked '
                'between two commands. Turn the joint GUI\'s Publishing OFF / park the teleop, and discard this trial.'
            )

    # -- output --------------------------------------------------------------------------------
    def _release(self) -> None:
        self.get_logger().info(
            f'no chunk for {self._idle_release:.0f} s: releasing the wrist ({self.summary()}); the next trial re-seeds'
        )
        self._target_deg, self._ramp, self._last_chunk_t = None, None, None
        self._gate = SwitchGate(self._gate.hold_s)
        self._recent = []

    def _tick(self) -> None:
        if (self._target_deg is not None and self._idle_release > 0 and self._last_chunk_t is not None
                and time.time() - self._last_chunk_t > self._idle_release):
            self._release()
        if self._target_deg is None:
            return  # nothing requested yet (or released between trials): leave the wrist where it is
        if self._ramp is None:
            start = self._reported_deg if self._reported_deg is not None else self._levels[0]
            self._ramp = Ramp(float(np.clip(start, min(self._levels), max(self._levels))), self._rate)
            self.get_logger().info(f'ramp starts at {self._ramp.position:.0f} deg')
        deg = self._ramp.step(self._target_deg, 1.0 / self._hz)
        if self._cmd_pub is not None:
            self._last_sent_deg = deg
            self._cmd_pub.publish(Float32MultiArray(data=[deg] * len(WRIST_JOINTS)))
        self._level_pub.publish(Float32(data=float(np.clip(self._target_deg / (self._top or 1.0), 0.0, 1.0))))

    def summary(self) -> str:
        return (f'{self._n_chunks} chunks, {self._gate.n_switches} switches, {self._gate.n_rejected} rejected in the hold, '
                f'final level {self._gate.current}')


def main() -> None:
    from rclpy.executors import ExternalShutdownException

    rclpy.init()
    node = WristLevelApplier()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.get_logger().info(node.summary())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
