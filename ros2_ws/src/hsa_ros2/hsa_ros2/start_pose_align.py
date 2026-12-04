"""
Print, twice a second, how far the TCP is from a reference start pose, so the arm can be teleoperated onto it and the
pose taught as the home (`/polyumi/set_home`).

The policies were trained on demos that all began from one start pose; a home taught later sits 11 deg from it,
and from there the key approaches the lock at a different angle. Drive the puck until the offsets read under
2 mm / 1 deg, then call set_home with a new home name.

    python3 -m hsa_ros2.start_pose_align --ros-args --params-file ros2_ws/src/hsa_ros2/config/robots/fr3_hsa.yaml \\
        -p ref:="[0.4682, -0.4445, 0.3011, 1.3404, 0.7738, -0.8051]"   # the v2 demos' median start (base xyz m, rotvec rad)
"""

from __future__ import annotations

import numpy as np
import rclpy
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from tf2_ros import Buffer, TransformListener


class StartPoseAlign(Node):
    def __init__(self):
        super().__init__('start_pose_align')
        self.declare_parameter('base_frame', 'fr3_link0')
        self.declare_parameter('tcp_frame', 'hsa_tcp')
        self.declare_parameter('ref', [0.4682, -0.4445, 0.3011, 1.3404, 0.7738, -0.8051])
        # True: take the reference from the home service's latched pose (/polyumi/home_pose) instead of `ref`.
        self.declare_parameter('from_home_topic', False)
        self._base = str(self.get_parameter('base_frame').value)
        self._tcp = str(self.get_parameter('tcp_frame').value)
        ref = np.asarray(self.get_parameter('ref').value, dtype=float)
        self._ref_p, self._ref_r = ref[:3], Rotation.from_rotvec(ref[3:])
        self._have_ref = not bool(self.get_parameter('from_home_topic').value)
        if not self._have_ref:
            from geometry_msgs.msg import PoseStamped
            from rclpy.qos import DurabilityPolicy, QoSProfile

            self.create_subscription(
                PoseStamped, '/polyumi/home_pose', self._on_home,
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
            )
        self._buf = Buffer()
        self._listener = TransformListener(self._buf, self)
        self.create_timer(0.5, self._tick)
        self.get_logger().info(
            'reference from the home service' if not self._have_ref
            else f'reference {np.round(ref, 4).tolist()}; drive the puck until the offsets are under 2 mm / 1 deg'
        )

    def _on_home(self, msg) -> None:
        p, q = msg.pose.position, msg.pose.orientation
        self._ref_p = np.array([p.x, p.y, p.z])
        self._ref_r = Rotation.from_quat([q.x, q.y, q.z, q.w])
        if not self._have_ref:
            self.get_logger().info(f'home from the service: {np.round(self._ref_p, 4).tolist()}')
        self._have_ref = True

    def _tick(self) -> None:
        if not self._have_ref:
            self.get_logger().warning('waiting for /polyumi/home_pose from the home service', throttle_duration_sec=5.0)
            return
        try:
            tf = self._buf.lookup_transform(self._base, self._tcp, rclpy.time.Time())
        except Exception as e:  # noqa: BLE001
            self.get_logger().warning(f'no {self._base} -> {self._tcp} yet: {e}', throttle_duration_sec=5.0)
            return
        t, q = tf.transform.translation, tf.transform.rotation
        p = np.array([t.x, t.y, t.z])
        r = Rotation.from_quat([q.x, q.y, q.z, q.w])
        dp_base = (self._ref_p - p) * 1e3  # move the TCP by this (base frame) to reach the reference
        dp_tool = r.inv().apply(dp_base)  # the same, in the key's frame: x/y across the key, z along it
        drot = (r.inv() * self._ref_r).as_rotvec()  # rotate the tool by this (tool frame) to reach the reference
        ang = np.degrees(np.linalg.norm(drot))
        ok = np.linalg.norm(dp_base) < 2.0 and ang < 1.0
        self.get_logger().info(
            f'to reference: move {np.round(dp_base, 1).tolist()} mm (base)  = {np.round(dp_tool, 1).tolist()} mm (key frame)  | '
            f'rotate {ang:.1f} deg about tool axis {np.round(drot / max(ang, 1e-6) * np.degrees(1), 2).tolist()} '
            f'{"  <-- ALIGNED, call /polyumi/set_home" if ok else ""}'
        )


def main() -> None:
    rclpy.init()
    node = StartPoseAlign()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
