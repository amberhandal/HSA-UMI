"""
Republish a camera's Image stream with ``header.stamp`` set to the instant each frame arrives.

usb_cam 0.8.1 stamps frames on a clock that sits a few hundred ms behind the node clock, by an
amount that changes every time it starts (EE Arducam OV9782 at 640x480, measured 2026-11-11: 780,
684 and 367 ms in three runs), and its frame-to-frame stamps jitter more than the arrival times (std
7.0 vs 2.6 ms at 30 Hz). The recorder samples TF at ``stamp - latency.camera`` and the policy client
drops frames older than ``max_image_age_s``, so both need a stamp on the node clock. The arrival
time is that stamp; the camera's photon -> arrival delay is ``latency.camera`` / ``latency.gopro``,
measured with ``latency_probe mode:=camera`` on this topic.

``blue_gain`` scales the blue channel of every frame (1.0 = unchanged). The camera's white balance
bottoms out at 2800 K, still too yellow under warm light; every consumer's frames pass through this
node, so recording and rollout get the same correction.

    ros2 run hsa_ros2 restamp_image --ros-args -p in_topic:=/ee_cam/image_raw -p out_topic:=/camera/color/image_raw
"""

from __future__ import annotations

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image

#: Index of the blue channel in each supported 3-channel encoding.
BLUE_CHANNEL = {'rgb8': 2, 'bgr8': 0}


def black_row_fraction(data: bytes, height: int, width: int, encoding: str, step: int = 8) -> float:
    """
    Fraction of the frame's rows (every ``step``-th row sampled) that are entirely zero.

    A USB camera on a failing cable delivers frames whose lower part is black (a truncated MJPEG decodes to zeros):
    such a frame is not a stale frame and would otherwise reach the policy as a valid observation.
    """
    ch = 3 if encoding in ('rgb8', 'bgr8') else 1
    arr = np.frombuffer(data, dtype=np.uint8)
    if arr.size != height * width * ch:
        return 0.0
    rows = arr.reshape(height, width * ch)[::step]
    return float(np.mean(~rows.any(axis=1)))


def scale_blue(data: bytes, height: int, width: int, encoding: str, gain: float) -> bytes:
    """Return the frame's bytes with its blue channel multiplied by ``gain`` and clipped to 255."""
    img = np.frombuffer(data, dtype=np.uint8).reshape(height, width, 3).copy()
    c = BLUE_CHANNEL[encoding]
    img[:, :, c] = np.minimum(img[:, :, c] * gain, 255.0).astype(np.uint8)
    return img.tobytes()


class RestampImage(Node):
    """Copy each Image to ``out_topic`` with the arrival time as its stamp (and the blue gain applied)."""

    def __init__(self) -> None:
        """Set up the node."""
        super().__init__('restamp_image')
        self.declare_parameter('in_topic', '/ee_cam/image_raw')
        self.declare_parameter('out_topic', '/camera/color/image_raw')
        # Replaces header.frame_id when set; the recorder writes it to each episode's sidecar as camera0_frame_id.
        self.declare_parameter('frame_id', '')
        self.declare_parameter('blue_gain', 1.0)
        # Drop a frame when more than this fraction of its rows are all black (a truncated frame off a bad cable);
        # 0 disables. Dropped frames are counted and reported every few seconds.
        self.declare_parameter('max_black_rows', 0.1)
        self._frame_id = str(self.get_parameter('frame_id').value)
        self._blue_gain = float(self.get_parameter('blue_gain').value)
        self._max_black = float(self.get_parameter('max_black_rows').value)
        self._dropped = 0
        if self._blue_gain <= 0.0:
            raise ValueError(f'blue_gain must be > 0, not {self._blue_gain}')
        # Depth 1, reliable: what the recorder and policy_client_node subscribe with.
        self._pub = self.create_publisher(Image, str(self.get_parameter('out_topic').value), 1)
        self.create_subscription(Image, str(self.get_parameter('in_topic').value), self._cb, 1)
        self.get_logger().info(
            f'restamp_image: {self.get_parameter("in_topic").value} -> {self._pub.topic_name} '
            f'(stamp = arrival time, blue_gain {self._blue_gain:g})'
        )

    def _cb(self, msg: Image) -> None:
        if self._max_black > 0:
            frac = black_row_fraction(bytes(msg.data), msg.height, msg.width, msg.encoding)
            if frac > self._max_black:
                self._dropped += 1
                self.get_logger().warning(
                    f'dropped a truncated frame ({frac:.0%} black rows; {self._dropped} so far): the camera cable',
                    throttle_duration_sec=2.0,
                )
                return
        msg.header.stamp = self.get_clock().now().to_msg()
        if self._frame_id:
            msg.header.frame_id = self._frame_id
        if self._blue_gain != 1.0:
            if msg.encoding in BLUE_CHANNEL:
                msg.data = scale_blue(bytes(msg.data), msg.height, msg.width, msg.encoding, self._blue_gain)
            else:
                self.get_logger().warning(
                    f'blue_gain not applied to encoding {msg.encoding!r}', throttle_duration_sec=10.0
                )
        self._pub.publish(msg)


def main() -> None:
    """Run the node."""
    from rclpy.executors import ExternalShutdownException

    rclpy.init()
    node = RestampImage()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
