"""
The EE camera: the colour Arducam OV9782 on the end effector, looking down the key at the hole.

Publishes ``/camera/color/image_raw`` (rgb8, 640x480, 30 Hz), the topic the recorder stores as
``camera0_rgb`` and the policy client sends as ``camera0_rgb``. Three processes:

* ``usb_cam`` on ``/ee_cam/image_raw``. MJPEG decoded to rgb8; 640x480 is 4:3, so the shared pixel
  contract (centre-crop to 4:3, INTER_AREA resize to 224x224) is a pure resize. The native 1280x800
  is 16:10 and would lose its sides to the crop.
* ``restamp_image`` -> ``/camera/color/image_raw`` with the arrival time as the stamp (usb_cam's own
  stamps run hundreds of ms behind the node clock; see restamp_image.py).
* ``v4l2-ctl``, 3 s after the camera opens: fixed exposure and white balance, then prints every
  control so the camera pane shows what was applied. usb_cam's own exposure/white-balance
  parameters use the old V4L2 control names and do nothing on this camera. Recording and rollout
  must run the same values: an auto-exposed camera at record time and a manual one at rollout
  give the policy images it never saw.

    ros2 launch hsa_ros2 ee_cam.launch.py
    ros2 launch hsa_ros2 ee_cam.launch.py exposure:=150 white_balance:=5000
    ros2 topic hz /camera/color/image_raw        # expect ~30 Hz

Launch arguments:
  video_device   default the OV9782's /dev/v4l/by-id path (/dev/videoN moves between boots)
  framerate      30 (store_every_n_frames 1 -> obs_down_sample_steps 3, as with the RealSense)
  exposure       100 us units, 1-333 at 30 fps (100 = 10 ms); 0 = leave the camera's auto exposure
  white_balance  kelvin, 2800-6500 (lower = bluer); 0 = leave auto white balance
  saturation     0-128 (90 = the camera's default); set at every start so a live change cannot carry over; -1 = leave
  blue_gain      restamp_image multiplies the blue channel (1.0 = unchanged; >1 bluer, past what 2800 K reaches)
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

EE_CAM_BY_ID = '/dev/v4l/by-id/usb-Arducam_Technology_Co.__Ltd._Arducam_OV9782_USB_Camera_UC852-video-index0'


def v4l2_controls(exposure: int, white_balance: int, saturation: int = -1) -> list[str]:
    """
    ``--set-ctrl`` arguments for a fixed exposure / white balance / saturation.

    exposure or white_balance 0 leaves that one on the camera's auto; saturation < 0 leaves it as it is. The
    camera's brightness offset is always put back to its default (0): the OV9782 keeps the last value set on it
    across sessions, and an offset of +50 of 64 made exposure 60 look like exposure 100.
    """
    ctrls = ['--set-ctrl=brightness=0']
    if exposure > 0:
        # auto_exposure 1 = manual; 3 (the camera's default) = aperture priority.
        ctrls += ['--set-ctrl=auto_exposure=1', f'--set-ctrl=exposure_time_absolute={exposure}']
    if white_balance > 0:
        ctrls += ['--set-ctrl=white_balance_automatic=0', f'--set-ctrl=white_balance_temperature={white_balance}']
    if saturation >= 0:
        ctrls.append(f'--set-ctrl=saturation={saturation}')
    return ctrls


def _launch(context):
    device = LaunchConfiguration('video_device').perform(context)
    # usb_cam resolves a symlink by prepending /dev/ to its target ('../../video4'), which fails.
    real = os.path.realpath(device)
    if not os.path.exists(real):
        raise RuntimeError(f'EE camera {device} not found; is the Arducam plugged in? (v4l2-ctl --list-devices)')
    exposure = int(LaunchConfiguration('exposure').perform(context))
    white_balance = int(LaunchConfiguration('white_balance').perform(context))
    saturation = int(LaunchConfiguration('saturation').perform(context))
    blue_gain = float(LaunchConfiguration('blue_gain').perform(context))

    camera = Node(
        package='usb_cam',
        executable='usb_cam_node_exe',
        name='usb_cam',
        namespace='ee_cam',
        output='screen',
        # usb_cam exits on 'Unable to start stream' when the device is still held (a camera launch stopped a moment
        # earlier); retry instead of leaving the pipeline without frames.
        respawn=True,
        respawn_delay=2.0,
        parameters=[
            {
                'video_device': real,
                'pixel_format': 'mjpeg2rgb',
                'image_width': 640,
                'image_height': 480,
                'framerate': float(LaunchConfiguration('framerate').perform(context)),
                'io_method': 'mmap',
                'camera_name': 'ee_cam',
                'frame_id': 'ee_cam',
            }
        ],
    )
    restamp = Node(
        package='hsa_ros2',
        executable='restamp_image',
        name='ee_cam_restamp',
        output='screen',
        parameters=[
            {
                'in_topic': '/ee_cam/image_raw',
                'out_topic': '/camera/color/image_raw',
                'frame_id': 'ee_cam',
                'blue_gain': blue_gain,
            }
        ],
    )
    actions = [camera, restamp]
    ctrls = v4l2_controls(exposure, white_balance, saturation)
    if ctrls:
        actions.append(
            TimerAction(
                period=3.0,
                actions=[
                    ExecuteProcess(
                        cmd=[
                            'bash',
                            '-c',
                            f'v4l2-ctl -d {real} {" ".join(ctrls)} && v4l2-ctl -d {real} -C '
                            'brightness,auto_exposure,exposure_time_absolute,white_balance_automatic,white_balance_temperature,'
                            'saturation,gain',
                        ],
                        name='ee_cam_controls',
                        output='screen',
                    )
                ],
            )
        )
    return actions


def generate_launch_description():
    """EE camera: usb_cam + restamp_image + fixed exposure / white balance."""
    return LaunchDescription(
        [
            DeclareLaunchArgument('video_device', default_value=EE_CAM_BY_ID),
            DeclareLaunchArgument('framerate', default_value='30.0'),
            DeclareLaunchArgument('exposure', default_value='100'),
            DeclareLaunchArgument('white_balance', default_value='4600'),
            DeclareLaunchArgument('saturation', default_value='90'),
            DeclareLaunchArgument('blue_gain', default_value='1.0'),
            OpaqueFunction(function=_launch),
        ]
    )
