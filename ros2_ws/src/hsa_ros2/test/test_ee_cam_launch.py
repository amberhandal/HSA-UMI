"""
The EE camera launch and the per-camera configs: no camera, no ROS graph.

    bash -c 'unset VIRTUAL_ENV; source /opt/ros/kilted/setup.bash && cd ~/hsa-ws/HSA-UMI/ros2_ws/src/hsa_ros2 \
      && /usr/bin/python3 -m pytest test/test_ee_cam_launch.py -q'
"""

import importlib.util
import pathlib
import xml.etree.ElementTree as ET

from launch import LaunchContext
from launch.actions import TimerAction
from launch_ros.actions import Node
import pytest
import yaml

PKG = pathlib.Path(__file__).resolve().parents[1]


def _module():
    spec = importlib.util.spec_from_file_location('ee_cam_launch', PKG / 'launch' / 'ee_cam.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _actions(tmp_path, exposure='100', white_balance='4600', saturation='90', blue_gain='1.0', device=None):
    m = _module()
    if device is None:
        device = tmp_path / 'video99'
        device.touch()
    ctx = LaunchContext()
    ctx.launch_configurations.update(
        {
            'video_device': str(device),
            'framerate': '30.0',
            'exposure': exposure,
            'white_balance': white_balance,
            'saturation': saturation,
            'blue_gain': blue_gain,
        }
    )
    return m._launch(ctx)


def test_v4l2_controls_fix_exposure_and_white_balance():
    """Nonzero values switch each control to manual and set it; 0 leaves that one on auto."""
    m = _module()
    assert m.v4l2_controls(100, 4600) == [
        '--set-ctrl=brightness=0',
        '--set-ctrl=auto_exposure=1',
        '--set-ctrl=exposure_time_absolute=100',
        '--set-ctrl=white_balance_automatic=0',
        '--set-ctrl=white_balance_temperature=4600',
    ]
    assert m.v4l2_controls(0, 4600) == [
        '--set-ctrl=brightness=0',
        '--set-ctrl=white_balance_automatic=0',
        '--set-ctrl=white_balance_temperature=4600',
    ]
    assert m.v4l2_controls(0, 0) == ['--set-ctrl=brightness=0']


def test_v4l2_controls_sets_saturation_unless_negative():
    """Saturation is set whenever it is >= 0 (0 is a valid, grey value); -1 leaves the camera's own."""
    m = _module()
    assert m.v4l2_controls(0, 0, 70) == ['--set-ctrl=brightness=0', '--set-ctrl=saturation=70']
    assert m.v4l2_controls(0, 0, 0) == ['--set-ctrl=brightness=0', '--set-ctrl=saturation=0']
    assert m.v4l2_controls(0, 0, -1) == ['--set-ctrl=brightness=0']


def test_launch_starts_camera_restamp_and_controls(tmp_path):
    """usb_cam + restamp_image, and the v4l2-ctl timer when a control is fixed."""
    actions = _actions(tmp_path)
    nodes = [a for a in actions if isinstance(a, Node)]
    assert sorted(n.node_executable for n in nodes) == ['restamp_image', 'usb_cam_node_exe']
    assert any(isinstance(a, TimerAction) for a in actions)


def test_missing_camera_fails_with_its_path(tmp_path):
    """An unplugged camera is named in the error instead of usb_cam's list of other devices."""
    with pytest.raises(RuntimeError, match='video42'):
        _actions(tmp_path, device=tmp_path / 'video42')


def test_every_camera_type_has_a_camera_config():
    """camera.launch.xml's camera types each have config/cameras/<type>.yaml (inference.launch.xml loads it)."""
    root = ET.parse(PKG / 'launch' / 'camera.launch.xml').getroot()
    desc = next(a for a in root.iter('arg') if a.get('name') == 'camera_type').get('description')
    types = [t.strip() for t in desc.split('|')]
    assert types == ['ee_cam', 'realsense']
    for t in types:
        assert (PKG / 'config' / 'cameras' / f'{t}.yaml').is_file()


def test_realsense_latencies_agree():
    """The recorder's latency.camera and the client's latency.gopro are one quantity under two names."""
    cfg = yaml.safe_load((PKG / 'config' / 'cameras' / 'realsense.yaml').read_text())
    lat = cfg['/**']['ros__parameters']['latency']
    assert lat['camera'] == lat['gopro'] == 0.030


def test_ee_cam_defaults_agree():
    """recorder.yaml and inference.yaml carry the same EE camera latency (config/cameras/ee_cam.yaml is empty)."""
    rec = yaml.safe_load((PKG / 'config' / 'recorder.yaml').read_text())['/**']['ros__parameters']['latency']
    inf = yaml.safe_load((PKG / 'config' / 'inference.yaml').read_text())['/**']['ros__parameters']['latency']
    assert rec['camera'] == inf['gopro']


def test_auto_everything_with_saturation_left_only_resets_brightness(tmp_path):
    """Exposure 0, white balance 0 and saturation -1: v4l2-ctl still runs, to put the drifting brightness back to 0."""
    actions = _actions(tmp_path, exposure='0', white_balance='0', saturation='-1')
    assert sum(isinstance(a, TimerAction) for a in actions) == 1
    assert _module().v4l2_controls(0, 0, -1) == ['--set-ctrl=brightness=0']
