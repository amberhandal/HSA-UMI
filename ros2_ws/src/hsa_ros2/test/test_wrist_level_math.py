"""
Unit tests for the wrist level applier's ROS-free arithmetic.

    cd ~/hsa-ws/HSA-UMI/ros2_ws/src/hsa_ros2 && PYTHONPATH=. pytest test/test_wrist_level_math.py -q
"""

import math

from hsa_ros2.wrist_level_math import Ramp, SwitchGate, chunk_value, nearest_level

LEVELS = [0.0, 60.0, 120.0, 180.0, 270.0]
TOP = 270.0


def test_nearest_level_snaps_recorded_values_back_to_their_levels():
    # the recorder stores angle / 270: these are exactly the values in the hardware demos
    assert nearest_level(0.0, LEVELS, TOP) == 0
    assert nearest_level(0.222, LEVELS, TOP) == 1
    assert nearest_level(0.444, LEVELS, TOP) == 2
    assert nearest_level(0.667, LEVELS, TOP) == 3
    assert nearest_level(1.0, LEVELS, TOP) == 4


def test_nearest_level_clamps_and_handles_nan():
    assert nearest_level(1.3, LEVELS, TOP) == 4
    assert nearest_level(-0.2, LEVELS, TOP) == 0
    assert nearest_level(float('nan'), LEVELS, TOP) == 0  # stiff is the safe side
    assert nearest_level(0.55, LEVELS, TOP) == 2  # 148.5 deg: nearer 120 than 180


def test_chunk_value_is_the_median_of_the_executed_steps():
    assert chunk_value([0.44, 0.45, 0.43, 1.0, 1.0, 1.0, 1.0, 1.0, 0.0, 0.0], 8) == 1.0
    assert chunk_value([0.44, 0.45, 0.43, 0.44, 1.0, 0.44, 0.44, 0.44], 8) == 0.44  # one stray step ignored
    assert chunk_value([float('nan'), 0.7], 8) == 0.7
    assert math.isnan(chunk_value([], 8))


def test_switch_gate_takes_the_first_request_and_holds():
    g = SwitchGate(hold_s=1.5)
    assert g.request(4, 0.0) and g.current == 4 and g.n_switches == 0
    assert g.request(4, 0.5)  # same level: fine, not a switch
    assert not g.request(2, 1.0) and g.current == 4 and g.n_rejected == 1  # inside the hold
    assert g.request(2, 1.6) and g.current == 2 and g.n_switches == 1
    assert not g.request(4, 2.0)  # flicker back refused
    assert g.request(4, 3.2) and g.n_switches == 2


def test_ramp_is_rate_limited_and_reaches_the_target():
    r = Ramp(270.0, 120.0)
    assert r.step(120.0, 0.02) == 270.0 - 2.4
    for _ in range(100):
        r.step(120.0, 0.02)
    assert r.at(120.0)
    r2 = Ramp(0.0, 0.0)  # rate 0 = no ramp
    assert r2.step(180.0, 0.02) == 180.0


def test_nearest_level_hysteresis_holds_a_midpoint_value():
    # 0.83 * 270 = 224 deg: 44 from 180, 46 from 270. Without hysteresis it flips with the noise; with it, it stays.
    assert nearest_level(0.83, LEVELS, TOP) == 3
    assert nearest_level(0.83, LEVELS, TOP, current=4, hysteresis_deg=25.0) == 4
    assert nearest_level(0.83, LEVELS, TOP, current=3, hysteresis_deg=25.0) == 3
    # a clear request still switches
    assert nearest_level(0.44, LEVELS, TOP, current=4, hysteresis_deg=25.0) == 2
