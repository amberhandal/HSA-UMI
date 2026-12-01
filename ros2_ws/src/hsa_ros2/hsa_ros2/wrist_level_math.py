"""
ROS-free arithmetic of the wrist level applier: snap a policy's stiffness value to a level, gate switches, ramp.

The policy's seventh action is the wrist's stiffness level, 0..1 = HSA extension angle / top angle (the recorder's
action slot, ``demo_recorder``). On the robot the wrist takes extension angles in degrees. The same three steps the
sim client uses (``ZApplier`` in robosuite_wrist's policy_client): quantise the value to the nearest level, switch
only when the nearest level changes (and not again within a hold), and ramp the command there so the ODrive node,
which passes commands straight through, never steps.
"""

from __future__ import annotations

import numpy as np


def nearest_level(value01: float, levels_deg, top_deg: float, current: int | None = None, hysteresis_deg: float = 0.0) -> int:
    """
    Index of the level nearest to ``value01`` (a 0..1 policy value), comparing in degrees.

    With ``current`` given, another level is chosen only when it is nearer by more than ``hysteresis_deg``: a value
    hovering at the midpoint between two levels (0.83 between 180 and 270) would otherwise flip the wrist every hold
    period. Out-of-range values clamp to the end levels; NaN maps to the first (stiffest) level, the safe side.
    """
    v = float(value01)
    if not np.isfinite(v):
        return 0
    deg = np.clip(v, 0.0, 1.0) * float(top_deg)
    dist = np.abs(np.asarray(levels_deg, dtype=float) - deg)
    best = int(np.argmin(dist))
    if current is not None and 0 <= current < len(dist) and best != current:
        if dist[current] - dist[best] <= float(hysteresis_deg):
            return int(current)
    return best


def chunk_value(values, n: int) -> float:
    """
    One value for a chunk of per-step stiffness predictions: the median of the first ``n`` (the steps that will
    be executed before the next re-plan). Robust to a single stray step; NaNs are ignored.
    """
    arr = np.asarray(list(values)[: max(1, int(n))], dtype=float)
    arr = arr[np.isfinite(arr)]
    return float(np.median(arr)) if arr.size else float('nan')


class SwitchGate:
    """
    Decide whether a requested level becomes the commanded one.

    A switch is taken when the requested level differs from the current one and at least ``hold_s`` have passed
    since the last switch (a switch takes the ramp time plus settling; re-deciding inside it only flickers the
    wrist, which in the sim RL runs dropped success to a third). ``current`` starts as None: the first request is
    always taken.
    """

    def __init__(self, hold_s: float):
        self.hold_s = float(hold_s)
        self.current: int | None = None
        self.last_switch_t: float | None = None
        self.n_switches = 0
        self.n_rejected = 0

    def request(self, level: int, now_s: float) -> bool:
        """Return True if ``level`` is now the commanded level (changed or already current)."""
        if self.current is None:
            self.current, self.last_switch_t = int(level), float(now_s)
            return True
        if int(level) == self.current:
            return True
        if self.last_switch_t is not None and now_s - self.last_switch_t < self.hold_s:
            self.n_rejected += 1
            return False
        self.current, self.last_switch_t = int(level), float(now_s)
        self.n_switches += 1
        return True


class Ramp:
    """Move a commanded angle towards a target at a bounded rate (deg/s); ``position`` is the command to send."""

    def __init__(self, start_deg: float, rate_deg_per_s: float):
        self.position = float(start_deg)
        self.rate = float(rate_deg_per_s)

    def step(self, target_deg: float, dt_s: float) -> float:
        if self.rate <= 0:
            self.position = float(target_deg)
        else:
            lim = self.rate * max(float(dt_s), 0.0)
            self.position += float(np.clip(float(target_deg) - self.position, -lim, lim))
        return self.position

    def at(self, target_deg: float, tol_deg: float = 0.5) -> bool:
        return abs(self.position - float(target_deg)) <= tol_deg
