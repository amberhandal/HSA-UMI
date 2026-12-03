"""
The evaluation ledger for policy rollouts: one CSV row per trial, keyed in from the terminal.

    ros2 run hsa_ros2 rollout_ledger --ros-args -p ledger:=data/key_in_hole/wrist/v1/eval/ep025/ledger.csv \
        -p checkpoint:=ep025 -p condition:=wrist_extended

The rollout counterpart of the demo recorder's s/f keys. A trial's clock starts when the policy client's
first chunk reaches /polyumi/target_poses_traj (the moment the arm is told to move) and stops at the key.
A pause in the stream longer than idle_gap_s (a slow server, a dropped tunnel) shows as STALLED and is summed
into stall_s without restarting the clock; a pause longer than restart_gap_s (the client stopped, the arm
homed, the client started again) is a new trial, so chunks still trickling after an s/f key do not become the
next trial's start:

    s  success                    f  failure, then a code (miss, jam, timeout, ...)
    p  placement for the trials that follow: id dx_mm dy_mm dtheta_deg
    c  clear the clock (a trial aborted without s/f: the next chunk starts a fresh one)
    u  undo the last row          q  quit

After s or f the depth, HSA hours and a note are asked on one line each (Enter leaves them empty). Rows
carry the columns of config/eval_ledger_example.csv (plot_outcomes.py reads them) plus the checkpoint, the
condition, the newest bag under <ledger dir>/bags and the start time, so a row finds its bag.

Rest check: the plate pose at home (median over the last second before the first chunk) is compared with
the demos' episode starts and stored with the row. HSAs that took a set under load sit off that pose, and
the policy's plate inputs then start outside what it was trained on; the status line shows the check live
so it can be fixed before the client starts.
"""

from __future__ import annotations

import csv
import os
import pathlib
import select
import sys
import termios
import threading
import math
import time
import tty
from collections import deque
from dataclasses import dataclass, field

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, WrenchStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from trajectory_msgs.msg import MultiDOFJointTrajectory

#: Column order of the ledger; the first eleven are config/eval_ledger_example.csv's.
COLUMNS = (
    'rollout',
    'placement_id',
    'dx_mm',
    'dy_mm',
    'dtheta_deg',
    'outcome',
    'failure_code',
    'insertion_depth_mm',
    'time_s',
    'hsa_hours',
    'notes',
    'checkpoint',
    'condition',
    'bag',
    'started_at',
    'plate_rest_x_mm',
    'plate_rest_y_mm',
    'plate_rest_z_mm',
    'plate_rest_rot_deg',
    'plate_rest_ok',
    'stall_s',
)
#: A pause in the chunk stream this long shows as STALLED and is added to the row's stall_s.
DEFAULT_IDLE_GAP_S = 3.0
#: A pause this long is a new trial (the client was stopped and started again), not a stall.
DEFAULT_RESTART_GAP_S = 10.0
#: Plate pose at the episode starts of data/key_in_hole/wrist/v1 (102 demos, measured 2026-10-29): mean and
#: two standard deviations of robot0_plate_pos (mm) and of its rotation angle (deg).
DEFAULT_REST_MM = [0.3, 2.9, -11.3]
DEFAULT_REST_TOL_MM = [2.6, 1.8, 1.8]
DEFAULT_REST_ROT_DEG = 9.4
DEFAULT_REST_ROT_TOL_DEG = 3.4


@dataclass
class Placement:
    """Where the lock sits for the next trials, as the ledger records it."""

    placement_id: str = 'P00'
    dx_mm: float = 0.0
    dy_mm: float = 0.0
    dtheta_deg: float = 0.0

    @classmethod
    def parse(cls, text: str, current: Placement | None = None) -> Placement:
        """Parse ``id [dx dy [dtheta]]``; missing numbers keep the current placement's."""
        parts = text.split()
        if not parts:
            raise ValueError('placement needs at least an id, e.g. "P02 20 0 0"')
        base = current or cls()
        nums = [float(v) for v in parts[1:4]]
        return cls(
            parts[0],
            nums[0] if len(nums) > 0 else base.dx_mm,
            nums[1] if len(nums) > 1 else base.dy_mm,
            nums[2] if len(nums) > 2 else base.dtheta_deg,
        )

    def label(self) -> str:
        """``P02 (+20, 0, 0 deg)``."""
        return f'{self.placement_id} ({self.dx_mm:+g}, {self.dy_mm:+g}, {self.dtheta_deg:+g} deg)'


@dataclass
class TrialClock:
    """
    When the current trial started, from the chunk stream.

    The first chunk after ``mark`` (or ever) starts a trial. A later chunk continues it unless the pause
    before it exceeds ``restart_gap_s``, which starts a new trial (the client was relaunched; the chunks
    that trickled in after the previous key are forgotten). A pause over ``idle_gap_s`` but under
    ``restart_gap_s`` is a stall (the server timing out, the tunnel dropping): shown live and summed into
    ``stall_s``. ``mark`` closes the trial (the s/f key) and ``clear`` discards it (the c key).
    """

    idle_gap_s: float = DEFAULT_IDLE_GAP_S
    restart_gap_s: float = DEFAULT_RESTART_GAP_S
    start: float | None = None
    last_chunk: float | None = None
    chunks: int = 0
    stall_s: float = 0.0
    stalls: int = 0

    def on_chunk(self, t: float) -> bool:
        """Account for a chunk at ``t``; True when it started a trial."""
        gap = None if self.last_chunk is None else t - self.last_chunk
        started = self.start is None or (gap is not None and gap > self.restart_gap_s)
        if started:
            self.start = t
            self.chunks = 0
            self.stall_s = 0.0
            self.stalls = 0
        elif gap is not None and gap > self.idle_gap_s:
            self.stall_s += gap
            self.stalls += 1
        self.last_chunk = t
        self.chunks += 1
        return started

    def mark(self, t: float) -> float:
        """Close the trial at ``t`` and return its duration, first chunk to ``t`` (0 when no chunk started one)."""
        elapsed = 0.0 if self.start is None else max(0.0, t - self.start)
        self.clear()
        return elapsed

    def clear(self) -> None:
        """Forget the current trial: the next chunk starts a fresh one."""
        self.start = None
        self.last_chunk = None
        self.chunks = 0
        self.stall_s = 0.0
        self.stalls = 0

    def state(self, now: float) -> str:
        """``waiting`` (no chunk yet), ``running`` (chunks flowing) or ``stalled`` (chunks stopped)."""
        if self.start is None:
            return 'waiting'
        if self.last_chunk is not None and now - self.last_chunk > self.idle_gap_s:
            return 'stalled'
        return 'running'


@dataclass
class RestCheck:
    """Where the plate should sit at home, and how far off it may be."""

    centre_mm: tuple[float, float, float] = tuple(DEFAULT_REST_MM)
    tol_mm: tuple[float, float, float] = tuple(DEFAULT_REST_TOL_MM)
    rot_deg: float = DEFAULT_REST_ROT_DEG
    rot_tol_deg: float = DEFAULT_REST_ROT_TOL_DEG

    def evaluate(self, pos_mm: np.ndarray, rot_deg: float) -> tuple[bool, str]:
        """(ok, ``rest OK`` or ``REST OFF x-6.3 rot+5.0``) naming each axis outside its tolerance."""
        off = [
            f'{a}{d:+.1f}' for a, d, tol in zip('xyz', np.asarray(pos_mm) - self.centre_mm, self.tol_mm) if abs(d) > tol
        ]
        if abs(rot_deg - self.rot_deg) > self.rot_tol_deg:
            off.append(f'rot{rot_deg - self.rot_deg:+.1f}')
        return (not off), ('rest OK' if not off else 'REST OFF ' + ' '.join(off))


def rotation_deg(qx: float, qy: float, qz: float, qw: float) -> float:
    """Rotation angle of a unit quaternion, degrees (the norm of the axis-angle vector)."""
    return math.degrees(2.0 * math.atan2(math.sqrt(qx * qx + qy * qy + qz * qz), abs(qw)))


def rest_pose(samples, until: float, window_s: float) -> tuple[np.ndarray, float] | None:
    """Median (pos_mm, rot_deg) of the ``(t, pos_mm, rot_deg)`` samples in ``[until - window_s, until)``."""
    picked = [(p, r) for t, p, r in samples if until - window_s <= t < until]
    if not picked:
        return None
    return np.median([p for p, _ in picked], axis=0), float(np.median([r for _, r in picked]))


def rest_columns(rest: tuple[np.ndarray, float] | None, check: RestCheck) -> dict:
    """Build the ``plate_rest_*`` columns (empty without a plate pose)."""
    if rest is None:
        return {}
    pos, rot = rest
    ok, _ = check.evaluate(pos, rot)
    return {
        'plate_rest_x_mm': f'{pos[0]:.1f}',
        'plate_rest_y_mm': f'{pos[1]:.1f}',
        'plate_rest_z_mm': f'{pos[2]:.1f}',
        'plate_rest_rot_deg': f'{rot:.1f}',
        'plate_rest_ok': int(ok),
    }


@dataclass
class Live:
    """The latest readings shown on the status line."""

    force: np.ndarray | None = None
    plate_z_m: float | None = None
    rest: str = ''
    last_row: dict | None = None
    placement: Placement = field(default_factory=Placement)


# ---------------------------------------------------------------------------------- the CSV


def read_rows(path: pathlib.Path) -> list[dict]:
    """The ledger's rows, or [] when the file does not exist yet."""
    if not path.exists():
        return []
    with open(path, newline='') as f:
        return [r for r in csv.DictReader(f) if any((v or '').strip() for v in r.values())]


def next_rollout(rows: list[dict]) -> int:
    """One past the largest ``rollout`` number in the ledger (1 for an empty one)."""
    nums = []
    for r in rows:
        try:
            nums.append(int(float(r.get('rollout') or 0)))
        except ValueError:
            continue
    return (max(nums) if nums else 0) + 1


def write_rows(path: pathlib.Path, rows: list[dict]) -> None:
    """Rewrite the ledger with ``COLUMNS`` (extra keys from an older file are dropped)."""
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=COLUMNS, extrasaction='ignore')
        w.writeheader()
        w.writerows(rows)


def append_row(path: pathlib.Path, row: dict) -> None:
    """Add one row, writing the header when the file is new."""
    rows = read_rows(path)
    rows.append(row)
    write_rows(path, rows)


def drop_last_row(path: pathlib.Path) -> dict | None:
    """Remove and return the last row, or None when the ledger is empty."""
    rows = read_rows(path)
    if not rows:
        return None
    last = rows.pop()
    write_rows(path, rows)
    return last


def newest_bag(bags_dir: pathlib.Path) -> str:
    """Name of the most recently modified directory under ``bags_dir`` ('' when none)."""
    if not bags_dir.is_dir():
        return ''
    dirs = [d for d in bags_dir.iterdir() if d.is_dir()]
    if not dirs:
        return ''
    return max(dirs, key=lambda d: d.stat().st_mtime).name


def make_row(
    rollout: int,
    placement: Placement,
    outcome: str,
    time_s: float,
    *,
    failure_code: str = '',
    insertion_depth_mm: str = '',
    hsa_hours: str = '',
    notes: str = '',
    checkpoint: str = '',
    condition: str = '',
    bag: str = '',
    started_at: str = '',
    rest: dict | None = None,
    stall_s: float = 0.0,
) -> dict:
    """One ledger row in ``COLUMNS`` order."""
    return {
        'rollout': rollout,
        'placement_id': placement.placement_id,
        'dx_mm': f'{placement.dx_mm:g}',
        'dy_mm': f'{placement.dy_mm:g}',
        'dtheta_deg': f'{placement.dtheta_deg:g}',
        'outcome': outcome,
        'failure_code': failure_code,
        'insertion_depth_mm': insertion_depth_mm,
        'time_s': f'{time_s:.1f}',
        'hsa_hours': hsa_hours,
        'notes': notes,
        'checkpoint': checkpoint,
        'condition': condition,
        'bag': bag,
        'started_at': started_at,
        **(rest or {}),
        'stall_s': f'{stall_s:.1f}',
    }


def status_line(rollout: int, clock: TrialClock, live: Live, now: float) -> str:
    """The one-line status: trial, placement, clock, force, plate, last row."""
    state = clock.state(now)
    if state == 'waiting':
        when = 'waiting for the first chunk'
    else:
        when = f'{state.upper()} {now - clock.start:5.1f} s  {clock.chunks} chunks'
        if clock.stalls:
            when += f'  (stalled {clock.stall_s:.0f} s in {clock.stalls})'
    force = 'F  --' if live.force is None else f'F {float(np.linalg.norm(live.force[:3])):4.1f} N'
    plate = 'plate  --' if live.plate_z_m is None else f'plate {live.plate_z_m * 1e3:+.1f} mm'
    if live.rest:
        plate += f'  {live.rest}'
    last = ''
    if live.last_row:
        r = live.last_row
        code = f' {r["failure_code"]}' if r.get('failure_code') else ''
        last = f'  | last #{r["rollout"]} {r["outcome"]}{code} {r["time_s"]} s'
    return f'#{rollout} {live.placement.label()}  {when}  {force}  {plate}{last}  [s f p c u q]'


# ---------------------------------------------------------------------------------- the terminal


class Keys:
    """Single keystrokes from a tty, with a way back to line mode for prompts."""

    def __init__(self) -> None:
        self._fd = sys.stdin.fileno()
        self._saved = termios.tcgetattr(self._fd)
        self._raw = False

    def raw(self) -> None:
        """Keystrokes arrive one at a time, unechoed."""
        if not self._raw:
            tty.setcbreak(self._fd)
            self._raw = True

    def cooked(self) -> None:
        """Back to line mode (for ``input()``)."""
        if self._raw:
            termios.tcsetattr(self._fd, termios.TCSADRAIN, self._saved)
            self._raw = False

    def get(self, timeout_s: float) -> str | None:
        """One key within ``timeout_s``, else None."""
        r, _, _ = select.select([self._fd], [], [], timeout_s)
        return os.read(self._fd, 1).decode(errors='ignore') if r else None

    def ask(self, prompt: str) -> str:
        """A whole line, echoed."""
        self.cooked()
        try:
            sys.stdout.write('\n')
            return input(prompt).strip()
        except EOFError:
            return ''
        finally:
            self.raw()


# ---------------------------------------------------------------------------------- the node


class RolloutLedger(Node):
    """Listen to the chunk stream, the wrench and the plate; the key loop runs in ``main``."""

    def __init__(self) -> None:
        super().__init__('rollout_ledger')
        p = self.declare_parameter
        self.ledger = pathlib.Path(str(p('ledger', 'ledger.csv').value)).expanduser()
        self.checkpoint = str(p('checkpoint', '').value)
        self.condition = str(p('condition', '').value)
        self.bags_dir = pathlib.Path(str(p('bags_dir', '').value) or self.ledger.parent / 'bags').expanduser()
        idle_gap = float(p('idle_gap_s', DEFAULT_IDLE_GAP_S).value)
        restart_gap = float(p('restart_gap_s', DEFAULT_RESTART_GAP_S).value)
        start_topic = str(p('start_topic', '/polyumi/target_poses_traj').value)
        wrench_topic = str(p('wrench_topic', '/hsa/wrench_100hz').value)
        plate_topic = str(p('plate_topic', '/platform_pose').value)
        placement = str(p('placement', '').value)
        self.rest_check = RestCheck(
            tuple(float(v) for v in p('rest_plate_mm', DEFAULT_REST_MM).value),
            tuple(float(v) for v in p('rest_tol_mm', DEFAULT_REST_TOL_MM).value),
            float(p('rest_rot_deg', DEFAULT_REST_ROT_DEG).value),
            float(p('rest_rot_tol_deg', DEFAULT_REST_ROT_TOL_DEG).value),
        )
        self.rest_window_s = float(p('rest_window_s', 1.0).value)

        self.lock = threading.Lock()
        self.clock = TrialClock(idle_gap_s=idle_gap, restart_gap_s=restart_gap)
        self.live = Live()
        if placement:
            self.live.placement = Placement.parse(placement)
        self.started_at = ''
        self.plate: deque = deque()  # (t, pos_mm, rot_deg) over the last rest_window_s
        self.trial_rest: tuple[np.ndarray, float] | None = None

        self.create_subscription(MultiDOFJointTrajectory, start_topic, self._chunk_cb, 10)
        self.create_subscription(WrenchStamped, wrench_topic, self._wrench_cb, 10)
        self.create_subscription(PoseStamped, plate_topic, self._plate_cb, 10)
        self.get_logger().info(
            f'ledger {self.ledger} (next rollout {next_rollout(read_rows(self.ledger))}), '
            f'trial clock from {start_topic}, bags in {self.bags_dir}'
        )

    def _chunk_cb(self, _msg: MultiDOFJointTrajectory) -> None:
        now = time.time()
        with self.lock:
            if self.clock.on_chunk(now):
                self.started_at = time.strftime('%Y-%m-%d %H:%M:%S')
                self.trial_rest = rest_pose(self.plate, now, self.rest_window_s)
                if self.trial_rest is not None:
                    self.live.rest = self.rest_check.evaluate(*self.trial_rest)[1] + ' at start'

    def _wrench_cb(self, msg: WrenchStamped) -> None:
        w = msg.wrench
        with self.lock:
            self.live.force = np.array([w.force.x, w.force.y, w.force.z, w.torque.x, w.torque.y, w.torque.z])

    def _plate_cb(self, msg: PoseStamped) -> None:
        now = time.time()
        p, q = msg.pose.position, msg.pose.orientation
        pos_mm = np.array([p.x, p.y, p.z]) * 1e3
        rot = rotation_deg(q.x, q.y, q.z, q.w)
        with self.lock:
            self.live.plate_z_m = float(p.z)
            self.plate.append((now, pos_mm, rot))
            while self.plate and self.plate[0][0] < now - self.rest_window_s:
                self.plate.popleft()
            if self.clock.start is None:  # between trials: the live rest check
                rest = rest_pose(self.plate, now + 1e-6, self.rest_window_s)
                self.live.rest = self.rest_check.evaluate(*rest)[1] if rest else ''

    # ------------------------------------------------------------------ the key loop

    def record(self, keys: Keys, outcome: str) -> dict:
        """Close the trial as ``outcome`` and append its row (asking for the free-text columns)."""
        with self.lock:
            stall_s = self.clock.stall_s
            time_s = self.clock.mark(time.time())
            started_at = self.started_at
            rest = rest_columns(self.trial_rest, self.rest_check)
            self.trial_rest = None
            placement = self.live.placement
        code = keys.ask('failure code (miss, jam, timeout, ...): ') if outcome == 'failure' else ''
        depth = keys.ask('insertion depth mm (Enter = unknown): ')
        hours = keys.ask('HSA hours (Enter = skip): ')
        notes = keys.ask('notes: ')
        row = make_row(
            next_rollout(read_rows(self.ledger)),
            placement,
            outcome,
            time_s,
            failure_code=code,
            insertion_depth_mm=depth,
            hsa_hours=hours,
            notes=notes,
            checkpoint=self.checkpoint,
            condition=self.condition,
            bag=newest_bag(self.bags_dir),
            started_at=started_at,
            stall_s=stall_s,
            rest=rest,
        )
        append_row(self.ledger, row)
        with self.lock:
            self.live.last_row = row
        return row

    def run(self, keys: Keys) -> None:
        """Print the status line and act on keys until q."""
        keys.raw()
        while rclpy.ok():
            with self.lock:
                line = status_line(next_rollout(read_rows(self.ledger)), self.clock, self.live, time.time())
            sys.stdout.write('\r\x1b[2K' + line[: os.get_terminal_size().columns - 1])
            sys.stdout.flush()
            k = keys.get(0.25)
            if k is None:
                continue
            if k in ('s', 'f'):
                row = self.record(keys, 'success' if k == 's' else 'failure')
                rest = (
                    ''
                    if row.get('plate_rest_ok', '') == ''
                    else ('  rest OK' if row['plate_rest_ok'] else '  REST OFF')
                )
                sys.stdout.write(
                    f'  -> row {row["rollout"]}: {row["outcome"]} {row["time_s"]} s, bag {row["bag"] or "-"}{rest}\n'
                )
            elif k == 'p':
                text = keys.ask('placement: id dx_mm dy_mm dtheta_deg : ')
                try:
                    with self.lock:
                        self.live.placement = Placement.parse(text, self.live.placement)
                except ValueError as e:
                    sys.stdout.write(f'  {e}\n')
            elif k == 'c':
                with self.lock:
                    had = self.clock.start is not None
                    self.clock.clear()
                    self.trial_rest = None
                msg = ('\n  clock cleared: the next chunk starts a new trial\n' if had else '\n  no trial running\n')
                sys.stdout.write(msg)
            elif k == 'u':
                gone = drop_last_row(self.ledger)
                sys.stdout.write('\n  nothing to undo\n' if gone is None else f'\n  dropped row {gone["rollout"]}\n')
                with self.lock:
                    rows = read_rows(self.ledger)
                    self.live.last_row = rows[-1] if rows else None
            elif k in ('q', '\x03'):
                sys.stdout.write('\n')
                return


def main(args=None) -> None:
    """Run the ledger: ROS in a background thread, keys on the terminal."""
    if not sys.stdin.isatty():
        print('rollout_ledger needs a terminal for its keys', file=sys.stderr)
        sys.exit(2)
    rclpy.init(args=args)
    node = RolloutLedger()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    keys = Keys()
    try:
        node.run(keys)
    except KeyboardInterrupt:
        pass
    finally:
        keys.cooked()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
