"""
Repair a rollout ledger's time_s / started_at / stall_s from the bags.

The ledger clock used to restart after a pause of more than 3 s in the chunk stream (a server timeout), so a stalled
trial was recorded as only its last segment. For every row this reads the bag named in the row (or the one whose
chunks start nearest the row's started_at), takes the first chunk as the start, keeps the row's mark instant
(old started_at + old time_s), and writes time_s = mark - first chunk, started_at = first chunk, stall_s = the sum of
chunk gaps over 3 s before the mark. The original file is kept as ledger.csv.before-repair.

    python3 repair_ledger_times.py <eval dir> [--apply]      # without --apply only prints what would change
"""
import csv, datetime, glob, pathlib, shutil, sys
import numpy as np
import rosbag2_py
from rosidl_runtime_py.utilities import get_message

IDLE_GAP_S = 3.0
TOPIC = '/polyumi/target_poses_traj'


def chunk_times(bag: pathlib.Path) -> np.ndarray:
    r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=''), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: get_message(t.type) for t in r.get_all_topics_and_types() if t.name == TOPIC}
    r.set_filter(rosbag2_py.StorageFilter(topics=list(types))); ts = []
    while r.has_next():
        _, _, tn = r.read_next(); ts.append(tn * 1e-9)
    return np.array(sorted(ts))


def main():
    evaldir = pathlib.Path(sys.argv[1]); apply = '--apply' in sys.argv; ledger = evaldir / 'ledger.csv'
    rows = list(csv.DictReader(open(ledger))); cols = list(rows[0].keys())
    if 'stall_s' not in cols: cols.append('stall_s')
    bags = {pathlib.Path(b).parent.name: pathlib.Path(b).parent for b in glob.glob(str(evaldir / 'bags/*/metadata.yaml'))}
    cache = {}
    changed = 0
    for r in rows:
        if not r.get('started_at'): continue
        t_start = datetime.datetime.strptime(r['started_at'], '%Y-%m-%d %H:%M:%S').timestamp(); t_mark = t_start + float(r['time_s'] or 0)
        # the row's bag, unless another bag's chunk stream brackets the row's start better
        # The bag whose chunk stream was running at the row's start: the latest first chunk at or before it (a
        # restarted clock puts started_at mid-stream), whose stream had not ended more than 5 s before it.
        best = None
        for name, path in bags.items():
            if name not in cache: cache[name] = chunk_times(path)
            ts = cache[name]
            if len(ts) and ts[0] <= t_start + 1.0 and t_start <= ts[-1] + 5.0 and (best is None or ts[0] > cache[best][0]): best = name
        if best is None: print(f"row {r['rollout']}: no bag's chunk stream covers {r['started_at']}, left alone"); continue
        ts = cache[best]; first = ts[0]; before = ts[ts <= t_mark + 0.5]
        gaps = np.diff(before); stall = float(gaps[gaps > IDLE_GAP_S].sum()) if len(gaps) else 0.0
        new_time = round(t_mark - first, 1); new_start = datetime.datetime.fromtimestamp(first).strftime('%Y-%m-%d %H:%M:%S')
        old = (r['time_s'], r['started_at'], r.get('stall_s', ''))
        if abs(new_time - float(r['time_s'] or 0)) > 0.6 or new_start != r['started_at'] or r.get('stall_s', '') == '':
            print(f"row {r['rollout']:>3} bag {best}: time {r['time_s']} -> {new_time} s, start {r['started_at']} -> {new_start}, stall {stall:.1f} s"
                  + ('' if abs(new_time - float(r['time_s'] or 0)) <= 2.0 else '   <-- clock had restarted'))
            r['time_s'] = f'{new_time:.1f}'; r['started_at'] = new_start; r['stall_s'] = f'{stall:.1f}'; changed += 1
            if best != r.get('bag') and 'bag_matched' not in r: r['bag_matched'] = best
    if any('bag_matched' in r for r in rows) and 'bag_matched' not in cols: cols.append('bag_matched')
    if apply and changed:
        shutil.copy(ledger, ledger.with_suffix('.csv.before-repair'))
        tmp = ledger.with_suffix('.csv.tmp')
        with open(tmp, 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=cols, restval=''); w.writeheader(); w.writerows(rows)
        tmp.replace(ledger)
        print(f'wrote {ledger} ({changed} rows changed); original kept as ledger.csv.before-repair')
    elif changed: print(f'{changed} rows would change; re-run with --apply')
    else: print('nothing to change')


if __name__ == '__main__':
    main()
