"""
Export the hardware results James needs for figures into one folder of CSVs with a README of provenance.

    python3 scripts/export_for_figures.py            # -> data/figure_data/export_hardware_<date>/

FR3 door evals (one row per trial, one summary row per eval): outcome, completion time (first action chunk to the
key), peak force / torque (L2 and L1 of the Franka external wrench, base frame, read from the bag at 100 Hz over the
trial window, each component zeroed on its median over the 2 s before the first chunk), and the ledger's columns.
FER no-wrist data: per-episode peaks of the same wrench for the rigid-mount teleoperated demos and the rigid-mount
policy rollouts (from the replay buffers at 30 Hz and the eval bags at 100 Hz).
Needs the ROS workspaces sourced (rosbag2_py).
"""
import csv, datetime, glob, os, pathlib, shutil, sys
import numpy as np, pandas as pd
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

HSA = pathlib.Path(os.path.expanduser('~/hsa-ws/HSA-UMI')); FD = HSA / 'data/figure_data'
OUT = FD / f'export_hardware_{datetime.date.today()}'; OUT.mkdir(parents=True, exist_ok=True)
EVALS = [  # folder, label, what
    ('v2/eval/v2f_ep025', 'FR3_scheduled_policy_run1', 'scheduled-demo policy fr3_wrist_v2_sched_force ep25, level learned, 2026-12-01 (home not yet repeatable)'),
    ('v2/eval/v2f_ep025_b', 'FR3_scheduled_policy_run2', 'same checkpoint, 2026-12-04, from the settled home'),
    ('stiff/eval/stiff_f_ep015', 'FR3_stiff_policy', 'fixed-stiff-demo policy fr3_wrist_stiff_force ep15, wrist held at 0 deg, 2026-12-02'),
    ('extended/eval/extf_ep020', 'FR3_soft_policy', 'fixed-soft-demo policy fr3_wrist_extended_force ep20, wrist held at 270 deg, 2026-12-03/04'),
    ('v2/eval/wplate_ep020', 'FR3_wrist_aware_policy', 'scheduled-demo policy with HSA state + plate inputs, ep20, 2026-12-01/02 (home not yet repeatable)'),
]
WRENCH = '/hsa/wrench_100hz'; CHUNK = '/polyumi/target_poses_traj'; IDLE, RESTART = 3.0, 10.0


def read_bag(bag):
    r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=''), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: get_message(t.type) for t in r.get_all_topics_and_types() if t.name in (WRENCH, CHUNK)}
    r.set_filter(rosbag2_py.StorageFilter(topics=list(types))); tw, w, tc = [], [], []
    while r.has_next():
        topic, data, tn = r.read_next()
        if topic == CHUNK: tc.append(tn * 1e-9)
        else:
            m = deserialize_message(data, types[topic]).wrench; tw.append(tn * 1e-9); w.append((m.force.x, m.force.y, m.force.z, m.torque.x, m.torque.y, m.torque.z))
    return np.array(tw), np.array(w), np.array(sorted(tc))


def peaks(W):
    F, T = W[:, :3], W[:, 3:]; a = np.abs
    return dict(peak_force_L2_N=np.linalg.norm(F, axis=1).max(), peak_force_L1_N=a(F).sum(1).max(), peak_torque_L2_Nm=np.linalg.norm(T, axis=1).max(), peak_torque_L1_Nm=a(T).sum(1).max(),
                peak_abs_fx_N=a(F[:, 0]).max(), peak_abs_fy_N=a(F[:, 1]).max(), peak_abs_fz_N=a(F[:, 2]).max(), peak_abs_tx_Nm=a(T[:, 0]).max(), peak_abs_ty_Nm=a(T[:, 1]).max(), peak_abs_tz_Nm=a(T[:, 2]).max(),
                median_force_L2_N=np.median(np.linalg.norm(F, axis=1)), median_torque_L2_Nm=np.median(np.linalg.norm(T, axis=1)))


def fr3():
    trials, summary = [], []
    for rel, label, what in EVALS:
        evaldir = HSA / 'data/key_in_hole/fr3_wrist_ee_cam' / rel; rows = list(csv.DictReader(open(evaldir / 'ledger.csv')))
        cache = {pathlib.Path(b).parent: read_bag(pathlib.Path(b).parent) for b in sorted(glob.glob(str(evaldir / 'bags/r_*/metadata.yaml')))}
        for r in rows:
            t_mark = datetime.datetime.strptime(r['started_at'], '%Y-%m-%d %H:%M:%S').timestamp() + float(r['time_s'])
            # the bag whose chunk stream was running at the key (the ledger's bag column is off by one on some rows)
            bag = max((b for b, (_, _, tc) in cache.items() if len(tc) and tc[0] <= t_mark and tc[tc <= t_mark + 0.5][-1] >= t_mark - 120), key=lambda b: cache[b][2][cache[b][2] <= t_mark + 0.5][-1], default=None)
            if bag is None: print(f'  {label} rollout {r["rollout"]}: no bag covers the key instant, skipped', flush=True); continue
            tw, W, tc = cache[bag]
            upto = tc[tc <= t_mark + 0.5]; cut = np.where(np.diff(upto) > RESTART)[0]; first = upto[cut[-1] + 1] if len(cut) else upto[0]
            pre = (tw >= first - 2) & (tw < first); win = (tw >= first) & (tw <= t_mark)
            Wz = W[win] - np.median(W[pre], axis=0)
            row = dict(eval=label, rollout=int(r['rollout']), bag=bag.name, outcome=r['outcome'], failure_code=r['failure_code'], completion_time_s=round(t_mark - first, 1),
                       stall_s=r.get('stall_s', ''), started_at=datetime.datetime.fromtimestamp(first).strftime('%Y-%m-%d %H:%M:%S'), n_wrench_samples=int(win.sum()), notes=r['notes'])
            row.update({k: round(float(v), 3) for k, v in peaks(Wz).items()}); trials.append(row)
        d = pd.DataFrame([t for t in trials if t['eval'] == label]); s = d[d.outcome == 'success']
        summary.append(dict(eval=label, what=what, eval_dir=str(evaldir.relative_to(HSA)), n_trials=len(d), n_success=len(s), success_rate=round(len(s) / len(d), 3),
                            n_miss=int((d.failure_code == 'miss').sum()), n_jam=int((d.failure_code == 'jam').sum()), n_timeout=int((d.failure_code == 'timeout').sum()),
                            completion_time_mean_s=round(s.completion_time_s.mean(), 1) if len(s) else '', completion_time_median_s=round(s.completion_time_s.median(), 1) if len(s) else '', completion_time_std_s=round(s.completion_time_s.std(), 1) if len(s) > 1 else '',
                            peak_force_L2_median_N=round(d.peak_force_L2_N.median(), 1), peak_force_L2_max_N=round(d.peak_force_L2_N.max(), 1), peak_torque_L2_median_Nm=round(d.peak_torque_L2_Nm.median(), 2), peak_torque_L2_max_Nm=round(d.peak_torque_L2_Nm.max(), 2),
                            peak_force_L1_median_N=round(d.peak_force_L1_N.median(), 1), peak_torque_L1_median_Nm=round(d.peak_torque_L1_Nm.median(), 2)))
        print(label, len(d), 'trials', len(s), 'success', flush=True)
    pd.DataFrame(trials).to_csv(OUT / 'fr3_door_evals_per_trial.csv', index=False); pd.DataFrame(summary).to_csv(OUT / 'fr3_door_evals_summary.csv', index=False)


def fer():
    rows = []
    for name, kind, folder, hz in [('FER_rigid_mount_demos_v2', 'teleop demo', FD / 'hardware/FER/demos/rigid_v2', 30), ('FER_rigid_mount_demos_v1', 'teleop demo', FD / 'hardware/FER/demos/rigid_v1', 30),
                                    ('FER_rigid_mount_policy_rollouts', 'policy rollout', FD / 'hardware/FER/rollouts/rigid_v2f_best', 100)]:
        led = {int(float(r.get('rollout') or r.get('episode'))): r for r in csv.DictReader(open(folder / 'ledger.csv'))} if (folder / 'ledger.csv').exists() else {}
        eps = pd.read_csv(folder / 'episodes.csv').set_index('episode') if (folder / 'episodes.csv').exists() else None
        num = lambda p: int(''.join(c for c in pathlib.Path(p).stem.replace('trial_', '').replace('ep', '').split('_')[0] if c.isdigit()))  # noqa: E731
        for f in sorted(glob.glob(str(folder / 'per_trial' / '*.csv')), key=num):
            d = pd.read_csv(f); W = d[['fx', 'fy', 'fz', 'tx', 'ty', 'tz']].values; W = W - np.median(W[: max(3, int(0.3 * hz))], axis=0)
            idx = num(f); r = led.get(idx, {})
            outcome = r.get('outcome', eps.loc[idx, 'outcome'] if eps is not None and idx in eps.index else ''); 
            row = dict(set=name, kind=kind, index=idx, file=str(pathlib.Path(f).relative_to(FD)), outcome=outcome, failure_code=r.get('failure_code', ''), duration_s=round(float(d.t_s.iloc[-1]), 1), sample_hz=hz)
            row.update({k: round(float(v), 3) for k, v in peaks(W).items()}); rows.append(row)
        print(name, len([x for x in rows if x['set'] == name]), flush=True)
    df = pd.DataFrame(rows); df.to_csv(OUT / 'fer_no_wrist_per_episode.csv', index=False)
    g = df.groupby('set'); s = pd.DataFrame(dict(n=g.size(), n_success=g.apply(lambda x: (x.outcome == 'success').sum()), peak_force_L2_median_N=g.peak_force_L2_N.median().round(1), peak_force_L2_max_N=g.peak_force_L2_N.max().round(1),
                                                  peak_torque_L2_median_Nm=g.peak_torque_L2_Nm.median().round(2), duration_median_s=g.duration_s.median().round(1))); s.to_csv(OUT / 'fer_no_wrist_summary.csv')


if __name__ == '__main__':
    what = sys.argv[1:] or ['fr3', 'fer', 'copy']
    if 'fr3' in what: fr3()
    if 'fer' in what: fer()
    if 'copy' not in what: sys.exit(0)
    for f in ['hardware/FER/rollouts/rigid_v2f_best/per_trial', 'hardware/FER/demos/rigid_v2/per_trial']:
        dst = OUT / 'timeseries' / f.replace('hardware/', '').replace('/per_trial', ''); dst.mkdir(parents=True, exist_ok=True)
        for p in glob.glob(str(FD / f / '*.csv')): shutil.copy(p, dst / pathlib.Path(p).name)
    for rel, label, _ in EVALS:
        src = glob.glob(str(FD / 'hardware/FR3/rollouts' / (pathlib.Path(rel).name + '_*') / 'per_trial'))
        if src:
            dst = OUT / 'timeseries' / label; dst.mkdir(parents=True, exist_ok=True)
            for p in glob.glob(src[0] + '/*.csv'): shutil.copy(p, dst / pathlib.Path(p).name)
    print('wrote', OUT)
