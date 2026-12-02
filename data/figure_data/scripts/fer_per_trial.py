"""
Per-trial CSVs for the FER station data (fall 2026): one file per demo episode from the replay buffers, one file per
rollout trial from the eval bags (wrench at 100 Hz, cut at the ledger's start time) or from a rollout replay buffer.

    hardware/FER/demos/<set>/per_trial/ep0000.csv + episodes.csv
    hardware/FER/rollouts/<eval>/per_trial/trial_NN_<outcome>[_<code>].csv   (+ every per-axis /hsa/wrist/state field when the bag has it)

Run with the ROS workspaces sourced (rosbag2_py); zarr for the replay buffers.
"""
import csv, datetime, glob, json, os, pathlib, sys, zoneinfo
import numpy as np, zarr
from scipy.spatial.transform import Rotation as R

K = pathlib.Path(os.path.expanduser('~/hsa-ws/HSA-UMI/data/key_in_hole'))
OUT = pathlib.Path(os.path.expanduser('~/hsa-ws/HSA-UMI/data/figure_data/hardware/FER'))
TZ = zoneinfo.ZoneInfo('America/Chicago')
WRENCH_TOPIC = '/franka_robot_state_broadcaster/external_wrench_in_base_frame'
WRIST_TOPIC = '/hsa/wrist/state'
DEMO_SETS = {'rigid_v1': 'rigid/v1', 'rigid_v2': 'rigid/v2', 'wrist_v1_extended': 'wrist/v1', 'passive_v1': 'passive/v1'}
ROLLOUT_ZARRS = {'rigid_v1_ep045': 'rigid/v1/eval/ep045', 'rigid_v1_force_best': 'rigid/v1/eval/force_best'}
ROLLOUT_BAGS = {'rigid_v2f_best': 'rigid/v2/eval/v2f_best', 'wrist_v1_noarducam_ep030': 'wrist/v1/eval/noarducam_ep030',
                'wrist_v1_arducam_ep025': 'wrist/v1/eval/arducam_ep025', 'wrist_v1_arducam_ep025_b': 'wrist/v1/eval/arducam_ep025_b',
                'wrist_v1_plate_ep035': 'wrist/v1/eval/plate_ep035'}
WRIST_KEYS = [('robot0_wrist_ext_deg', 'hsa_ext_deg'), ('robot0_wrist_cmd_deg', 'hsa_cmd_deg'), ('robot0_wrist_iq', 'hsa_iq_A'),
              ('robot0_wrist_torque', 'hsa_torque_Nm'), ('robot0_wrist_fet_temp', 'hsa_fet_C'), ('robot0_wrist_motor_temp', 'hsa_motor_C')]


def episodes_from_zarr(src: pathlib.Path, dst: pathlib.Path, prefix: str):
    """One CSV per episode (pose, depth/spin along the key, wrench, stage, wrist and plate channels when present) plus episodes.csv."""
    g = zarr.open(str(src / 'replay_buffer.zarr'), 'r'); d = g['data']; ends = g['meta']['episode_ends'][:]
    keys = {k: d[k][:] for k in d.keys() if 'rgb' not in k}
    names = None
    for j in sorted(glob.glob(str(src / 'episodes' / 'episode_*.json')))[:1]:
        names = json.load(open(j)).get('stage_names')
    (dst / 'per_trial').mkdir(parents=True, exist_ok=True); rows = []; s0 = 0
    for e, s1 in enumerate(ends):
        s1 = int(s1); sl = slice(s0, s1); n = s1 - s0
        t = keys['timestamp'][sl].ravel(); st = keys['stage'][sl].ravel(); a = keys['action'][sl]
        p = keys['robot0_eef_pos'][sl]; rv = keys['robot0_eef_rot_axis_angle'][sl]
        R0 = R.from_rotvec(rv[0]); z0 = R0.as_matrix()[:, 2]; depth = (p - p[0]) @ z0 * 1e3
        spin = np.degrees(np.array([(R0.inv() * R.from_rotvec(r)).as_rotvec()[2] for r in rv]))
        w = keys['robot0_ext_wrench'][sl] if 'robot0_ext_wrench' in keys else None
        fmag = np.linalg.norm(w[:, :3], axis=1) if w is not None else np.full(n, np.nan)
        hdr = ['t_s', 'stage', 'stage_name', 'depth_along_key_mm', 'spin_about_key_deg', 'force_N', 'eef_x', 'eef_y', 'eef_z', 'eef_rx', 'eef_ry', 'eef_rz',
               'act_x', 'act_y', 'act_z', 'act_rx', 'act_ry', 'act_rz', 'fx', 'fy', 'fz', 'tx', 'ty', 'tz']
        for k, nm in WRIST_KEYS:
            if k in keys: hdr += [f'{nm}_{i}' for i in range(keys[k].shape[1])]
        if 'robot0_plate_pos' in keys: hdr += ['plate_x', 'plate_y', 'plate_z', 'plate_rx', 'plate_ry', 'plate_rz', 'plate_visible']
        with open(dst / 'per_trial' / f'{prefix}{e:04d}.csv', 'w', newline='') as f:
            wr = csv.writer(f); wr.writerow(hdr)
            for i in range(n):
                sname = names[int(st[i])] if names and int(st[i]) < len(names) else ''
                row = [round(float(t[i] - t[0]), 4), int(st[i]), sname, round(float(depth[i]), 2), round(float(spin[i]), 2), round(float(fmag[i]), 2) if w is not None else '',
                       *np.round(p[i], 5), *np.round(rv[i], 5), *np.round(a[i, :3], 5), *np.round(a[i, 3:6], 5)] + (list(np.round(w[i], 3)) if w is not None else [''] * 6)
                for k, _ in WRIST_KEYS:
                    if k in keys: row += list(np.round(keys[k][s0 + i], 3))
                if 'robot0_plate_pos' in keys:
                    row += list(np.round(keys['robot0_plate_pos'][s0 + i], 5)) + list(np.round(keys['robot0_plate_rot_axis_angle'][s0 + i], 5)) + [int(keys['robot0_plate_visible'][s0 + i][0])]
                wr.writerow(row)
        side = src / 'episodes' / f'episode_{e:04d}.json'; j = json.load(open(side)) if side.exists() else {}
        rows.append(dict(episode=e, outcome=j.get('outcome', ''), duration_s=round(float(t[-1] - t[0]), 2), n_steps=n, max_stage=int(st.max()),
                         peak_force_N=round(float(np.nanmax(fmag)), 1) if w is not None else '', median_force_N=round(float(np.nanmedian(fmag)), 1) if w is not None else '',
                         stored_at=j.get('stored_at', ''), condition=j.get('condition', ''), notes=j.get('notes', '')))
        s0 = s1
    with open(dst / 'episodes.csv', 'w', newline='') as f:
        wr = csv.DictWriter(f, fieldnames=list(rows[0].keys())); wr.writeheader(); wr.writerows(rows)
    print(f'{dst.relative_to(OUT)}: {len(rows)} episodes', flush=True)


def rollouts_from_bags(src: pathlib.Path, dst: pathlib.Path):
    """One 100 Hz wrench CSV per ledger trial, cut from the session bag at the ledger's started_at for time_s (+2 s), zeroed on the 2 s before."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    from polyumi_ros2 import hsa_wrist as hw
    WRIST_COLS = [(hw.KEY_WRIST_EXT, 'ext_deg'), (hw.KEY_WRIST_CMD, 'cmd_deg'), (hw.KEY_WRIST_IQ, 'iq_A'), (hw.KEY_WRIST_IQ_SETPOINT, 'iq_setpoint_A'),
                  (hw.KEY_WRIST_TORQUE, 'torque_Nm'), (hw.KEY_WRIST_TORQUE_TARGET, 'torque_target_Nm'), (hw.KEY_WRIST_MOTOR_POS, 'motor_pos_turns'),
                  (hw.KEY_WRIST_MOTOR_VEL, 'motor_vel_turns_s'), (hw.KEY_WRIST_BUS_V, 'bus_V'), (hw.KEY_WRIST_BUS_I, 'bus_A'), (hw.KEY_WRIST_FET_TEMP, 'fet_C'),
                  (hw.KEY_WRIST_MOTOR_TEMP, 'motor_C'), (hw.KEY_WRIST_ERRORS, 'errors'), (hw.KEY_WRIST_AXIS_STATE, 'axis_state')]
    WRIST_HDR = [f'hsa_{n}_{i}' for _, n in WRIST_COLS for i in range(hw.N_AXES)]
    rows = [r for r in csv.DictReader(open(src / 'ledger.csv')) if r.get('started_at', '').strip()]
    if not rows: print(f'{dst.relative_to(OUT)}: ledger has no started_at, skipped', flush=True); return
    (dst / 'per_trial').mkdir(parents=True, exist_ok=True); cache = {}
    for r in rows:
        bag = src / 'bags' / r['bag'].strip()
        if bag not in cache:
            print('reading', bag, flush=True)
            reader = rosbag2_py.SequentialReader(); reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=''), rosbag2_py.ConverterOptions('', ''))
            types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types() if t.name in (WRENCH_TOPIC, WRIST_TOPIC)}
            reader.set_filter(rosbag2_py.StorageFilter(topics=list(types))); t = []; wv = []; tw = []; ws = []
            while reader.has_next():
                topic, data, t_ns = reader.read_next(); m = deserialize_message(data, types[topic])
                if topic == WRENCH_TOPIC:
                    w = m.wrench; t.append(t_ns * 1e-9); wv.append((w.force.x, w.force.y, w.force.z, w.torque.x, w.torque.y, w.torque.z))
                else:
                    a = hw.wrist_state_arrays(m); tw.append(t_ns * 1e-9); ws.append(np.concatenate([a[k] for k, _ in WRIST_COLS]))
            cache[bag] = (np.array(t), np.array(wv), np.array(tw), np.array(ws))
        t, wv, tw, ws = cache[bag]
        t0 = datetime.datetime.strptime(r['started_at'], '%Y-%m-%d %H:%M:%S').replace(tzinfo=TZ).timestamp(); t1 = t0 + float(r['time_s']) + 2.0
        pre = (t >= t0 - 2) & (t < t0); win = (t >= t0) & (t <= t1)
        if not win.any() or not pre.any(): print(f'  trial {r["rollout"]}: no window in the bag', flush=True); continue
        zero = np.median(wv[pre, :3], axis=0); tt = t[win] - t0; grid = np.arange(0, tt[-1], 0.01)
        cols = {k: np.interp(grid, tt, wv[win, i]) for i, k in enumerate(['fx', 'fy', 'fz', 'tx', 'ty', 'tz'])}
        fz = np.interp(grid, tt, np.linalg.norm(wv[win, :3] - zero, axis=1))
        code = (r.get('failure_code') or '').split(',')[0].strip().replace(' ', '_'); tag = f"trial_{int(r['rollout']):02d}_{r['outcome']}{('_' + code) if code and r['outcome'] != 'success' else ''}"
        has_wrist = len(tw) > 0
        if has_wrist: wi = np.clip(np.searchsorted(tw, grid + t0, side='right') - 1, 0, len(tw) - 1)  # newest wrist sample at or before each grid instant
        with open(dst / 'per_trial' / f'{tag}.csv', 'w', newline='') as f:
            wr = csv.writer(f); wr.writerow(['t_s', 'force_N_zeroed', 'fx', 'fy', 'fz', 'tx', 'ty', 'tz'] + (WRIST_HDR if has_wrist else []))
            for i, g in enumerate(grid):
                wr.writerow([round(g, 2), round(float(fz[i]), 3)] + [round(float(cols[k][i]), 3) for k in ['fx', 'fy', 'fz', 'tx', 'ty', 'tz']]
                            + (list(np.round(ws[wi[i]], 3)) if has_wrist else []))
        print(f'  {tag}: {tt[-1]:.0f} s, peak {fz.max():.1f} N', flush=True)


if __name__ == '__main__':
    what = sys.argv[1:] or ['demos', 'zarr_rollouts', 'bag_rollouts']
    if 'demos' in what:
        for name, rel in DEMO_SETS.items(): episodes_from_zarr(K / rel, OUT / 'demos' / name, 'ep')
    if 'zarr_rollouts' in what:
        for name, rel in ROLLOUT_ZARRS.items(): episodes_from_zarr(K / rel, OUT / 'rollouts' / name, 'trial_')
    if 'bag_rollouts' in what:
        for name, rel in ROLLOUT_BAGS.items(): rollouts_from_bags(K / rel, OUT / 'rollouts' / name)
    print('done', flush=True)
