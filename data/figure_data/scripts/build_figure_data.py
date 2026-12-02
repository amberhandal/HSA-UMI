"""
Build the figure-data folder: one CSV per demo episode and per rollout trial, plus the summaries, sim results and
training curves, in folders named by what was recorded or evaluated.

    HSA_ROOT/data/figure_data/            (layout in ../README.md)
      hardware/FR3/demos/<set>/per_trial/ep0000.csv ...   per-frame streams of each demo (no images)
      hardware/FR3/demos/<set>/episodes.csv               one row per demo (sidecar: outcome, stages, wrist medians)
      hardware/FR3/rollouts/<policy>_<condition>/per_trial/trial_NN_<bag>_<outcome>.csv   per-trial series from the bag
      hardware/FR3/rollouts/<policy>_<condition>/ledger.csv, wrist_switches.jsonl; rollouts/eval_summary.csv
      hardware/FR3/wrist_stiffness/plate_deflection_vs_force.csv   per-level plate deflection samples (demos)
      sim/<study>/...                                     the sim results CSVs, copied
      training/<run>_epochs.csv, <run>_steps.csv          validation / training loss per epoch and per step
    The FER station data is extracted by fer_per_trial.py.
"""

import csv, glob, json, os, pathlib, shutil, subprocess, sys
import numpy as np

HSA = pathlib.Path(os.path.expanduser('~/hsa-ws/HSA-UMI'))
SIM = pathlib.Path(os.path.expanduser('~/hsa-ws/robosuite_wrist/scripts/arm_impedance'))
OUT = HSA / 'data' / 'figure_data'
DEMO_SETS = {'scheduled_stiffness': 'v2', 'fixed_stiff_0deg': 'stiff', 'fixed_soft_270deg': 'extended'}
STAGES = ['align', 'insert', 'hold', 'turn', 'push']
LEVEL_DEG = 270.0

def demos():
    import zarr
    from scipy.spatial.transform import Rotation as R
    for label, folder in DEMO_SETS.items():
        src = HSA / 'data/key_in_hole/fr3_wrist_ee_cam' / folder
        g = zarr.open(str(src / 'replay_buffer.zarr'), 'r'); d = g['data']; ends = g['meta']['episode_ends'][:]
        dst = OUT / 'hardware/FR3/demos' / label / 'per_trial'; dst.mkdir(parents=True, exist_ok=True)
        keys = ['timestamp', 'stage', 'action', 'robot0_eef_pos', 'robot0_eef_rot_axis_angle', 'robot0_ext_wrench',
                'robot0_wrist_ext_deg', 'robot0_wrist_cmd_deg', 'robot0_wrist_iq', 'robot0_wrist_torque',
                'robot0_wrist_fet_temp', 'robot0_wrist_motor_temp', 'robot0_plate_pos', 'robot0_plate_rot_axis_angle',
                'robot0_plate_visible']
        arrays = {k: d[k][:] for k in keys if k in d}
        rows = []
        s0 = 0
        for e, s1 in enumerate(ends):
            s1 = int(s1); sl = slice(s0, s1)
            t = arrays['timestamp'][sl].ravel(); st = arrays['stage'][sl].ravel(); a = arrays['action'][sl]
            p = arrays['robot0_eef_pos'][sl]; rv = arrays['robot0_eef_rot_axis_angle'][sl]; w = arrays['robot0_ext_wrench'][sl]
            R0 = R.from_rotvec(rv[0]); z0 = R0.as_matrix()[:, 2]
            depth = (p - p[0]) @ z0 * 1e3
            spin = np.degrees(np.array([(R0.inv() * R.from_rotvec(r)).as_rotvec()[2] for r in rv]))
            fmag = np.linalg.norm(w[:, :3], axis=1)
            with open(dst / f'ep{e:04d}.csv', 'w', newline='') as f:
                wr = csv.writer(f)
                hdr = ['t_s', 'stage', 'stage_name', 'level_cmd_01', 'level_cmd_deg', 'depth_along_key_mm', 'spin_about_key_deg', 'force_N',
                       'eef_x', 'eef_y', 'eef_z', 'eef_rx', 'eef_ry', 'eef_rz',
                       'act_x', 'act_y', 'act_z', 'act_rx', 'act_ry', 'act_rz',
                       'fx', 'fy', 'fz', 'tx', 'ty', 'tz']
                for k, n in [('robot0_wrist_ext_deg', 'hsa_ext_deg'), ('robot0_wrist_cmd_deg', 'hsa_cmd_deg'), ('robot0_wrist_iq', 'hsa_iq_A'),
                             ('robot0_wrist_torque', 'hsa_torque_Nm'), ('robot0_wrist_fet_temp', 'hsa_fet_C'), ('robot0_wrist_motor_temp', 'hsa_motor_C')]:
                    if k in arrays: hdr += [f'{n}_{i}' for i in range(6)]
                if 'robot0_plate_pos' in arrays: hdr += ['plate_x', 'plate_y', 'plate_z', 'plate_rx', 'plate_ry', 'plate_rz', 'plate_visible']
                wr.writerow(hdr)
                for i in range(s1 - s0):
                    row = [round(float(t[i] - t[0]), 4), int(st[i]), STAGES[int(st[i])] if int(st[i]) < 5 else '', round(float(a[i, 6]), 3),
                           round(float(a[i, 6]) * LEVEL_DEG, 1), round(float(depth[i]), 2), round(float(spin[i]), 2), round(float(fmag[i]), 2),
                           *np.round(p[i], 5), *np.round(rv[i], 5), *np.round(a[i, :3], 5), *np.round(a[i, 3:6], 5), *np.round(w[i], 3)]
                    for k in ['robot0_wrist_ext_deg', 'robot0_wrist_cmd_deg', 'robot0_wrist_iq', 'robot0_wrist_torque', 'robot0_wrist_fet_temp', 'robot0_wrist_motor_temp']:
                        if k in arrays: row += list(np.round(arrays[k][s0 + i], 3))
                    if 'robot0_plate_pos' in arrays:
                        row += list(np.round(arrays['robot0_plate_pos'][s0 + i], 5)) + list(np.round(arrays['robot0_plate_rot_axis_angle'][s0 + i], 5)) + [int(arrays['robot0_plate_visible'][s0 + i][0])]
                    wr.writerow(row)
            # summary row from the sidecar
            j = json.load(open(src / 'episodes' / f'episode_{e:04d}.json'))
            stages = {s['name']: round(s['duration_s'], 2) for s in j['stages']}
            levels = sorted(set(np.round(a[:, 6], 3).tolist()))
            rows.append(dict(episode=e, outcome=j['outcome'], duration_s=round(j['duration_s'], 2), n_steps=j['n_steps'], stored_hz=round(j['n_steps'] / j['duration_s'], 1),
                             max_stage=j['max_stage'], **{f'{s}_s': stages.get(s, '') for s in STAGES}, levels_used=' '.join(f'{v:.3f}' for v in levels),
                             n_switches=int((np.diff(a[:, 6]) != 0).sum()), peak_force_N=round(float(fmag.max()), 1),
                             insert_force_N=round(float(np.median(fmag[(st == 1)])), 1) if (st == 1).any() else '',
                             turn_force_N=round(float(np.median(fmag[(st == 3)])), 1) if (st == 3).any() else '',
                             push_force_N=round(float(np.median(fmag[(st == 4)])), 1) if (st == 4).any() else '',
                             turn_deg=round(float(abs(spin[st == 3][-1] - spin[st == 3][0])), 1) if (st == 3).any() else '',
                             stored_at=j['stored_at'], camera0_settings=j['camera0_settings'], tf_dropped=j.get('tf_lookup_failures', '')))
            s0 = s1
        with open(dst.parent / 'episodes.csv', 'w', newline='') as f:
            wr = csv.DictWriter(f, fieldnames=list(rows[0].keys())); wr.writeheader(); wr.writerows(rows)
        print(f'demos {label}: {len(rows)} episodes', flush=True)

def wrist_stiffness():
    """Plate displacement under load, relative to the plate's rest pose AT THE SAME LEVEL (the plate sits at a different
    height per level, so an episode-wide rest pose would read the level change as deflection). Only (episode, level)
    pairs with at least 10 low-force frames at that level get a baseline; the rest are skipped."""
    import zarr
    dst = OUT / 'hardware/FR3/wrist_stiffness'; dst.mkdir(parents=True, exist_ok=True)
    with open(dst / 'plate_deflection_vs_force.csv', 'w', newline='') as f:
        wr = csv.writer(f); wr.writerow(['set', 'episode', 'level_deg', 'stage', 'force_N', 'plate_deflection_mm', 'plate_dz_mm'])
        for label, folder in DEMO_SETS.items():
            g = zarr.open(str(HSA / 'data/key_in_hole/fr3_wrist_ee_cam' / folder / 'replay_buffer.zarr'), 'r'); d = g['data']; ends = g['meta']['episode_ends'][:]
            a = d['action'][:]; st = d['stage'][:].ravel(); w = d['robot0_ext_wrench'][:]; pl = d['robot0_plate_pos'][:]; vis = d['robot0_plate_visible'][:].ravel()
            ext = d['robot0_wrist_ext_deg'][:].mean(axis=1)
            fm = np.linalg.norm(w[:, :3], axis=1); s0 = 0
            for e, s1 in enumerate(ends):
                sl = slice(s0, int(s1)); s0 = int(s1); S = st[sl]; F = fm[sl]; P = pl[sl]; V = vis[sl] > 0; L = np.round(a[sl, 6] * LEVEL_DEG); E = ext[sl]
                settled = np.abs(E - L) < 5  # the HSAs have reached the commanded level
                for lvl in np.unique(L):
                    base = (L == lvl) & settled & V & (F < 4)
                    if base.sum() < 10: continue
                    p0 = np.median(P[base], axis=0)
                    for i in np.where((L == lvl) & settled & V & (F > 8))[0][::5]:
                        wr.writerow([label, e, int(lvl), STAGES[int(S[i])], round(float(F[i]), 2), round(float(np.linalg.norm(P[i] - p0) * 1e3), 2), round(float((P[i] - p0)[2] * 1e3), 2)])
    print('wrist stiffness samples written', flush=True)

def rollouts():
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    WANT = ['/tf', '/tf_static', '/hsa/wrench_100hz', '/hsa_odrive_control/joint_commands', '/polyumi/target_gripper', '/hsa/wrist/state',
            '/polyumi/target_poses_traj', '/platform_pose', '/hsa/wrist_level', '/polyumi/diag/inference_latency_s']

    def read_messages(path):
        reader = rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id=''), rosbag2_py.ConverterOptions('', ''))
        types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types() if t.name in WANT}
        reader.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
        while reader.has_next():
            topic, data, t_ns = reader.read_next()
            yield topic, deserialize_message(data, types[topic]), t_ns * 1e-9
    from polyumi_ros2 import hsa_wrist as hw
    # Every per-axis field of /hsa/wrist/state, written as hsa_<name>_<axis> after the summary columns.
    WRIST_COLS = [(hw.KEY_WRIST_EXT, 'ext_deg'), (hw.KEY_WRIST_CMD, 'cmd_deg'), (hw.KEY_WRIST_IQ, 'iq_A'), (hw.KEY_WRIST_IQ_SETPOINT, 'iq_setpoint_A'),
                  (hw.KEY_WRIST_TORQUE, 'torque_Nm'), (hw.KEY_WRIST_TORQUE_TARGET, 'torque_target_Nm'), (hw.KEY_WRIST_MOTOR_POS, 'motor_pos_turns'),
                  (hw.KEY_WRIST_MOTOR_VEL, 'motor_vel_turns_s'), (hw.KEY_WRIST_BUS_V, 'bus_V'), (hw.KEY_WRIST_BUS_I, 'bus_A'), (hw.KEY_WRIST_FET_TEMP, 'fet_C'),
                  (hw.KEY_WRIST_MOTOR_TEMP, 'motor_C'), (hw.KEY_WRIST_ERRORS, 'errors'), (hw.KEY_WRIST_AXIS_STATE, 'axis_state')]
    WRIST_HDR = [f'hsa_{n}_{i}' for _, n in WRIST_COLS for i in range(hw.N_AXES)]
    from scipy.spatial.transform import Rotation as R
    from rclpy.time import Time
    from rclpy.duration import Duration
    import tf2_ros
    for evaldir in sorted(glob.glob(str(HSA / 'data/key_in_hole/fr3_wrist_ee_cam/*/eval/*'))):
        evaldir = pathlib.Path(evaldir)
        if not (evaldir / 'ledger.csv').exists(): continue
        rows = list(csv.DictReader(open(evaldir / 'ledger.csv')))
        if not rows: continue
        cond = rows[0]['condition']; policy = evaldir.name
        dst = OUT / 'hardware/FR3/rollouts' / f'{policy}_{cond}'; (dst / 'per_trial').mkdir(parents=True, exist_ok=True)
        if (evaldir / 'wrist_switches.jsonl').exists(): shutil.copy(evaldir / 'wrist_switches.jsonl', dst / 'wrist_switches.jsonl')
        # Match each ledger row to its bag by start time: the ledger's bag column is off by one on a few rows.
        import datetime, yaml
        bags = {}
        for b in sorted(glob.glob(str(evaldir / 'bags/r_*/metadata.yaml'))):
            m = yaml.safe_load(open(b))['rosbag2_bagfile_information']
            bags[pathlib.Path(b).parent.name] = m['starting_time']['nanoseconds_since_epoch'] / 1e9
        by_bag = {}
        for r in rows:
            ts = datetime.datetime.strptime(r['started_at'], '%Y-%m-%d %H:%M:%S').timestamp()
            b = min(bags, key=lambda k: abs(bags[k] - ts)); assert b not in by_bag, (policy, b); r['bag_matched'] = b; by_bag[b] = r
        with open(dst / 'ledger.csv', 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
        for bagdir in sorted(glob.glob(str(evaldir / 'bags/r_*')), key=lambda x: int(x.split('_')[-1])):
            bag = pathlib.Path(bagdir)
            if not (bag / 'metadata.yaml').exists(): continue
            r = by_bag.get(bag.name)
            if r: tag = f"trial_{int(r['rollout']):02d}_{bag.name}_{r['outcome']}{('_' + r['failure_code']) if r['failure_code'] else ''}"; out = dst / 'per_trial' / f'{tag}.csv'
            else: tag = f'unmarked_{bag.name}'; (dst / 'unmarked_bags').mkdir(exist_ok=True); out = dst / 'unmarked_bags' / f'{tag}.csv'
            if out.exists(): continue
            buf = tf2_ros.Buffer(cache_time=Duration(seconds=1200)); t0 = None; wrench = []; wcmd = []; grip = []; ws = []; wraw = []; chunks = []; plate = []; lvl = []; lat = []
            for topic, msg, t in read_messages(str(bag)):
                t0 = t0 or t
                if topic in ('/tf', '/tf_static'):
                    for tr in msg.transforms: (buf.set_transform_static if topic == '/tf_static' else buf.set_transform)(tr, 'bag')
                elif topic == '/hsa/wrench_100hz': w = msg.wrench; wrench.append((t - t0, w.force.x, w.force.y, w.force.z, w.torque.x, w.torque.y, w.torque.z))
                elif topic == '/hsa_odrive_control/joint_commands': wcmd.append((t - t0, msg.data[0]))
                elif topic == '/polyumi/target_gripper' and msg.points: grip.append((t - t0, float(np.median([p.positions[0] for p in msg.points[-4:]]))))
                elif topic == '/hsa/wrist/state':
                    a = hw.wrist_state_arrays(msg); ws.append((t - t0, float(np.mean(a[hw.KEY_WRIST_EXT])), float(np.abs(a[hw.KEY_WRIST_IQ]).max())))
                    wraw.append(np.concatenate([a[k] for k, _ in WRIST_COLS]))
                elif topic == '/platform_pose':
                    pp = msg.pose.position; po = msg.pose.orientation; plate.append((t - t0, pp.x * 1e3, pp.y * 1e3, pp.z * 1e3, float(np.degrees(np.linalg.norm(R.from_quat([po.x, po.y, po.z, po.w]).as_rotvec())))))
                elif topic == '/hsa/wrist_level': lvl.append((t - t0, msg.data))
                elif topic == '/polyumi/diag/inference_latency_s': lat.append((t - t0, msg.data))
                elif topic == '/polyumi/target_poses_traj' and msg.points:
                    tr = msg.points[0].transforms[0]; q = tr.rotation; chunks.append((t - t0, q.x, q.y, q.z, q.w))
            if not wrench: continue
            wr_ = np.array(wrench); wc = np.array(wcmd) if wcmd else np.zeros((0, 2)); gr = np.array(grip) if grip else np.zeros((0, 2)); wsa = np.array(ws) if ws else np.zeros((0, 3)); ch = np.array(chunks) if chunks else np.zeros((0, 5)); pla = np.array(plate) if plate else np.zeros((0, 5)); lv = np.array(lvl) if lvl else np.zeros((0, 2)); la = np.array(lat) if lat else np.zeros((0, 2))
            T = wr_[-1, 0]; p0 = None
            with open(out, 'w', newline='') as f:
                w_ = csv.writer(f); w_.writerow(['t_s', 'depth_along_key_mm', 'spin_about_key_deg', 'cmd_spin_about_key_deg', 'force_N', 'fx', 'fy', 'fz', 'tx', 'ty', 'tz',
                                                 'wrist_cmd_deg', 'wrist_ext_deg', 'wrist_iq_max_A', 'policy_level_01', 'applied_level_01', 'plate_dx_mm', 'plate_dy_mm', 'plate_dz_mm', 'plate_rot_deg', 'inference_latency_s', 'n_chunks_so_far'] + (WRIST_HDR if ws else []))
                for tt in np.arange(0.0, T, 0.1):
                    try: tf = buf.lookup_transform('fr3_link0', 'hsa_tcp', Time(nanoseconds=int((t0 + tt) * 1e9)))
                    except Exception: continue
                    tr = tf.transform.translation; q = tf.transform.rotation; p = np.array([tr.x, tr.y, tr.z]); Rm = R.from_quat([q.x, q.y, q.z, q.w])
                    if p0 is None: p0, R0, z0 = p, Rm, Rm.as_matrix()[:, 2]
                    def near(arr, col):
                        if len(arr) == 0: return ''
                        return round(float(arr[min(np.searchsorted(arr[:, 0], tt), len(arr) - 1), col]), 4)
                    cs = ''
                    if len(ch):
                        i = min(np.searchsorted(ch[:, 0], tt), len(ch) - 1); cs = round(float(np.degrees((R0.inv() * R.from_quat(ch[i, 1:5])).as_rotvec()[2])), 2)
                    fw = wr_[min(np.searchsorted(wr_[:, 0], tt), len(wr_) - 1)]
                    w_.writerow([round(tt, 1), round(float((p - p0) @ z0 * 1e3), 2), round(float(np.degrees((R0.inv() * Rm).as_rotvec()[2])), 2), cs,
                                 round(float(np.linalg.norm(fw[1:4])), 2), *np.round(fw[1:7], 3),
                                 near(wc, 1) if len(wc) else '', near(wsa, 1) if len(wsa) else '', near(wsa, 2) if len(wsa) else '', near(gr, 1) if len(gr) else '', near(lv, 1) if len(lv) else '', *[near(pla, c) if len(pla) else '' for c in (1, 2, 3, 4)], near(la, 1) if len(la) else '', int(np.searchsorted(ch[:, 0], tt)) if len(ch) else 0]
                                + (list(np.round(wraw[min(np.searchsorted(wsa[:, 0], tt), len(wraw) - 1)], 3)) if ws else []))
            print(f'rollout {policy}/{tag}', flush=True)
    eval_summary()


def eval_summary():
    """One row per evaluated condition: counts by outcome and failure code, median time to success."""
    import collections
    out = []
    for d in sorted(glob.glob(str(OUT / 'hardware/FR3/rollouts/*/ledger.csv'))):
        rows = list(csv.DictReader(open(d))); n = len(rows); s = sum(r['outcome'] == 'success' for r in rows)
        codes = collections.Counter(r['failure_code'] for r in rows if r['outcome'] != 'success'); ts = sorted(float(r['time_s']) for r in rows if r['outcome'] == 'success')
        out.append(dict(folder=pathlib.Path(d).parent.name, checkpoint=rows[0]['checkpoint'], condition=rows[0]['condition'], n_trials=n, n_success=s, success_rate=round(s / n, 3),
                        n_miss=codes.get('miss', 0), n_jam=codes.get('jam', 0), n_timeout=codes.get('timeout', 0), median_success_time_s=ts[len(ts) // 2] if ts else '',
                        first_trial=rows[0]['started_at'], last_trial=rows[-1]['started_at']))
    with open(OUT / 'hardware/FR3/rollouts/eval_summary.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(out[0].keys())); w.writeheader(); w.writerows(out)

def sim():
    maps = {'results_door/episodes.csv': 'sim/expert_schedule_study/episodes.csv', 'results_coupling/summary.csv': 'sim/coupling_study/summary.csv',
            'results_coupling/episodes.csv': 'sim/coupling_study/episodes.csv', 'results/episodes.csv': 'sim/arm_impedance_study/episodes.csv'}
    for s, d in maps.items():
        if (SIM / s).exists(): (OUT / d).parent.mkdir(parents=True, exist_ok=True); shutil.copy(SIM / s, OUT / d)
    for p in glob.glob(str(SIM / 'results_policy/*/episodes.csv')):
        name = pathlib.Path(p).parent.name; (OUT / 'sim/policy_conditions' / name).mkdir(parents=True, exist_ok=True); shutil.copy(p, OUT / 'sim/policy_conditions' / name / 'episodes.csv')
    for sub in ['results_press', 'heads']:
        for p in glob.glob(str(SIM / sub / '**/*.csv'), recursive=True) + glob.glob(str(SIM / sub / '**/*.json'), recursive=True):
            rel = pathlib.Path(p).relative_to(SIM); dst = OUT / 'sim' / str(rel).replace('results_press', 'press_sweep'); dst.parent.mkdir(parents=True, exist_ok=True); shutil.copy(p, dst)
    print('sim results copied', flush=True)

def training():
    dst = OUT / 'training'; dst.mkdir(parents=True, exist_ok=True)
    for logf in glob.glob(os.path.expanduser('~/hsa-ws/figure_data_training/*/logs.json.txt')):
        run = pathlib.Path(logf).parent.name; steps = []; epochs = {}
        for line in open(logf):
            if not line.strip(): continue
            r = json.loads(line); steps.append(r)
            if 'val_loss' in r: epochs[r['epoch']] = r
        with open(dst / f'{run}_epochs.csv', 'w', newline='') as f:
            w = csv.writer(f); w.writerow(['epoch', 'train_loss', 'val_loss', 'global_step'])
            for e, r in sorted(epochs.items()): w.writerow([e, round(r.get('train_loss', float('nan')), 5), round(r['val_loss'], 5), r.get('global_step', '')])
        with open(dst / f'{run}_steps.csv', 'w', newline='') as f:
            w = csv.writer(f); w.writerow(['global_step', 'epoch', 'train_loss', 'lr'])
            for r in steps:
                if 'train_loss' in r and 'lr' in r: w.writerow([r.get('global_step', ''), r.get('epoch', ''), round(r['train_loss'], 5), r['lr']])
        print(f'training {run}: {len(epochs)} epochs', flush=True)

if __name__ == '__main__':
    OUT.mkdir(parents=True, exist_ok=True)
    what = sys.argv[1:] or ['demos', 'wrist', 'sim', 'training', 'rollouts']
    if 'demos' in what: demos()
    if 'wrist' in what: wrist_stiffness()
    if 'sim' in what: sim()
    if 'training' in what: training()
    if 'rollouts' in what: rollouts()
    print('done', flush=True)
