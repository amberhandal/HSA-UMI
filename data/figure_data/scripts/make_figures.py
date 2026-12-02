"""
Make the figures from the CSVs in this folder. Each function is one figure; it writes figures/<name>.png and a row in
figures/manifest.csv (figure, function, png, csv sources) so a reader can trace every figure to its data.

    cd HSA-UMI/data/figure_data && python3 make_figures.py          # all
    python3 make_figures.py F02 F07                                   # some
"""

import csv, glob, pathlib, sys
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT = pathlib.Path(__file__).resolve().parent.parent
FIG = ROOT / 'figures'
C = dict(blue='#0072B2', orange='#E69F00', green='#009E73', red='#D55E00', purple='#CC79A7', sky='#56B4E9', grey='#7f7f7f', black='#222222')
LEVEL_COLORS = {0: C['red'], 60: C['orange'], 120: C['purple'], 180: C['blue'], 270: C['sky']}
LEVEL_NAMES = {0: '0 deg (stiffest)', 60: '60 deg', 120: '120 deg', 180: '180 deg (home)', 270: '270 deg (softest)'}
OUTCOME_COLORS = {'success': C['green'], 'miss': C['red'], 'jam': C['orange'], 'timeout': C['grey']}
plt.rcParams.update({'font.size': 10, 'axes.spines.top': False, 'axes.spines.right': False, 'axes.grid': True, 'grid.alpha': 0.3, 'figure.dpi': 120})
MANIFEST = []

def rel(p): return str(pathlib.Path(p).relative_to(ROOT)) if str(p).startswith(str(ROOT)) else str(p)

def done(fig, name, func, sources, caption):
    out = FIG / f'{name}.png'; fig.tight_layout(); fig.savefig(out, dpi=130); plt.close(fig)
    MANIFEST.append(dict(figure=name, caption=caption, function=func, png=rel(out), sources=' | '.join(sorted({rel(s) for s in sources}))))
    print(name, flush=True)

def F01_hardware_eval_success():
    srcs = sorted(glob.glob(str(ROOT / 'hardware/FR3/rollouts/*/ledger.csv')))
    labels = {'v2f_ep025_learned_level': 'force-only policy\n(tip cam + wrench + pose + level)\nlevel learned, n=27',
              'wplate_ep020_learned_level_wrist': 'wrist-aware policy\n(+ HSA currents/angles + plate)\nlevel learned, n=5'}
    fig, ax = plt.subplots(figsize=(6.5, 3.8))
    for i, f in enumerate(srcs):
        d = pd.read_csv(f); n = len(d); bottom = 0
        counts = {'success': (d.outcome == 'success').sum(), **{k: (d.failure_code == k).sum() for k in ('miss', 'jam', 'timeout')}}
        for k, v in counts.items():
            if v: ax.bar(i, v / n, bottom=bottom, color=OUTCOME_COLORS[k], width=0.55, label=k if i == 0 or k not in [h.get_label() for h in ax.containers] else None); ax.text(i, bottom + v / n / 2, f'{k} {v}', ha='center', va='center', color='white', fontsize=9); bottom += v / n
        ax.text(i, 1.02, f'{counts["success"]}/{n} = {counts["success"]/n:.0%}', ha='center', fontsize=10, fontweight='bold')
    ax.set_xticks(range(len(srcs))); ax.set_xticklabels([labels.get(pathlib.Path(f).parent.name, pathlib.Path(f).parent.name) for f in srcs], fontsize=9)
    ax.set_ylim(0, 1.12); ax.set_ylabel('fraction of trials'); ax.set_title('Hardware rollouts (FR3 + HSA wrist, 2026-12-01): outcome by policy')
    done(fig, 'F01_hardware_eval_success', 'F01_hardware_eval_success', srcs, 'Outcome of every hand-marked hardware trial per evaluated policy; failure codes miss (key stalls on the lock face), jam (seated, cannot turn), timeout.')

def F02_rollout_success_timeline():
    f = ROOT / 'hardware/FR3/rollouts/v2f_ep025_learned_level/per_trial/trial_04_r_08_success.csv'; d = pd.read_csv(f)
    fig, axs = plt.subplots(4, 1, figsize=(7.5, 7.5), sharex=True)
    axs[0].plot(d.t_s, d.depth_along_key_mm, color=C['blue']); axs[0].set_ylabel('depth along\nkey (mm)')
    axs[1].plot(d.t_s, d.spin_about_key_deg, color=C['purple'], label='measured'); axs[1].plot(d.t_s, d.cmd_spin_about_key_deg, color=C['grey'], lw=0.8, ls='--', label='commanded'); axs[1].set_ylabel('spin about\nkey (deg)'); axs[1].legend(loc='upper left', fontsize=8)
    axs[2].plot(d.t_s, d.force_N, color=C['red']); axs[2].set_ylabel('|external\nforce| (N)')
    axs[3].step(d.t_s, d.wrist_cmd_deg, color=C['black'], where='post', label='applied (ODrive command)'); axs[3].plot(d.t_s, d.wrist_ext_deg, color=C['orange'], lw=1, label='measured extension'); axs[3].plot(d.t_s, d.policy_level_01 * 270, color=C['sky'], lw=0.8, label='policy level slot x 270')
    axs[3].set_ylabel('wrist level\n(deg, 0 = stiff)'); axs[3].legend(loc='upper left', fontsize=8); axs[3].set_xlabel('time (s)')
    for a in axs:
        for t, lab in [(d.t_s[(d.depth_along_key_mm > 5).idxmax()], 'insert'), (d.t_s[(d.wrist_cmd_deg < 1).idxmax()], 'stiffen'), (d.t_s[(d.spin_about_key_deg > 60).idxmax()], 'turned'), (d.t_s[(d.wrist_cmd_deg > 260).idxmax()], 'soften + push')]:
            a.axvline(t, color=C['grey'], lw=0.6, ls=':')
            if a is axs[0]: a.text(t, a.get_ylim()[1] * 0.95 if False else 120, lab, fontsize=8, rotation=90, va='top', ha='right')
    axs[0].set_title('A successful rollout (force-only policy, trial 4)')
    done(fig, 'F02_rollout_success_timeline', 'F02_rollout_success_timeline', [f], 'Time series of a successful hardware trial: TCP depth and spin, external force, and the wrist level the policy requested vs what the applier commanded and the HSAs reached.')

def F03_wrist_aware_miss_vs_success():
    fs = {'success (trial 4)': ROOT / 'hardware/FR3/rollouts/wplate_ep020_learned_level_wrist/per_trial/trial_04_r_07_success.csv', 'miss (trial 3)': ROOT / 'hardware/FR3/rollouts/wplate_ep020_learned_level_wrist/per_trial/trial_03_r_06_failure_miss.csv'}
    fig, axs = plt.subplots(3, 1, figsize=(7.5, 6.2), sharex=True)
    for (lab, f), col in zip(fs.items(), [C['green'], C['red']]):
        d = pd.read_csv(f); axs[0].plot(d.t_s, d.depth_along_key_mm, color=col, label=lab); axs[1].plot(d.t_s, d.force_N, color=col); axs[2].plot(d.t_s, d.spin_about_key_deg, color=col)
    axs[0].axhline(30, color=C['grey'], ls=':', lw=0.8); axs[0].text(1, 32, 'lock face (~30 mm)', fontsize=8, color=C['grey'])
    axs[0].set_ylabel('depth along key (mm)'); axs[1].set_ylabel('|external force| (N)'); axs[2].set_ylabel('spin about key (deg)'); axs[2].set_xlabel('time (s)'); axs[0].legend(fontsize=8)
    axs[0].set_title('Wrist-aware policy: a success vs a miss stalled on the lock face')
    done(fig, 'F03_wrist_aware_miss_vs_success', 'F03_wrist_aware_miss_vs_success', list(fs.values()), 'The wrist-aware policy reaches the lock but, when the key lands on the face, pushes at 18-22 N without re-aligning; the demos contain no such recovery.')

def F04_demo_level_schedule():
    srcs = sorted(glob.glob(str(ROOT / 'hardware/FR3/demos/scheduled_stiffness/per_trial/*.csv'))); d = pd.concat([pd.read_csv(f, usecols=['stage_name', 'level_cmd_deg']) for f in srcs])
    d = d[d.stage_name != '']; d['level'] = d.level_cmd_deg.round().astype(int)
    stages = ['align', 'insert', 'hold', 'turn', 'push']; tab = d.groupby(['stage_name', 'level']).size().unstack(fill_value=0).reindex(stages); tab = tab.div(tab.sum(axis=1), axis=0)
    fig, ax = plt.subplots(figsize=(6.5, 3.6)); bottom = np.zeros(len(stages))
    for lvl in tab.columns:
        ax.bar(stages, tab[lvl], bottom=bottom, color=LEVEL_COLORS.get(lvl, C['grey']), label=LEVEL_NAMES.get(lvl, lvl), width=0.6); bottom += tab[lvl].values
    ax.set_ylabel('fraction of demo frames'); ax.set_title(f'Operator stiffness schedule in the {len(srcs)} scheduled demos'); ax.legend(fontsize=8, loc='center left', bbox_to_anchor=(1, 0.5))
    done(fig, 'F04_demo_level_schedule', 'F04_demo_level_schedule', srcs, 'Which wrist level the operator held during each stage of the scheduled demos: soft (180/270) to insert, stiff (0/120) to turn, soft again to push.')

def F05_demo_forces_by_set():
    srcs = {'scheduled_stiffness': 'scheduled', 'fixed_stiff_0deg': 'stiff\n0 deg', 'fixed_soft_270deg': 'soft\n270 deg'}
    files = [ROOT / f'hardware/FR3/demos/{k}/episodes.csv' for k in srcs]; ds = {srcs[k]: pd.read_csv(f) for k, f in zip(srcs, files)}
    fig, axs = plt.subplots(1, 4, figsize=(11, 3.4))
    for ax, col, title in zip(axs, ['insert_force_N', 'turn_force_N', 'push_force_N', 'peak_force_N'], ['median force, insert', 'median force, turn', 'median force, push', 'peak force']):
        data = [pd.to_numeric(d[col], errors='coerce').dropna() for d in ds.values()]
        bp = ax.boxplot(data, labels=[f'{k}\nn={len(x)}' for k, x in zip(ds, data)], patch_artist=True, widths=0.55, showfliers=False)
        for p, c in zip(bp['boxes'], [C['blue'], C['red'], C['sky']]): p.set_facecolor(c); p.set_alpha(0.6)
        ax.set_title(title, fontsize=10); ax.set_ylabel('N'); ax.tick_params(axis='x', labelsize=8)
    fig.suptitle('Demo contact forces by wrist condition: scheduled (soft insert, stiff turn, soft push) vs fixed stiff vs fixed soft', fontsize=10)
    done(fig, 'F05_demo_forces_by_set', 'F05_demo_forces_by_set', files, 'Per-episode median force during insert, turn, push and the episode peak, for the three demo sets.')

def F06_plate_deflection_vs_force():
    f = ROOT / 'hardware/FR3/wrist_stiffness/plate_deflection_vs_force.csv'; d = pd.read_csv(f)
    fig, ax = plt.subplots(figsize=(6.5, 4)); bins = np.arange(8, 42, 3)
    for lvl, g in d.groupby('level_deg'):
        if len(g) < 100: continue
        g = g.assign(b=pd.cut(g.force_N, bins)); m = g.groupby('b', observed=True).plate_deflection_mm.agg(['median', lambda x: x.quantile(0.25), lambda x: x.quantile(0.75), 'size'])
        m = m[m['size'] >= 15]; x = [iv.mid for iv in m.index]
        ax.plot(x, m['median'], 'o-', color=LEVEL_COLORS.get(lvl, C['grey']), label=f'{LEVEL_NAMES.get(lvl, lvl)}, n={len(g)}'); ax.fill_between(x, m.iloc[:, 1], m.iloc[:, 2], color=LEVEL_COLORS.get(lvl, C['grey']), alpha=0.15)
    ax.set_xlabel('|external force| (N)'); ax.set_ylabel('plate displacement from rest (mm)'); ax.set_title('HSA wrist compliance: plate deflection vs load, by level'); ax.legend(fontsize=8)
    done(fig, 'F06_plate_deflection_vs_force', 'F06_plate_deflection_vs_force', [f], 'Median (and interquartile band) of top-plate displacement against external force, per wrist level, from contact frames of the demos.')

def F07_training_curves():
    srcs = sorted(glob.glob(str(ROOT / 'training/*_epochs.csv'))); names = {'fr3_wrist_v2_sched_force': 'force-only (v2 scheduled demos)', 'fr3_wrist_stiff_force': 'force-only (stiff demos)', 'fr3_wrist_v2_sched_force_scene': 'force + scene camera', 'fr3_wrist_v2_sched_wrist_plate': 'force + HSA state + plate'}
    fig, axs = plt.subplots(1, 2, figsize=(10, 3.6))
    for f, c in zip(srcs, [C['green'], C['blue'], C['orange'], C['purple']]):
        d = pd.read_csv(f); n = pathlib.Path(f).stem.replace('_epochs', ''); axs[0].plot(d.epoch, d.train_loss, color=c, label=names.get(n, n)); axs[1].plot(d.epoch, d.val_loss, color=c, label=names.get(n, n))
    for a, t in zip(axs, ['training loss (diffusion MSE)', 'validation loss']): a.set_yscale('log'); a.set_xlabel('epoch'); a.set_title(t, fontsize=10)
    axs[1].legend(fontsize=8); fig.suptitle('Diffusion-policy training on lamb', fontsize=11)
    done(fig, 'F07_training_curves', 'F07_training_curves', srcs, 'Training and validation loss per epoch for the four hardware policies.')

def F08_sim_schedule_study():
    f = ROOT / 'sim/expert_schedule_study/episodes.csv'; d = pd.read_csv(f); d = d[d.study.isin(['schedule', 'schedule_hard'])]
    order = ['fixed_stiff', 'fixed_home', 'fixed_soft', 'soft_insert_stiff_turn', 'soft_insert_home_turn', 'soft_until_push', 'scale_soft_insert', 'scale_soft_until_push']
    tab = d.groupby(['label', 'study']).success.mean().unstack().reindex(order)
    fig, ax = plt.subplots(figsize=(8, 3.8)); x = np.arange(len(order)); w = 0.38
    ax.bar(x - w / 2, tab['schedule'], w, color=C['blue'], label='nominal lock (schedule, 15 eps each)'); ax.bar(x + w / 2, tab['schedule_hard'], w, color=C['red'], label='harder lock (schedule_hard, 15 eps each)')
    ax.set_xticks(x); ax.set_xticklabels([o.replace('_', '\n') for o in order], fontsize=8); ax.set_ylabel('success rate'); ax.set_ylim(0, 1.05); ax.set_title('Sim expert: fixed vs scheduled wrist stiffness, key-in-door'); ax.legend(fontsize=8, loc='upper center', bbox_to_anchor=(0.5, -0.32), ncol=2)
    done(fig, 'F08_sim_schedule_study', 'F08_sim_schedule_study', [f], 'Success of the scripted sim expert under fixed stiffness levels and stiffness schedules, on the nominal and the harder lock.')

def F09_sim_policy_frozen_level():
    groups = {'v1 policy': ('sim_door_v1', 'sim_door_v1_zsoft', 'sim_door_v1_zfrozen'), 'v2 policy (final)': ('fixedlock_policy_v2final', 'fixedlock_zsoft_v2final', 'fixedlock_zhome_v2final'), 'v3 policy (final)': ('fixedlock_policy_v3final', 'fixedlock_zsoft_v3final', 'fixedlock_zhome_v3final')}
    conds = ['level learned', 'level frozen soft', 'level frozen home']; srcs = []
    fig, ax = plt.subplots(figsize=(7, 3.8)); x = np.arange(len(groups)); w = 0.26
    for j, (cond, c) in enumerate(zip(conds, [C['green'], C['sky'], C['blue']])):
        vals = []
        for g, runs in groups.items():
            f = ROOT / f'sim/policy_conditions/{runs[j]}/episodes.csv'; srcs.append(f); d = pd.read_csv(f); vals.append((d.success == True).mean()); ax.text(x[list(groups).index(g)] + (j - 1) * w, vals[-1] + 0.02, f'{(d.success == True).sum()}/{len(d)}', ha='center', fontsize=8)
        ax.bar(x + (j - 1) * w, vals, w, color=c, label=cond)
    ax.set_xticks(x); ax.set_xticklabels(list(groups)); ax.set_ylabel('success rate (30 episodes)'); ax.set_ylim(0, 1.1); ax.legend(fontsize=8); ax.set_title('Sim policies: same checkpoint, stiffness column learned vs frozen at rollout')
    done(fig, 'F09_sim_policy_frozen_level', 'F09_sim_policy_frozen_level', srcs, 'Each sim policy rolled out with its predicted level, or with the level frozen soft or at home; the scheduled (v3) policy needs its schedule.')

def F10_hardware_depth_overlays():
    srcs = sorted(glob.glob(str(ROOT / 'hardware/FR3/rollouts/v2f_ep025_learned_level/per_trial/trial_*.csv')))
    fig, ax = plt.subplots(figsize=(7.5, 4)); seen = set()
    for f in srcs:
        d = pd.read_csv(f); name = pathlib.Path(f).stem; code = 'success' if name.endswith('success') else name.split('_')[-1]
        ax.plot(d.t_s, d.depth_along_key_mm.clip(lower=-5, upper=90), color=OUTCOME_COLORS[code], lw=1, alpha=0.8, label=code if code not in seen else None); seen.add(code)
    ax.axhline(30, color=C['grey'], ls=':', lw=0.8); ax.text(1, 32, 'lock face', fontsize=8, color=C['grey']); ax.axhline(70, color=C['grey'], ls=':', lw=0.8); ax.text(1, 72, 'seated', fontsize=8, color=C['grey'])
    ax.set_xlabel('time (s)'); ax.set_ylabel('depth along key (mm, clipped to [-5, 90])'); ax.set_xlim(0, 110); ax.legend(fontsize=8); ax.set_title('Force-only policy, all 27 trials: key depth over time by outcome')
    done(fig, 'F10_hardware_depth_overlays', 'F10_hardware_depth_overlays', srcs, 'Key depth for every force-only trial: successes seat at ~70 mm and open; misses stall near the lock face; jams seat but never turn; timeouts dither before seating.')

if __name__ == '__main__':
    FIG.mkdir(exist_ok=True); want = sys.argv[1:]
    for name, fn in sorted((k, v) for k, v in globals().items() if k[:1] == 'F' and k[1:3].isdigit() and callable(v)):
        if not want or any(name.startswith(w) for w in want): fn()
    old = {r['figure']: r for r in csv.DictReader(open(FIG / 'manifest.csv'))} if (FIG / 'manifest.csv').exists() else {}
    for r in MANIFEST: old[r['figure']] = r
    with open(FIG / 'manifest.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=['figure', 'caption', 'function', 'png', 'sources']); w.writeheader(); w.writerows(old[k] for k in sorted(old))
