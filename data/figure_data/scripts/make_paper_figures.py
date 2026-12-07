"""
Figures and tables for the RSS 2027 abstract, every comparison at a matched sample size (first N episodes or trials
of each condition, chronological). Cool palette (blues, greens, purples). Writes paper/*.png, paper/*.csv and
paper/manifest.csv (figure, caption, function, png, sources, sampling).

    cd HSA-UMI/data/figure_data && python3 scripts/make_paper_figures.py [P1 P2 ...]
"""
import csv, glob, json, os, pathlib, sys
import numpy as np, pandas as pd
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt

ROOT = pathlib.Path(__file__).resolve().parent.parent; OUT = ROOT / 'paper'; TABLES = ROOT / 'tables'
FER = ROOT / 'hardware/FER'; FR3 = ROOT / 'hardware/FR3'
C = {'stiff': '#2B2D73', 'home': '#3A6FB0', 'soft': '#7FB3E6', 'scheduled': '#1FA187', 'rigid': '#6A4C93', 'lavender': '#9B7EDE',
     'green': '#1B7F5A', 'grey': '#9AA0A6', 'ink': '#22262E', 'teal': '#2A9D8F'}
OUTCOME = {'success': C['scheduled'], 'miss': C['rigid'], 'jam': C['home'], 'timeout': C['grey']}
LEVEL = {0: C['stiff'], 60: '#4B4FA8', 120: C['home'], 180: '#5C94D6', 270: C['soft']}
LEVEL_NAME = {0: '0 deg (stiffest)', 60: '60 deg', 120: '120 deg', 180: '180 deg (home)', 270: '270 deg (softest)'}
plt.rcParams.update({'font.size': 10, 'axes.spines.top': False, 'axes.spines.right': False, 'axes.grid': True, 'grid.alpha': 0.3, 'figure.dpi': 120, 'axes.titlesize': 11})
MANIFEST = []

def rel(p): p = str(p); return p.replace(str(ROOT) + '/', '').replace(os.path.expanduser('~/hsa-ws/'), 'hsa-ws/')
def done(fig, name, func, sources, caption, sampling):
    out = OUT / f'{name}.png'; fig.tight_layout(); fig.savefig(out, dpi=140); plt.close(fig)
    MANIFEST.append(dict(figure=name, caption=caption, function=func, png=rel(out), sources=' | '.join(sorted({rel(s) for s in sources})), sampling=sampling)); print(name, flush=True)

# ----- hardware sources -----
DEMO_SETS = {'rigid/v2': ('FER', 'rigid mount', C['rigid']), 'wrist/v1': ('FER', 'wrist soft, 360 deg', C['soft']),
             'fr3_wrist_ee_cam/v2': ('FR3', 'wrist scheduled', C['scheduled']), 'fr3_wrist_ee_cam/stiff': ('FR3', 'wrist stiff, 0 deg', C['stiff'])}
def demo_table(n=80):
    f = ROOT / 'hardware/episode_forces_FER_and_FR3.csv'; d = pd.read_csv(f); d = d[d.kind == 'demo']; rows = []
    for ds, (robot, label, _) in DEMO_SETS.items():
        g = d[d.dataset == ds].sort_values('episode').head(n); g = g.assign(stored=pd.to_datetime(g.stored_at.str.replace(r'[+-]\d\d:\d\d$', '', regex=True)))
        gaps = g.sort_values('stored').stored.diff().dt.total_seconds(); gaps = gaps[(gaps > 0) & (gaps < 1200)]
        last = g.open_peak_F_N if g.open_peak_F_N.notna().any() else g.push_peak_F_N
        rows.append({'robot': robot, 'condition': label, 'n': len(g), 'seated %': round(100 * (g.outcome == 'success').mean()), 'peak |F| N': round(g.peak_F_N.median(), 1),
                     'peak |F| IQR': f'{g.peak_F_N.quantile(.25):.0f}-{g.peak_F_N.quantile(.75):.0f}', 'insert peak N': round(g.insert_peak_F_N.median(), 1), 'turn peak N': round(g.turn_peak_F_N.median(), 1),
                     'push peak N': round(last.median(), 1), 'duration s': round(g.duration_s.median(), 1), 'demos / h': round(3600 / gaps.median(), 1), 'median gap s': round(gaps.median())})
    return pd.DataFrame(rows), f

def P1_table_demos_matched():
    t, f = demo_table(80); t.to_csv(TABLES / 'P1_table_demos_matched80.csv', index=False)
    fig, ax = plt.subplots(figsize=(12.5, 2.2)); ax.axis('off')
    tb = ax.table(cellText=t.values, colLabels=t.columns, loc='center', cellLoc='center', colWidths=[0.05, 0.16] + [0.079] * (len(t.columns) - 2)); tb.auto_set_font_size(False); tb.set_fontsize(8.5); tb.scale(1, 1.5)
    for (r, c), cell in tb.get_celld().items():
        cell.set_edgecolor('#d0d4da')
        if r == 0: cell.set_facecolor('#E8EEF7'); cell.set_text_props(weight='bold')
    ax.set_title('Demonstration collection by embodiment, first 80 demos of each set (medians)', pad=6)
    done(fig, 'P1_table_demos_matched80', 'P1_table_demos_matched', [f], 'Teleoperated demos, first 80 per set: seated rate, contact forces (peak of |F| per episode and per stage), duration, and throughput (demos per hour from the sidecar timestamps, gaps over 20 min excluded). FER and FR3 are different arms: the clean pairs are rigid vs soft wrist on the FER and scheduled vs stiff on the FR3.', 'first 80 episodes per set')

ROLLOUT_SETS = [('FER rigid mount', FER / 'rollouts/rigid_v2f_best/ledger.csv', 'rigid_v2f_best', C['rigid']),
                ('FER wrist fixed soft', FER / 'rollouts/wrist_v1_noarducam_ep030/ledger.csv', 'wrist_v1_noarducam_ep030', C['soft']),
                ('FR3 wrist scheduled\n(level learned)', FR3 / 'rollouts/v2f_ep025_learned_level/ledger.csv', 'v2f_ep025_learned_level', C['scheduled']),
                ('FR3 wrist fixed stiff\n(stiff-demo policy)', FR3 / 'rollouts/stiff_f_ep015_wrist_stiff_0deg/ledger.csv', 'stiff_f_ep015_wrist_stiff_0deg', C['stiff'])]
FR3_SETS = ROLLOUT_SETS[2:]
def ledger(path, n=20):
    l = pd.read_csv(path).sort_values('rollout').head(n); l['code'] = l.failure_code.fillna('').astype(str).str.split(',').str[0].str.strip()
    l.loc[l.outcome == 'success', 'code'] = 'success'; return l

def P2_hardware_rollouts_n20():
    fig, ax = plt.subplots(figsize=(8.5, 4)); srcs = []
    for i, (label, path, _, _) in enumerate(ROLLOUT_SETS):
        l = ledger(path); srcs.append(path); n = len(l); b = 0
        for k in ['success', 'miss', 'jam', 'timeout']:
            v = (l.code == k).sum()
            if v: ax.bar(i, v / n, bottom=b, color=OUTCOME[k], width=0.55, label=k if i == 0 or k not in ax.get_legend_handles_labels()[1] else None); ax.text(i, b + v / n / 2, f'{k} {v}', ha='center', va='center', color='white', fontsize=9); b += v / n
        s = (l.code == 'success').sum(); ax.text(i, 1.02, f'{s}/{n}', ha='center', fontweight='bold')
    ax.set_xticks(range(len(ROLLOUT_SETS))); ax.set_xticklabels([r[0] for r in ROLLOUT_SETS], fontsize=9); ax.set_ylim(0, 1.12); ax.set_ylabel('fraction of 20 trials'); ax.set_title('Policy rollouts on hardware, first 20 trials per condition')
    done(fig, 'P2_hardware_rollouts_n20', 'P2_hardware_rollouts_n20', srcs, 'Diffusion-policy rollouts, first 20 trials of each hardware condition. FER conditions are the FER key-in-door task with the rigid mount or the soft wrist (success = door opened); the FR3 conditions are the same task on the FR3 (success = unlocked and pushed open): the scheduled-demo policy with its level applied, and the fixed-stiff-demo policy holding 0 deg.', 'first 20 trials per condition')

def P3_rollout_force_traces_n20():
    fig, ax = plt.subplots(figsize=(7.5, 4)); srcs = []; grid = np.arange(0, 45, 0.2)
    def band(series, color, label):
        M = np.array([np.interp(grid, t, f, right=np.nan) for t, f in series]); med = np.nanmedian(M, 0); lo, hi = np.nanpercentile(M, 25, 0), np.nanpercentile(M, 75, 0)
        ax.plot(grid, med, color=color, label=f'{label}, n={len(series)}'); ax.fill_between(grid, lo, hi, color=color, alpha=0.18)
    for label, _, key, color in ROLLOUT_SETS[:2]:
        series = []
        for f in sorted(glob.glob(str(FER / f'rollouts/{key}/per_trial/trial_*.csv')), key=lambda p: int(pathlib.Path(p).name.split('_')[1]))[:20]:
            d = pd.read_csv(f); srcs.append(f); series.append((d.t_s.values, d.force_N_zeroed.values))
        band(series, color, label)
    for label, _, key, color in FR3_SETS:
        series = []
        for f in sorted(glob.glob(str(FR3 / f'rollouts/{key}/per_trial/trial_*.csv')), key=lambda p: int(pathlib.Path(p).name.split('_')[1]))[:20]:
            d = pd.read_csv(f); srcs.append(f); moving = d.index[d.depth_along_key_mm.abs() > 1]; t0 = max(d.t_s[moving[0]] - 1.0, 0) if len(moving) else 0
            bias = d.force_N[d.t_s < t0 + 0.5].median() if t0 > 0.5 else d.force_N.iloc[:5].median(); series.append((d.t_s.values - t0, (d.force_N - bias).clip(lower=0).values))
        band(series, color, label.replace('\n', ' '))
    ax.set_xlabel('time from first motion (s)'); ax.set_ylabel('|external force| at the flange (N)'); ax.set_ylim(0); ax.legend(fontsize=8); ax.set_title('Contact force during rollouts, median and interquartile band')
    done(fig, 'P3_rollout_force_traces_n20', 'P3_rollout_force_traces_n20', srcs, 'Median and interquartile band of |F| over the first 20 trials per condition, all outcomes. FER traces are from the bags at 100 Hz, zeroed before each trial; FR3 traces at 10 Hz, bias before first motion removed.', 'first 20 trials per condition')

def P4_sim_policy_frozen_level():
    groups = {'v1 policy\n(aligned demos)': ('sim_door_v1', 'sim_door_v1_zsoft', 'sim_door_v1_zfrozen'), 'v2 policy\n(mixed demos)': ('fixedlock_policy_v2final', 'fixedlock_zsoft_v2final', 'fixedlock_zhome_v2final'), 'v3 policy\n(contact-aware demos)': ('fixedlock_policy_v3final', 'fixedlock_zsoft_v3final', 'fixedlock_zhome_v3final')}
    conds = [('level learned', C['scheduled']), ('level frozen soft', C['soft']), ('level frozen home', C['home'])]; srcs = []
    fig, ax = plt.subplots(figsize=(7, 3.8)); x = np.arange(len(groups)); w = 0.26
    for j, (cond, c) in enumerate(conds):
        vals = []
        for gi, (g, runs) in enumerate(groups.items()):
            f = ROOT / f'sim/policy_conditions/{runs[j]}/episodes.csv'; srcs.append(f); d = pd.read_csv(f).head(30); vals.append((d.success == True).mean()); ax.text(x[gi] + (j - 1) * w, vals[-1] + 0.02, f'{int((d.success == True).sum())}/30', ha='center', fontsize=8)
        ax.bar(x + (j - 1) * w, vals, w, color=c, label=cond)
    ax.set_xticks(x); ax.set_xticklabels(list(groups), fontsize=9); ax.set_ylabel('success rate, 30 episodes'); ax.set_ylim(0, 1.12); ax.legend(fontsize=8, loc='upper left'); ax.set_title('Sim: the same checkpoint with its stiffness output learned or frozen')
    done(fig, 'P4_sim_policy_frozen_level', 'P4_sim_policy_frozen_level', srcs, 'Each sim diffusion policy rolled out with its predicted stiffness level, or with the level frozen soft or at home; 30 episodes per cell (15 nominal + 15 stiff lock).', '30 episodes per cell')

def P5_sim_expert_schedules():
    f = ROOT / 'sim/expert_schedule_study/episodes.csv'; d = pd.read_csv(f); d = d[d.study.isin(['schedule', 'schedule_hard'])]
    order = ['fixed_stiff', 'fixed_home', 'fixed_soft', 'soft_insert_stiff_turn', 'soft_insert_home_turn', 'soft_until_push', 'scale_soft_insert', 'scale_soft_until_push']
    tab = d.groupby(['label', 'study']).success.mean().unstack().reindex(order); fig, ax = plt.subplots(figsize=(8, 3.8)); x = np.arange(len(order)); w = 0.38
    ax.bar(x - w / 2, tab['schedule'], w, color=C['home'], label='nominal lock'); ax.bar(x + w / 2, tab['schedule_hard'], w, color=C['rigid'], label='harder lock')
    ax.set_xticks(x); ax.set_xticklabels([o.replace('_', '\n') for o in order], fontsize=8); ax.set_ylabel('success rate, 15 episodes'); ax.set_ylim(0, 1.05); ax.legend(fontsize=8, loc='upper center', bbox_to_anchor=(0.5, -0.3), ncol=2); ax.set_title('Sim expert: fixed vs scheduled wrist stiffness')
    done(fig, 'P5_sim_expert_schedules', 'P5_sim_expert_schedules', [f], 'Scripted expert on the sim door task, 15 aiming-error episodes per schedule, nominal and harder lock. No fixed level solves both; the schedules do.', '15 episodes per schedule and lock')

def P6_wrist_compliance():
    f = FR3 / 'wrist_stiffness/plate_deflection_vs_force.csv'; d = pd.read_csv(f); fig, ax = plt.subplots(figsize=(6.5, 4)); bins = np.arange(8, 42, 3)
    for lvl, g in d.groupby('level_deg'):
        if len(g) < 100: continue
        g = g.assign(b=pd.cut(g.force_N, bins)); m = g.groupby('b', observed=True).plate_deflection_mm.agg(['median', lambda x: x.quantile(.25), lambda x: x.quantile(.75), 'size']); m = m[m['size'] >= 15]; x = [iv.mid for iv in m.index]
        ax.plot(x, m['median'], 'o-', color=LEVEL[lvl], label=f'{LEVEL_NAME[lvl]}, n={len(g)}'); ax.fill_between(x, m.iloc[:, 1], m.iloc[:, 2], color=LEVEL[lvl], alpha=0.15)
    ax.set_xlabel('|external force| (N)'); ax.set_ylabel('top-plate displacement from rest (mm)'); ax.set_title('Wrist compliance by stiffness level (demo contact frames)'); ax.legend(fontsize=8)
    done(fig, 'P6_wrist_compliance', 'P6_wrist_compliance', [f], 'Top-plate displacement against external force per wrist level, from contact frames of the demos; rest pose taken at the same level. Median and interquartile band per 3 N bin.', 'all contact frames; bins with under 15 samples dropped')

def _events(t, force, level, spin):
    """Times of first sustained contact, the stiffen command after it, turn completion and the soften command after it."""
    t = np.asarray(t); force = np.asarray(force); level = np.asarray(level); spin = np.asarray(spin); dt = np.median(np.diff(t)); k = max(int(0.5 / dt), 1)
    hot = np.convolve((force > 8).astype(float), np.ones(k) / k, 'same') > 0.9; ic = np.argmax(hot) if hot.any() else None
    if ic is None: return {}
    out = {'contact': t[ic]}; st = np.where((level[ic:] <= 120) & (level[ic:] < level[ic]))[0]
    if len(st): out['stiffen'] = t[ic + st[0]]
    tr = np.where(np.abs(spin) > 45)[0]
    if len(tr):
        out['turned'] = t[tr[0]]; so = np.where(level[tr[0]:] >= 180)[0]
        if len(so): out['soften'] = t[tr[0] + so[0]]
    return out

def P7_switch_timing():
    roll = sorted(glob.glob(str(FR3 / 'rollouts/v2f_ep025_learned_level/per_trial/trial_*_success.csv')), key=lambda p: int(pathlib.Path(p).name.split('_')[1]))
    demos = sorted(glob.glob(str(FR3 / 'demos/scheduled_stiffness/per_trial/*.csv')))[:len(roll)]; rows = []
    for kind, files, lc in [('operator (demos)', demos, 'level_cmd_deg'), ('policy (rollouts)', roll, 'wrist_cmd_deg')]:
        for f in files:
            d = pd.read_csv(f); e = _events(d.t_s, d.force_N, d[lc], d.spin_about_key_deg)
            rows.append(dict(kind=kind, file=rel(f), contact_to_stiffen_s=e.get('stiffen', np.nan) - e.get('contact', np.nan) if 'stiffen' in e else np.nan, turned_to_soften_s=e.get('soften', np.nan) - e.get('turned', np.nan) if 'soften' in e else np.nan))
    df = pd.DataFrame(rows); df.to_csv(TABLES / 'P7_switch_timing.csv', index=False)
    fig, axs = plt.subplots(1, 2, figsize=(8, 3.6))
    for ax, col, title in zip(axs, ['contact_to_stiffen_s', 'turned_to_soften_s'], ['first contact to stiffen command', 'turn complete to soften command']):
        data = [df[df.kind == k][col].dropna() for k in ['operator (demos)', 'policy (rollouts)']]
        bp = ax.boxplot(data, labels=[f'operator\n(demos) n={len(data[0])}', f'policy\n(rollouts) n={len(data[1])}'], patch_artist=True, widths=0.5, showfliers=True)
        for p, c in zip(bp['boxes'], [C['home'], C['scheduled']]): p.set_facecolor(c); p.set_alpha(0.65)
        for i, x in enumerate(data): ax.scatter(np.full(len(x), i + 1) + np.random.default_rng(0).uniform(-0.12, 0.12, len(x)), x, s=12, color=C['ink'], alpha=0.6, zorder=3)
        ax.set_title(title, fontsize=10); ax.set_ylabel('s')
    fig.suptitle(f'When the stiffness switches happen: operator vs learned policy (FR3, first {len(roll)} of each)', fontsize=10)
    done(fig, 'P7_switch_timing', 'P7_switch_timing', demos + roll, 'Delay from first sustained contact (|F| > 8 N for 0.5 s) to the stiffen command (level at or below 120 deg), and from turn completion (spin past 45 deg) to the soften command (level at or above 180 deg). Operator: the first N scheduled demos; policy: the N successful rollouts.', f'{len(roll)} demos vs {len(roll)} successful rollouts')

def P8_success_vs_force():
    pts = []; srcs = []
    pf = pd.read_csv(FER / 'rollouts/peak_force_per_rollout.csv'); srcs.append(FER / 'rollouts/peak_force_per_rollout.csv')
    for label, path, key, color in ROLLOUT_SETS[:2]:
        l = ledger(path); srcs.append(path); g = pf[pf.label.str.startswith('rigid v2f_best' if 'rigid' in key else 'wrist_extended noarducam')].head(20)
        pts.append(dict(label=label.replace('\n', ' '), group='hardware rollouts (n=20)', marker='o', color=color, force=g.peak_flange_N.median(), success=(l.code == 'success').mean()))
    for label, path, key, color in FR3_SETS:
        l = ledger(path); srcs.append(path); peaks = []
        for f in sorted(glob.glob(str(FR3 / f'rollouts/{key}/per_trial/trial_*.csv')), key=lambda p: int(pathlib.Path(p).name.split('_')[1]))[:20]:
            d = pd.read_csv(f); peaks.append(d.force_N.max()); srcs.append(f)
        pts.append(dict(label=label.replace('\n', ' '), group='hardware rollouts (n=20)', marker='o', color=color, force=np.median(peaks), success=(l.code == 'success').mean()))
    for ver, runs in {'v1': ('sim_door_v1', 'sim_door_v1_zsoft', 'sim_door_v1_zfrozen'), 'v3': ('fixedlock_policy_v3final', 'fixedlock_zsoft_v3final', 'fixedlock_zhome_v3final')}.items():
        for run, (cond, color) in zip(runs, [('learned', C['scheduled']), ('frozen soft', C['soft']), ('frozen home', C['home'])]):
            f = ROOT / f'sim/policy_conditions/{run}/episodes.csv'; srcs.append(f); d = pd.read_csv(f).head(30)
            pts.append(dict(label=f'sim {ver} policy, {cond}', group='sim policies (n=30)', marker='s', color=color, force=d.peak_force_N.median(), success=(d.success == True).mean()))
    f = ROOT / 'sim/expert_schedule_study/episodes.csv'; srcs.append(f); d = pd.read_csv(f); d = d[d.study == 'schedule']; d['peak'] = d[['peak_insert_N', 'peak_turn_N', 'peak_push_N']].max(axis=1)
    for lab, color in [('fixed_stiff', C['stiff']), ('fixed_home', C['home']), ('fixed_soft', C['soft']), ('soft_insert_home_turn', C['scheduled'])]:
        g = d[d.label == lab]; pts.append(dict(label=f'sim expert, {lab}', group='sim expert (n=15)', marker='^', color=color, force=g.peak.median(), success=g.success.mean()))
    df = pd.DataFrame(pts); df.to_csv(TABLES / 'P8_success_vs_force.csv', index=False)
    fig, ax = plt.subplots(figsize=(7.5, 4.6))
    OFF = {'sim expert, fixed_soft': (-6, -11, 'right'), 'sim v3 policy, learned': (0, -11, 'center'), 'sim expert, soft_insert_home_turn': (5, 3, 'left'), 'sim expert, fixed_home': (-6, -3, 'right'),
           'sim v1 policy, learned': (6, 3, 'left'), 'FR3 wrist scheduled (level learned)': (6, 3, 'left'), 'FR3 wrist fixed stiff (stiff-demo policy)': (6, 3, 'left'), 'sim v1 policy, frozen home': (6, 3, 'left'), 'FER wrist fixed soft': (-6, -10, 'right'), 'sim expert, fixed_stiff': (-6, -3, 'right'),
           'sim v3 policy, frozen soft': (-6, 3, 'right'), 'sim v3 policy, frozen home': (6, 3, 'left'), 'sim v1 policy, frozen soft': (6, 3, 'left'), 'FER rigid mount': (6, 3, 'left')}
    for _, r in df.iterrows():
        dx, dy, ha = OFF.get(r.label, (4, 4, 'left')); ax.scatter(r.force, r.success, marker=r.marker, color=r.color, s=70, edgecolor='white', zorder=3); ax.annotate(r.label, (r.force, r.success), (dx, dy), textcoords='offset points', fontsize=6.5, color=C['ink'], ha=ha)
    from matplotlib.lines import Line2D
    ax.legend(handles=[Line2D([], [], marker=m, color='none', markerfacecolor=C['grey'], markersize=8, label=g) for g, m in [('hardware rollouts (n=20)', 'o'), ('sim policies (n=30)', 's'), ('sim expert (n=15)', '^')]] + [Line2D([], [], marker='o', color='none', markerfacecolor=c, markersize=8, label=l) for l, c in [('stiff / rigid', C['stiff']), ('home', C['home']), ('soft', C['soft']), ('scheduled / learned', C['scheduled']), ('rigid mount', C['rigid'])]], fontsize=7, loc='upper right')
    ax.set_xlabel('median peak |F| per episode (N)'); ax.set_ylabel('success rate'); ax.set_ylim(-0.05, 1.08); ax.set_xlim(0, 108); ax.set_title('Success against reflected force, every condition')
    done(fig, 'P8_success_vs_force', 'P8_success_vs_force', srcs, 'One point per condition: success rate against the median per-episode peak force. Hardware: first 20 rollouts; sim policies: 30 episodes; sim expert: 15 episodes on the nominal lock. Marker is the source, colour the stiffness condition.', 'hardware 20, sim policy 30, sim expert 15')

def P9_start_pose_repeatability():
    f = FR3 / 'rollouts/start_pose_per_trial.csv'
    if not f.exists(): print('P9 skipped: no start_pose_per_trial.csv'); return
    d = pd.read_csv(f); fig, axs = plt.subplots(1, 2, figsize=(8.5, 3.8))
    for ev, g in d.groupby('eval'):
        col = C['scheduled'] if ev.startswith('v2f') else C['rigid']; axs[0].scatter(g.dx_mm, g.dy_mm, color=col, s=28, label=f'{ev}, n={len(g)}', alpha=0.8); axs[1].scatter(g.dist_mm, g.dang_deg, color=col, s=28, alpha=0.8)
    axs[0].axhline(0, color=C['grey'], lw=0.6); axs[0].axvline(0, color=C['grey'], lw=0.6); axs[0].set_xlabel('start x offset from reference (mm, base frame)'); axs[0].set_ylabel('start y offset (mm)'); axs[0].set_aspect('equal'); axs[0].legend(fontsize=7)
    axs[1].set_xlabel('start position offset (mm)'); axs[1].set_ylabel('start orientation offset (deg)'); axs[1].axvline(15, color=C['grey'], ls=':', lw=0.8); axs[1].axhline(5, color=C['grey'], ls=':', lw=0.8); axs[1].text(15.3, axs[1].get_ylim()[1] * 0.95, 'start-pose check\ntolerance', fontsize=7, color=C['grey'], va='top')
    fig.suptitle('Where each rollout actually started: TCP pose after homing, relative to the taught reference', fontsize=10)
    s = d.groupby('eval')[['dist_mm', 'dang_deg']].agg(['median', 'max']).round(1); s.to_csv(TABLES / 'P9_start_pose_repeatability.csv'); print(s)
    done(fig, 'P9_start_pose_repeatability', 'P9_start_pose_repeatability', [f], 'TCP pose in the first second of every rollout bag, relative to the start_pose_ref in fr3_hsa.yaml (the taught home). Each point is one trial.', 'every bag')

def P10_fer_demo_force_trace_rigid_vs_wrist():
    """One FER demo each: the rigid key mount (rigid_v2 ep 18) and the HSA wrist fully extended (wrist_v1 ep 77)."""
    picks = [('rigid mount (rigid_v2, demo 18)', FER / 'demos/rigid_v2/per_trial/ep0018.csv', C['rigid']),
             ('HSA wrist, soft 360 deg (wrist_v1, demo 77)', FER / 'demos/wrist_v1_extended/per_trial/ep0077.csv', C['soft'])]
    fig, ax = plt.subplots(figsize=(8, 3.6))
    for label, f, color in picks:
        d = pd.read_csv(f); ax.plot(d.t_s, d.force_N, color=color, label=label, lw=1.4)
        for i in np.where(np.diff(d.stage.values) != 0)[0]:
            ax.axvline(d.t_s[i + 1], color=color, ls=':', lw=0.8); ax.text(d.t_s[i + 1], ax.get_ylim()[1] if False else 30.5, d.stage_name[i + 1], fontsize=7, color=color, rotation=0, ha='left', va='bottom')
    ax.set_xlabel('time in demo (s)'); ax.set_ylabel('|external force| (N)'); ax.set_ylim(0, 33); ax.legend(fontsize=8, loc='lower right')
    ax.set_title('Key-in-lock contact force in one teleoperated demo: rigid mount vs HSA wrist (FER)')
    done(fig, 'P10_fer_demo_force_trace_rigid_vs_wrist', 'P10_fer_demo_force_trace_rigid_vs_wrist', [f for _, f, _ in picks],
         'External force magnitude over one representative demo per embodiment on the FER, with the operator\'s stage changes marked (insert, turn, open). Same two episodes as the earlier version of this figure.', 'one demo per condition, chosen by eye')


def P11_fer_rollout_lateral_force():
    """Median lateral force (Fy, base frame) per rollout against the demos\' range: failures cluster near -18 N."""
    conds = [('Rigid mount', ['rigid_v2f_best'], 'rigid_v2', C['rigid']), ('Wrist, no plate cam', ['wrist_v1_noarducam_ep030'], 'wrist_v1_extended', C['soft']),
             ('Wrist + plate cam', ['wrist_v1_arducam_ep025', 'wrist_v1_arducam_ep025_b'], 'wrist_v1_extended', C['home'])]
    n = 12; srcs = []; fig, ax = plt.subplots(figsize=(8, 4.2)); rows = []
    for i, (label, evals, demo_set, color) in enumerate(conds):
        demo_fy = np.concatenate([pd.read_csv(f).fy.values for f in sorted(glob.glob(str(FER / f'demos/{demo_set}/per_trial/*.csv')))[:80]])
        lo, hi, med = np.percentile(demo_fy, 5), np.percentile(demo_fy, 95), np.median(demo_fy)
        ax.add_patch(plt.Rectangle((i - 0.4, lo), 0.8, hi - lo, color='#E6E9EF', zorder=1)); ax.hlines(med, i - 0.4, i + 0.4, color=C['grey'], lw=1.5, zorder=2)
        trials = []
        for ev in evals:
            led = pd.read_csv(FER / f'rollouts/{ev}/ledger.csv').set_index('rollout'); srcs.append(FER / f'rollouts/{ev}/ledger.csv')
            for f in sorted(glob.glob(str(FER / f'rollouts/{ev}/per_trial/trial_*.csv')), key=lambda p: int(pathlib.Path(p).name.split('_')[1])):
                k = int(pathlib.Path(f).name.split('_')[1]); trials.append((f, led.loc[k, 'outcome'] == 'success'))
        trials = trials[:n]; succ = 0
        for j, (f, ok) in enumerate(trials):
            d = pd.read_csv(f); srcs.append(f); fy = float(d.fy.median()); succ += ok; rows.append(dict(condition=label, file=rel(f), success=ok, median_fy_N=round(fy, 2)))
            ax.scatter(i + (j - n / 2) / n * 0.6, fy, color=C['scheduled'] if ok else C['rigid'], s=34, zorder=3, edgecolor='white', lw=0.5)
        ax.text(i, -21.5, f'{label}\n{succ}/{len(trials)}', ha='center', va='top', fontsize=9)
    ax.axhline(-15, color=C['ink'], ls='--', lw=0.8); ax.text(2.45, -14.6, '-15 N', fontsize=8, ha='right')
    from matplotlib.lines import Line2D; from matplotlib.patches import Patch
    ax.legend(handles=[Patch(color='#E6E9EF', label='demos, 5th to 95th percentile (first 80)'), Line2D([], [], color=C['grey'], label='demo median'),
                       Line2D([], [], marker='o', color='none', markerfacecolor=C['scheduled'], markersize=7, label='successful rollout'),
                       Line2D([], [], marker='o', color='none', markerfacecolor=C['rigid'], markersize=7, label='failed rollout')], fontsize=7.5, loc='upper center', bbox_to_anchor=(0.5, -0.02), ncol=4)
    ax.set_xticks([]); ax.set_xlim(-0.6, 2.6); ax.set_ylim(-24, 3); ax.set_ylabel('median Fy over the trial (N)'); ax.set_title('FER rollouts: lateral force per trial, failures push hard against the lock face')
    pd.DataFrame(rows).to_csv(TABLES / 'P11_fer_rollout_lateral_force.csv', index=False)
    done(fig, 'P11_fer_rollout_lateral_force', 'P11_fer_rollout_lateral_force', srcs, 'Each dot is one FER rollout: the median lateral force Fy (base frame, raw wrench) over the trial, first 12 trials per condition, against the 5th to 95th percentile band and median of the same quantity over the first 80 demos of that embodiment.', 'first 12 rollouts per condition; first 80 demos per embodiment for the band')


def P12_sim_learned_vs_frozen_soft_turn():
    """The sim v1 policy with its stiffness learned vs frozen soft: peak force and jams on the stiff lock, openings after insertion."""
    pol = pd.read_csv(ROOT / 'sim/policy_conditions/fixedlock_policy/episodes.csv'); soft = pd.read_csv(ROOT / 'sim/policy_conditions/fixedlock_zsoft/episodes.csv')
    srcs = [ROOT / 'sim/policy_conditions/fixedlock_policy/episodes.csv', ROOT / 'sim/policy_conditions/fixedlock_zsoft/episodes.csv']
    stiff = lambda d: d[d.cylinder_friction == d.cylinder_friction.max()]  # noqa: E731
    names = ['policy chooses\nthe level', 'level frozen\nsoft']; cols = [C['scheduled'], C['soft']]
    inserted = lambda d: (d.depth_mm > 20).sum()  # noqa: E731
    panels = [('peak force per episode, stiff lock (median)', [stiff(pol).peak_force_N.median(), stiff(soft).peak_force_N.median()], '{:.0f} N', 'N'),
              ('jammed episodes, stiff lock', [int((stiff(pol).result == 'jammed').sum()), int((stiff(soft).result == 'jammed').sum())], '{:.0f}', 'episodes'),
              ('door openings after insertion', [100 * (pol.success == True).sum() / inserted(pol), 100 * (soft.success == True).sum() / inserted(soft)], '{:.0f} %', '% of inserted episodes')]
    fig, axs = plt.subplots(1, 3, figsize=(10.5, 3.4))
    for ax, (title, vals, fmt, ylab) in zip(axs, panels):
        bars = ax.bar(names, vals, color=cols, width=0.55)
        for b, v in zip(bars, vals): ax.text(b.get_x() + b.get_width() / 2, v + max(vals) * 0.02, fmt.format(v), ha='center', fontsize=9)
        ax.set_title(title, fontsize=10); ax.set_ylabel(ylab); ax.set_ylim(0, max(vals) * 1.25 if max(vals) else 1)
    axs[2].text(0, panels[2][1][0] / 2, f'{int((pol.success == True).sum())} / {inserted(pol)}', ha='center', color='white', fontsize=9)
    axs[2].text(1, panels[2][1][1] / 2, f'{int((soft.success == True).sum())} / {inserted(soft)}', ha='center', color='white', fontsize=9)
    fig.suptitle('Sim v1 policy, 30 episodes each: learning the stiffness level vs holding the wrist soft', fontsize=10)
    done(fig, 'P12_sim_learned_vs_frozen_soft_turn', 'P12_sim_learned_vs_frozen_soft_turn', srcs, 'The same sim checkpoint rolled out with its predicted stiffness level and with the level frozen soft: median peak force and jam count on the stiff lock (the harder cylinder friction), and door openings as a fraction of episodes that inserted past 20 mm.', '30 episodes per condition (15 per lock)')


def _l1_series(files, n_bias_s=0.3):
    """Per trial: (t, L1 of force, L1 of torque), each component zeroed on its median over the first n_bias_s."""
    out = []
    for f in files:
        d = pd.read_csv(f); pre = d[d.t_s <= n_bias_s]
        F = d[['fx', 'fy', 'fz']].values - pre[['fx', 'fy', 'fz']].median().values
        T = d[['tx', 'ty', 'tz']].values - pre[['tx', 'ty', 'tz']].median().values
        out.append((d.t_s.values, np.abs(F).sum(1), np.abs(T).sum(1)))
    return out


def P13_rollout_wrench_L1_rigid_vs_wrist():
    """L1 norm of the Franka's external wrench during rollouts: rigid key mount vs the HSA wrist, same arm (FER), first 20 trials each."""
    sets = [('no wrist (rigid mount)', FER / 'rollouts/rigid_v2f_best/per_trial', C['rigid']),
            ('HSA wrist, fixed soft', FER / 'rollouts/wrist_v1_noarducam_ep030/per_trial', C['soft'])]
    fr3 = [('FR3, HSA wrist scheduled (level learned)', FR3 / 'rollouts/v2f_ep025_learned_level/per_trial', C['scheduled']),
           ('FR3, HSA wrist fixed stiff', FR3 / 'rollouts/stiff_f_ep015_wrist_stiff_0deg/per_trial', C['stiff'])]
    grid = np.arange(0, 45, 0.2); srcs = []; rows = []
    fig, axs = plt.subplots(2, 2, figsize=(11, 7), sharex=True)
    def band(ax, series, col, color, label):
        M = np.array([np.interp(grid, t, v[col], right=np.nan) for t, *v in [(t, F, T) for t, F, T in series]])
        ax.plot(grid, np.nanmedian(M, 0), color=color, label=f'{label}, n={len(series)}'); ax.fill_between(grid, np.nanpercentile(M, 25, 0), np.nanpercentile(M, 75, 0), color=color, alpha=0.18)
    for group, axcol, title in [(sets, 0, 'FER: no wrist vs HSA wrist'), (fr3, 1, 'FR3: HSA wrist, two policies')]:
        for label, d, color in group:
            files = sorted(glob.glob(str(d / 'trial_*.csv')), key=lambda p: int(pathlib.Path(p).name.split('_')[1]))[:20]; srcs += files
            series = _l1_series(files); band(axs[0, axcol], series, 0, color, label); band(axs[1, axcol], series, 1, color, label)
            for f, (t, F, T) in zip(files, series): rows.append(dict(condition=label, file=rel(f), peak_force_L1_N=round(float(F.max()), 2), median_force_L1_N=round(float(np.median(F[t > 2])), 2), peak_torque_L1_Nm=round(float(T.max()), 3), median_torque_L1_Nm=round(float(np.median(T[t > 2])), 3)))
        axs[0, axcol].set_title(title, fontsize=10); axs[0, axcol].legend(fontsize=8, loc='upper left'); axs[1, axcol].set_xlabel('time from the first action chunk (s)')
    axs[0, 0].set_ylabel('L1 of external force |fx|+|fy|+|fz| (N)'); axs[1, 0].set_ylabel('L1 of external torque |tx|+|ty|+|tz| (N m)')
    for ax in axs.ravel(): ax.set_ylim(0)
    fig.suptitle('External wrench at the Franka flange during policy rollouts (L1 norms, median and interquartile band, first 20 trials)', fontsize=10)
    pd.DataFrame(rows).to_csv(TABLES / 'P13_rollout_wrench_L1.csv', index=False)
    done(fig, 'P13_rollout_wrench_L1_rigid_vs_wrist', 'P13_rollout_wrench_L1_rigid_vs_wrist', srcs, 'L1 norm of the force and of the torque part of the Franka external wrench estimate (base frame, each component zeroed on its median over the first 0.3 s of the trial), median and interquartile band over the first 20 rollouts per condition. Left: the FER key-in-lock task with the rigid key mount vs the HSA wrist held soft; right: the FR3 door task with the wrist scheduled by the policy vs held stiff.', 'first 20 trials per condition')


if __name__ == '__main__':
    OUT.mkdir(exist_ok=True); TABLES.mkdir(exist_ok=True); want = sys.argv[1:]
    for name, fn in sorted((k, v) for k, v in globals().items() if k[:1] == 'P' and k[1:2].isdigit() and callable(v)):
        if not want or any(name.startswith(w) for w in want): fn()
    old = {r['figure']: r for r in csv.DictReader(open(OUT / 'manifest.csv'))} if (OUT / 'manifest.csv').exists() else {}
    for r in MANIFEST: old[r['figure']] = r
    with open(OUT / 'manifest.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=['figure', 'caption', 'function', 'png', 'sources', 'sampling']); w.writeheader(); w.writerows(old[k] for k in sorted(old))
