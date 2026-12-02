"""Per-episode force / duration / outcome summary from every HSA-UMI replay_buffer.zarr + sidecars."""
import os, json, glob, csv
import numpy as np, zarr

ROOT = "/home/amber-handal/hsa-ws/HSA-UMI/data/key_in_hole"
OUT = "/home/amber-handal/hsa-ws/figure_data/hardware"
SETS = [  # (relative path, robot, kind, default condition)
    ("rigid/v1", "fer", "demo", "rigid"),
    ("rigid/v2", "fer", "demo", "rigid"),
    ("passive/v1", "fer", "demo", "passive_wrist"),
    ("wrist/v1", "fer", "demo", "wrist_extended"),
    ("rigid/v1/eval/ep045", "fer", "rollout", "rigid"),
    ("rigid/v1/eval/force_best", "fer", "rollout", "rigid"),
    ("fr3_wrist_ee_cam/v2", "fr3", "demo", "wrist_scheduled"),
    ("fr3_wrist_ee_cam/stiff", "fr3", "demo", "wrist_contracted"),
    ("fr3_wrist_ee_cam/extended", "fr3", "demo", "wrist_extended"),
]
STAGES = ["align", "insert", "hold", "turn", "push", "open"]
rows = []
for rel, robot, kind, cond_default in SETS:
    d = os.path.join(ROOT, rel)
    g = zarr.open(os.path.join(d, "replay_buffer.zarr"), "r")
    ends = g["meta/episode_ends"][:]
    starts = np.concatenate([[0], ends[:-1]])
    W = g["data/robot0_ext_wrench"][:] if "robot0_ext_wrench" in g["data"] else np.full((int(ends[-1]), 6), np.nan)
    T = g["data/timestamp"][:].ravel()
    S = g["data/stage"][:].ravel() if "stage" in g["data"] else None
    EXT = g["data/robot0_wrist_ext_deg"][:] if "robot0_wrist_ext_deg" in g["data"] else None
    IQ = g["data/robot0_wrist_iq"][:] if "robot0_wrist_iq" in g["data"] else None
    side = {}
    for p in glob.glob(os.path.join(d, "episodes", "episode_*.json")):
        j = json.load(open(p)); side[int(j.get("episode", os.path.basename(p)[8:12]))] = j
    for i, (s, e) in enumerate(zip(starts, ends)):
        j = side.get(i, {})
        F = np.linalg.norm(W[s:e, :3], axis=1); M = np.linalg.norm(W[s:e, 3:], axis=1)
        names = j.get("stage_names") or []
        r = dict(dataset=rel, robot=robot, kind=kind, episode=i,
                 condition=j.get("condition", cond_default) or cond_default,
                 outcome=j.get("outcome", ""), stopped_by=j.get("stopped_by", ""),
                 action_source=j.get("action_source", ""), stored_at=j.get("stored_at", ""),
                 n_steps=e - s, duration_s=round(float(T[e-1] - T[s]), 2) if e - s > 1 else 0,
                 max_stage=j.get("max_stage", ""),
                 peak_F_N=round(float(F.max()), 2), p95_F_N=round(float(np.percentile(F, 95)), 2),
                 median_F_N=round(float(np.median(F)), 2), mean_F_N=round(float(F.mean()), 2),
                 peak_Fy_abs_N=round(float(np.abs(W[s:e, 1]).max()), 2),
                 peak_Fz_abs_N=round(float(np.abs(W[s:e, 2]).max()), 2),
                 peak_M_Nm=round(float(M.max()), 2),
                 force_time_integral_Ns=round(float(np.trapz(F, T[s:e])), 1) if e - s > 1 else 0)
        for st in STAGES:
            r[f"{st}_s"] = ""; r[f"{st}_peak_F_N"] = ""; r[f"{st}_wrist_ext_deg"] = ""
        if S is not None and names:
            st_ep = S[s:e]
            for k, nm in enumerate(names):
                m = st_ep == k
                if m.any() and nm in STAGES:
                    r[f"{nm}_s"] = round(float(m.sum()) / max(1, (e - s)) * r["duration_s"], 2)
                    r[f"{nm}_peak_F_N"] = round(float(F[m].max()), 2)
                    if EXT is not None:
                        r[f"{nm}_wrist_ext_deg"] = round(float(np.median(EXT[s:e][m])), 1)
        if EXT is not None:
            ext = EXT[s:e]
            r["wrist_ext_median_deg"] = round(float(np.median(ext)), 1)
            r["wrist_ext_min_deg"] = round(float(np.median(ext, axis=1).min()), 1)
            r["wrist_ext_max_deg"] = round(float(np.median(ext, axis=1).max()), 1)
            lvl = np.median(ext, axis=1)
            r["wrist_level_switches"] = int((np.abs(np.diff(lvl)) > 60).sum())
        else:
            r["wrist_ext_median_deg"] = r["wrist_ext_min_deg"] = r["wrist_ext_max_deg"] = r["wrist_level_switches"] = ""
        r["wrist_iq_peak_A"] = round(float(np.abs(IQ[s:e]).max()), 2) if IQ is not None else ""
        rows.append(r)
    print(f"{rel:32s} {robot} {kind:7s} eps={len(ends):4d} peakF median={np.nanmedian([x['peak_F_N'] for x in rows if x['dataset']==rel]):.1f} N")
cols = list(rows[0].keys())
with open(os.path.join(OUT, "demo_and_rollout_episode_forces.csv"), "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=cols); w.writeheader(); w.writerows(rows)
print("wrote", len(rows), "rows")
