# The earlier figure-data bundle's README (2026-12-01), kept for its figure -> file map and raw-store paths.
# Its paths refer to ~/hsa-ws/figure_data/; the same files now live under data/figure_data/ as described in ../../README.md.

# figure_data — raw tables behind the HSA wrist figures (built 2026-12-01)

Everything small enough to plot from (CSV/JSON/MD) is copied here. The big binary stores (zarr, rosbags,
videos, zips) stay where they are and are listed under "Raw stores" with paths. Rebuild the extracted
tables with `scratchpad/extract_forces.py` (copy kept at the bottom of this file as a recipe).

## 1. Hardware (FER station + NUhaptics FR3)

### Per-episode force / duration / outcome — the main table
`hardware/demo_and_rollout_episode_forces.csv` (597 rows). One row per episode from every
`replay_buffer.zarr` under `HSA-UMI/data/key_in_hole/`, joined with the per-episode sidecar JSON.
Columns: dataset, robot (fer|fr3), kind (demo|rollout), episode, condition, outcome, stopped_by,
action_source, stored_at, n_steps, duration_s, max_stage, peak_F_N, p95_F_N, median_F_N, mean_F_N,
peak_Fy_abs_N, peak_Fz_abs_N, peak_M_Nm, force_time_integral_Ns, per-stage `<stage>_s` /
`<stage>_peak_F_N` / `<stage>_wrist_ext_deg` (align, insert, hold, turn, push, open),
wrist_ext_median/min/max_deg, wrist_level_switches (>60 deg jumps of the median leg), wrist_iq_peak_A.
Force = |F| of `robot0_ext_wrench[:, :3]` (Franka external wrench, base frame, as recorded at 30 Hz).

| dataset | robot | kind | eps | success | peak F median (N) | duration median (s) | wrist |
|---|---|---|---|---|---|---|---|
| rigid/v1 | FER | demos | 81 | 53 | 34.0 | 28.1 | none (rigid key mount) |
| rigid/v2 | FER | demos | 113 | 100 | 34.2 | 33.7 | none |
| wrist/v1 | FER | demos | 102 | 100 | 26.1 | 23.6 | HSA wrist, 360 deg (fully extended, floppy) |
| passive/v1 | FER | demos | 80 | n/a | n/a | 8.7 | passive wrist; no wrench channel, no outcome labels (old recorder) |
| rigid/v1/eval/ep045 | FER | rollouts | 11 | 3 | 34.1 | 38.1 | none |
| rigid/v1/eval/force_best | FER | rollouts | 3 | 0 | 19.5 | 31.4 | none |
| fr3_wrist_ee_cam/v2 | FR3 | demos | 116 | 116 | 25.2 | 28.2 | SCHEDULED: ~180 deg align/insert, 0 deg turn, ~100 push (sidecar says "wrist_extended") |
| fr3_wrist_ee_cam/stiff | FR3 | demos | 80 | 80 | 31.8 | 28.8 | 0 deg throughout (contracted = stiff) |
| fr3_wrist_ee_cam/extended | FR3 | demos | 11 | 11 | 25.1 | 26.9 | 270 deg throughout |

Stiffness levels in degrees of HSA extension: 0 = contracted/stiff, 180/270/360 = progressively softer
(home z01 0.5 is the stiff setting on the ODrive wrist; see notes/STIFFNESS_PLAN.md).
Rigid vs wrist on the FER (34 N vs 26 N peak, 34 s vs 24 s per demo) is the "less force, higher throughput" figure.

### Rollout evals with success labels (ledgers typed live by `rollout_ledger`)
`hardware/eval_ledger_*.csv` — columns rollout, placement_id, dx_mm, dy_mm, dtheta_deg, outcome,
failure_code, insertion_depth_mm, time_s, hsa_hours, notes, checkpoint, condition, bag, started_at.

| file | robot | condition | checkpoint | n | seated |
|---|---|---|---|---|---|
| eval_ledger_rigid_v2_v2f_best.csv | FER | rigid | rigid v2 force, best | 20 | 13 |
| eval_ledger_wrist_v1_noarducam_ep030.csv | FER | wrist extended | wrist v1 no tip cam, ep30 | 20 | 9 |
| eval_ledger_wrist_v1_arducam_ep025.csv | FER | wrist extended | wrist v1 + tip cam, ep25 | 6 | 0 |
| eval_ledger_wrist_v1_arducam_ep025_b.csv | FER | wrist extended | same, ghost filter on | 6 | 0 |
| eval_ledger_wrist_v1_plate_ep035.csv | FER | wrist extended | plate task, ep35 | 3 | 0 |
| eval_ledger_rigid_v1_ep045.csv | FER | rigid | rigid v1 ep45 | 6 | 3 |

`hardware/eval_rollouts_peak_force_from_bags.csv` (55 rows) — the same rollouts with `peak_flange_N`
computed from the rosbag wrench (`arm_impedance/bag_forces.py`). This is the file behind
F14_hardware_force_vs_acp: rigid rollouts 34.8 N median vs wrist 22-23 N.
`hardware/all_hardware_ledgers_merged.csv` + `_summary.md` — every demo + eval ledger in one sim-compatible
schema (`arm_impedance/hsa_ledger.py` output); no force columns.

**There are NO FR3 rollout evals yet** (v2 scheduled / stiff policies were still training on lamb on 11-29).
When you run them with `rollout_session.sh`, the ledger lands in
`HSA-UMI/data/key_in_hole/fr3_wrist_ee_cam/<set>/eval/<label>/ledger.csv` + `bags/`; run
`python -m arm_impedance.bag_forces <eval dir> --out ...` for the force column, then append to the tables above.

`hardware/rollout_force_timeseries_from_bags.csv` (100 Hz |F|, zeroed on the 2 s before each trial, for the 20 rigid
v2f_best and 20 wrist noarducam_ep030 rollouts; built with `scratchpad/bag_timeseries.py` in a venv with `rosbags`)
and `hardware/rigid_rollout_force_timeseries_fer.csv` (30 Hz |F| from the ep045 / force_best replay buffers).

### Demo ledgers and sidecars (as recorded)
`hardware/demo_ledger_*.csv` — export_dataset per-demo ledgers (outcome, stopped_by, duration, stage
durations insert_s/turn_s/open_s or align/insert/hold/turn/push, wrench age stats).
`hardware/sidecars_*.csv` — every `episodes/episode_NNNN.json` flattened (adds camera settings, wrist
extension/command/iq medians per leg, plate visibility, tf failures).

### Raw stores (not copied)
| what | path | size |
|---|---|---|
| FER rigid demos v1 / v2 | HSA-UMI/data/key_in_hole/rigid/{v1,v2}/replay_buffer.zarr (+ .zarr.zip, bags/session_*) | 5.9 G / 11 G |
| FER wrist demos v1 | HSA-UMI/data/key_in_hole/wrist/v1/replay_buffer.zarr, key_in_hole_wrist_v1_fixed.zarr.zip; bags/ 77 G | 12 G |
| FER passive demos | HSA-UMI/data/key_in_hole/passive/v1 | 2.2 G |
| FER rollout bags (wrench 1 kHz, target_poses_traj, tf) | .../rigid/v2/eval/v2f_best/bags, .../wrist/v1/eval/*/bags | 0.8-12 G each |
| FR3 demos scheduled / stiff / extended | HSA-UMI/data/key_in_hole/fr3_wrist_ee_cam/{v2,stiff,extended}/replay_buffer.zarr | 23 G / 18 G / 2.2 G |
| FR3 rigid EE-cam | HSA-UMI/data/key_in_hole/fr3_rigid_ee_cam/v1 — EMPTY store (session died 11-20), no episodes | 44 K |
| June 2026 FER rigid (old stack, no wrench, no success labels) | hsa-ws/data/key_in_hole_v{1,2,3,3_clean}, hsa-ws/eval_runs/key_v{2,3}_epoch* | — |

Wrist zarr channels: robot0_ext_wrench, robot0_wrist_ext_deg/cmd_deg/iq/torque/motor_temp..., robot0_plate_pos/rot/visible,
stage, timestamp, camera0_rgb (tip), camera1_rgb (wrist cam), camera2_rgb (scene, FR3 only).

## 2. Simulation (robosuite_wrist KeyDoor, `robosuite_wrist/scripts/arm_impedance/`)

| file | rows | what | figures |
|---|---|---|---|
| sim/expert_schedule_study_results_door.csv | 490 | scripted expert, 7 stiffness schedules x aiming errors x normal/hard lock; success, peak_insert/turn/push_N, peak_turn_Nm, n_switches, contact_to_open_s | door_day/01, 02, F9 (floppy vs stiff vs scheduled, expert) |
| sim/wrist_z_sweep_results_z.csv | 270 | fixed wrist level z sweep (z, twist) x errors: success, peak_flange_N, leg_k — **success-vs-force colour-coded by stiffness level** | z_sweep.png |
| sim/wrist_schedule_study_results_wrist.csv | 333 | wrist_z / wrist_schedule / mechanism study, peak forces, switches | wrist_schedules.png |
| sim/arm_only_impedance_study_results.csv | 948 | rigid (wrist contracted) arm impedance sweeps: k_t, k_r, clip, ceiling, schedule; success, peak_flange_N | success_maps, stiffness_sweeps, schedules.png (README) |
| sim/policy_frozen_z_evals/*.csv, sim/policy_frozen_z_evals_ALL.csv | 30/run | diffusion policy v1/v2/v3: learned z vs frozen soft vs frozen home (fixedlock_*), 50-demo size study, head-on-v3; per-episode success, peak_force_N, time_s, n_switches, z_before/after_unlock | T1, T4, F1, F5, F6, F10, door_day/01 |
| robosuite_wrist/.../results_policy/<run>/traces/*.csv (not copied) | per tick | t, z_policy, cmd, wrist_z, depth_mm, force_N, moment_Nm per episode | F6, F8 |
| sim/residual_rl/*_training_episodes.csv | 150-400 | SAC residual training curves (success, peak_force_N, n_switches per episode) | F11, F17 |
| sim/residual_rl/*_eval.csv | 20-30 | residual actor / zero / random-noise / structured-noise evals, timing + contact stats | F12, F13, T5 |
| sim/press_sweep_lock1.5*.csv | 603 | induced force distribution vs wrist command u (hover / seated) | F15, F16 |
| sim/coupling_study_summary.csv, _episodes.csv | 8 | coupled HSA vs decoupled wrist stiffness head vs #demos | door_day/04 |
| sim/heads/*.csv | 30 | stiffness-head MLP variants (proprio / image / privileged) | T3 |

`policy_frozen_z_evals_ALL.csv` adds run / z_condition (learned_z, frozen_soft, frozen_home) / policy_version.
Canonical runs: `fixedlock_policy` + `fixedlock_zsoft` + `fixedlock_zhome` (v1), `*_v2final`, `*_v3final`.
Caveat: pre-11-20 bases need the legacy arrangement; `size50_*_policy` (no `_ccw`) and `diag_v3_legacy_today` are
the broken-arrangement runs (0/30 at 70-120 N) — use the `_ccw` ones.

Sim figure scripts: paper_figures.py (F1-F10, T1-T5), door_day_figures.py, exploration_curves_figure.py (F17),
press_figure.py (F16), ledger_figures.py (success_map/forces from any episodes.csv), z_figures.py, wrist_figures.py,
door_figures.py, make_figures.py. Hardware figure scripts: hsa_ros2/scripts/plot_wrench_phases.py, plot_outcomes.py,
plot_rollout.py, plot_dataset.py; `hsa_ros2/figures.py`. F14 and wrist/v1/figures/force_rigid_vs_wrist.png were drawn
from scratchpad scripts that are gone — the data is `eval_rollouts_peak_force_from_bags.csv` and the table above.

## 3. Figures drawn from this bundle (`figures/`, each as .png/.pdf/.svg + the script)

| figure | script | data | draft section |
|---|---|---|---|
| rigid_vs_flexible_force_throughput | rigid_vs_flexible_figure.py | hardware/demo_and_rollout_episode_forces.csv, eval_rollouts_peak_force_from_bags.csv | demos collection, variable stiffness is useful (real), VIC-insufficient |
| induced_wrench_distribution | fig_induced_wrench.py | sim/press_sweep_lock1.5.csv | Methods: properties of finetuning devices (fig:wrench_distribution) |
| sim_expert_schedules | fig_sim_expert_schedules.py | sim/expert_schedule_study_results_door.csv | variable stiffness is useful (sim) |
| sim_policy_frozen_z | fig_sim_policy_frozen_z.py | sim/policy_frozen_z_evals_ALL.csv | learning to vary stiffness |
| success_vs_force_budget | fig_success_vs_force_budget.py | door + policy + hardware rollout CSVs | success vs reflected force by stiffness level |
| exploration_and_finetuning | fig_exploration.py | sim/residual_rl/*.csv | RL-finetuning with wrench exploration |
| hardware_all_sets | fig_hardware_all_sets.py | hardware/demo_and_rollout_episode_forces.csv, eval_rollouts_peak_force_from_bags.csv | every FER + FR3 set: force, throughput, success, bent keys |
| rigid_mount_evals | fig_rigid_evals.py | hardware/rollout_force_timeseries_from_bags.csv, rigid_rollout_force_timeseries_fer.csv, sidecars | no-wrist evals (checkpoints, force traces) |
| sim_pipeline_finetuning | fig_pipeline_finetune.py | sim/residual_rl/*.csv | Methods pipeline + fine-tuning curves |

`figures/figures_for_abstract.tex` has the `\includegraphics` blocks and draft captions. Palette: stiffness level =
light→dark blue (#6fb0f0 soft, #2a78d6 home, #1b4b96 stiff), scheduled/learned = orange #eb6834; marker shape is the
secondary encoding for the ramp. Run any script from `figure_data/figures/`.

## Recipe
The extraction script is `extract_forces.py` next to this README (`python3 figure_data/extract_forces.py`).
