# figure_data — every table behind the HSA wrist figures

Organised so that a reader can tell what a file is from its path alone:

```
hardware/              real-robot data, one folder per arm
  FER/                 Franka Emika Robot (the FER station), Oct 2026: rigid key mount or the HSA wrist fully extended
    demos/<set>/       teleoperated demonstrations         per_trial/epNNNN.csv + episodes.csv + ledger.csv + sidecars.csv
    rollouts/<eval>/   diffusion-policy rollouts           per_trial/trial_NN_<outcome>[_<code>].csv + ledger.csv
  FR3/                 Franka Research 3 (NUhaptics NUC) + HSA wrist + EE Arducam, Nov-Dec 2026
    demos/<set>/       same layout as FER
    rollouts/<eval>/   per_trial/trial_NN_r_MM_<outcome>[_<code>].csv + ledger.csv + wrist_switches.jsonl + unmarked_bags/
    wrist_stiffness/   plate deflection vs load samples, by stiffness level
  episode_forces_FER_and_FR3.csv   one row per episode of every set above (forces, duration, outcome, per-stage force)
  all_ledgers_sim_schema.csv/.md   every demo and eval ledger in the sim's episode schema
sim/                   robosuite KeyDoor (MuJoCo), FR3 + Stewart-wrist model, one folder per study
training/              the four diffusion-policy runs on lamb (loss per epoch and per step)
tables/                derived tables for the abstract (P1 demo table, switch timing, success vs force, start poses)
scripts/               everything that builds or plots this folder
figures/, paper/       rendered figures (not committed)
```

Sample sizes are in each `episodes.csv` / `ledger.csv`; every abstract figure uses the FIRST N of a set (chronological) so
compared conditions have equal n. Conventions: forces are the Franka external wrench estimate in the base frame, |F| in
newtons; `depth_along_key_mm` is TCP travel along the key axis from the first sample; `spin_about_key_deg` the rotation
about that axis; stiffness level in degrees of HSA extension, 0 = contracted = stiffest, 270/360 = fully extended = softest.

## hardware/FER (station, Oct 2026)

| set | what | n | wrist |
|---|---|---|---|
| `demos/rigid_v1` | key-in-door demos (insert, turn, open), rigid key mount, first arrangement | 81 (53 seated) | none |
| `demos/rigid_v2` | key-in-door demos (insert, turn, open), rigid key mount | 113 (100 seated) | none |
| `demos/wrist_v1_extended` | key-in-door demos, HSA wrist fixed fully extended (360 deg) | 102 (100 seated) | soft, fixed |
| `demos/passive_v1` | passive wrist, old recorder: pose and stage only, no wrench, no outcome labels | 80 | passive |
| `rollouts/rigid_v2f_best` | policy trained on rigid_v2 (tip cam + force), best checkpoint | 20 (13 opened the door) | none |
| `rollouts/wrist_v1_noarducam_ep030` | policy on wrist_v1 without the baseplate camera, epoch 30 | 20 (9) | soft, fixed |
| `rollouts/wrist_v1_arducam_ep025`, `_b` | same with the baseplate camera (b: ghost filter on) | 6 + 6 (0) | soft, fixed |
| `rollouts/wrist_v1_plate_ep035` | plate-observation policy, epoch 35 | 3 (0) | soft, fixed |
| `rollouts/rigid_v1_ep045`, `rigid_v1_force_best` | rigid_v1 policies, recorded by the demo recorder (replay buffers) | 11 (3), 3 (0) | none |

Demo per-trial columns (from the replay buffers, ~30 Hz): `t_s, stage, stage_name (insert/turn/open), depth_along_key_mm,
spin_about_key_deg, force_N, eef_x..eef_rz (TCP pose, base frame, m and rotation vector), act_x..act_rz (commanded pose),
fx..tz (raw wrench)`, plus for the wrist set the six-axis HSA channels `hsa_ext_deg_i, hsa_cmd_deg_i, hsa_iq_A_i,
hsa_torque_Nm_i, hsa_fet_C_i, hsa_motor_C_i` and `plate_x..plate_rz, plate_visible`. `episodes.csv` has one row per
demo (outcome, duration, peak and median force); `ledger.csv` and `sidecars.csv` are the recorder's own per-episode
records (stage durations, wrench staleness, camera settings).

Rollout per-trial columns (bag evals, 100 Hz): `t_s` from the ledger's start, `force_N_zeroed` (|F| after subtracting
the median wrench of the 2 s before the trial), `fx..tz` raw, and for the wrist evals every per-axis field of
`/hsa/wrist/state` (`hsa_ext_deg_i, hsa_cmd_deg_i, hsa_iq_A_i, hsa_iq_setpoint_A_i, hsa_torque_Nm_i,
hsa_torque_target_Nm_i, hsa_motor_pos_turns_i, hsa_motor_vel_turns_s_i, hsa_bus_V_i, hsa_bus_A_i, hsa_fet_C_i,
hsa_motor_C_i, hsa_errors_i, hsa_axis_state_i`, newest sample at or before each instant). The replay-buffer evals
(rigid_v1_*) have the demo columns instead. `rollouts/peak_force_per_rollout.csv` is the per-trial peak force table used by the earlier figures.

## hardware/FR3 (NUhaptics NUC, Nov-Dec 2026)

| set | what | n | wrist |
|---|---|---|---|
| `demos/scheduled_stiffness` | key-in-door demos, operator switches the level: soft to insert, stiff to turn, soft to push | 116 | scheduled |
| `demos/fixed_stiff_0deg` | same task, wrist held at 0 deg throughout | 80 | stiff, fixed |
| `demos/fixed_soft_270deg` | same task, wrist held at 270 deg throughout | 11 | soft, fixed |
| `rollouts/v2f_ep025_learned_level` | policy on the scheduled demos (tip cam + wrench + pose + level), epoch 25; level predicted by the policy and applied | 27 (13 open) | learned |
| `rollouts/wplate_ep020_learned_level_wrist` | same demos, also observing HSA currents/angles and the plate, epoch 20 | 5 (1) | learned |

Demo per-trial columns as for the FER, with five stages (align, insert, hold, turn, push), `level_cmd_01` and
`level_cmd_deg` (the commanded wrist level, the policy's 7th action), and all six HSA axes. Rollout per-trial (10 Hz,
from the bags): `t_s, depth_along_key_mm, spin_about_key_deg, cmd_spin_about_key_deg, force_N, fx..tz, wrist_cmd_deg
(applier output), wrist_ext_deg (measured mean of six axes), wrist_iq_max_A, policy_level_01 (raw level slot),
applied_level_01, plate_dx/dy/dz_mm, plate_rot_deg, inference_latency_s, n_chunks_so_far`, then the same per-axis
`hsa_*_i` wrist-state columns as the FER rollouts (14 fields x 6 axes). `ledger.csv` is the
hand-marked outcome per trial (`bag_matched` = the bag matched by start time; the original `bag` column is off by one
on three rows); `wrist_switches.jsonl` logs every level switch; `unmarked_bags/` are bags with no ledger row (aborted
starts), not trials; `eval_summary.csv` one row per eval; `start_pose_per_trial.csv` the TCP pose at the start of every
bag against the taught home (home repeatability). `wrist_stiffness/plate_deflection_vs_force.csv`: contact frames of
the demos, plate displacement from the rest pose at the same level.

## sim (robosuite KeyDoor)

| folder | what |
|---|---|
| `expert_schedule_study/` | scripted expert, 7 stiffness schedules x aiming errors, nominal and hard lock (15 per cell); `summary.md` |
| `policy_conditions/<run>/episodes.csv` | diffusion policies v1/v2/v3 with the level learned, frozen soft or frozen home, size studies; 30 episodes per run; `ALL_runs.csv` is the merge with run and condition columns |
| `coupling_study/` | coupled HSA wrist vs decoupled stiffness vs number of demos |
| `arm_impedance_study/` | arm-only impedance sweeps (k_t, k_r, clip, ceiling); `summary.md` |
| `wrist_z_sweep/`, `wrist_schedule_study/` | fixed wrist level sweep; wrist schedule and mechanism study; `summary.md` each |
| `press_sweep/` | induced wrench distribution vs wrist command (hover and seated), lock 1.5 |
| `residual_rl/` | SAC residual on the stiffness channel: training episodes and evals (actor, zero, random, structured noise) |
| `heads/` | stiffness-head MLP variants (proprio, image, vision; coupled vs decoupled by demo count) |

`hardware/FER/README_bundle_2026-12-01.md` is the README of the earlier bundle these FER and sim tables came from; it
maps the earlier figures to files and lists the raw stores (zarr, bags) with their paths and sizes.

## training

`<run>_epochs.csv` (train and validation loss per epoch) and `<run>_steps.csv` (training loss and lr per step) for
`fr3_wrist_v2_sched_force` (= v2f, 120 epochs), `fr3_wrist_stiff_force` (120), `fr3_wrist_v2_sched_force_scene` (69),
`fr3_wrist_v2_sched_wrist_plate` (= wplate, 48). Same runs on wandb, project hsa-umi.

## scripts

| script | makes |
|---|---|
| `build_figure_data.py` | FR3 demos, rollouts, wrist stiffness, sim copies, training curves (needs the ROS workspaces for the bags) |
| `fer_per_trial.py` | FER demo and rollout per-trial CSVs from the replay buffers and bags |
| `start_pose_per_trial.py` | FR3 `rollouts/start_pose_per_trial.csv` from the bags' TF |
| `extract_forces.py`, `bag_timeseries.py` | the earlier bundle's builders (`episode_forces_FER_and_FR3.csv`, bag force traces) |
| `make_figures.py` | exploratory figures F01-F10 into `figures/` with `figures/manifest.csv` |
| `make_paper_figures.py` | abstract figures P1-P12 (cool palette, matched n) into `paper/` and `tables/`, with `paper/manifest.csv` |
| `make_doc.py [paper]` | a .docx of a figure set with, under each figure, the function, file, sampling and data paths |

Run from `data/figure_data/`: `python3 scripts/make_paper_figures.py`. Raw stores (zarr, bags, videos) stay under
`HSA-UMI/data/key_in_hole/` and on lamb; nothing here needs them except the builders.
