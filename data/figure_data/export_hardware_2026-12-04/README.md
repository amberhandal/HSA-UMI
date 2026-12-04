# Hardware results for figures (exported 2026-12-04)

Every number here is computed from the raw recordings by `HSA-UMI/data/figure_data/scripts/export_for_figures.py`
(FR3: from the rosbags; FER: from the per-trial CSVs cut from the replay buffers and bags). Paths are relative to the
HSA-UMI repo on handell (branch amber-main); the bags and replay buffers themselves are not in git.

## FR3 door evals (policy rollouts, Franka Research 3 + HSA wrist, key-in-door: insert, turn, push open)

`fr3_door_evals_summary.csv`: one row per eval: n, successes, success rate, failure codes, completion time of the
successes (mean, median, std), and the peak force / torque per trial summarized (median and max over trials).
`fr3_door_evals_per_trial.csv`: one row per trial: outcome, failure code (miss = stalled on the lock face, jam = seated
but did not turn, timeout), completion time (first action chunk to the s/f key), stall time, and the per-trial peaks:
`peak_force_L2_N` = max over the trial of sqrt(fx²+fy²+fz²), `peak_force_L1_N` = max of |fx|+|fy|+|fz|, the same for
torque, plus the peak of each component. Wrench = the Franka's external wrench estimate in the base frame
(/hsa/wrench_100hz, 100 Hz), each component zeroed on its median over the 2 s before the first action chunk.

| eval (csv name) | what | ledger + bags | n | success | completion (mean, successes) | peak |F| median / max |
|---|---|---|---|---|---|---|
| FR3_scheduled_policy_run1 | fr3_wrist_v2_sched_force ep 25, wrist level predicted by the policy, 2026-12-01 | data/key_in_hole/fr3_wrist_ee_cam/v2/eval/v2f_ep025 | 27 | 13 (48 %) | 38.5 s | 28 / 37 N |
| FR3_scheduled_policy_run2 | same checkpoint, 2026-12-04, from the repeatable (settled) home; the policy server was overloaded that night (2-6 s inferences, timeouts), see notes | v2/eval/v2f_ep025_b | 26 | 15 (58 %) | 45.6 s | 30 / 37 N |
| FR3_stiff_policy | fr3_wrist_stiff_force ep 15, trained on fixed-stiff demos, wrist at 0 deg, 2026-12-02 | stiff/eval/stiff_f_ep015 | 25 | 22 (88 %) | 25.8 s | 34 / 37 N |
| FR3_soft_policy | fr3_wrist_extended_force ep 20, trained on fixed-soft demos, wrist at 270 deg, 2026-12-03/04 | extended/eval/extf_ep020 | 26 | 24 (92 %) | 17.4 s | 27 / 31 N |
| FR3_wrist_aware_policy | scheduled demos + HSA currents/angles + plate inputs, ep 20, 2026-12-01/02 | v2/eval/wplate_ep020 | 11 | 1 (9 %) | 23.7 s | 27 / 34 N |

The three main conditions are scheduled (learned level), stiff and soft. The two scheduled runs are the same checkpoint
on different days: run1 before the home-repeatability fix (start poses scattered up to 19 mm), run2 after it but with a
saturated server. Every trial's bag has the full wrench at 100 Hz, the TCP pose (TF), the action chunks, the wrist state
(/hsa/wrist/state: six-axis extension, current, torque, temperatures) and the tip camera.

## FER no-wrist data (Franka Emika Robot, rigid key mount, key-in-door: insert, turn, open)

The October FER work is the same door task without a wrist: the key on a rigid mount at the flange, teleoperated demos
with three stages (insert, turn, open; 111 of the 113 v2 demos reach "open") and policy rollouts where success means
the door was opened (the ledger notes say so: "struggles with opening door", "key minorly bent on open stage" on
rollout 3). There is no FR3 rigid-mount set (that store was never recorded), so this is the no-wrist comparison.

`fer_no_wrist_per_episode.csv` / `fer_no_wrist_summary.csv`: per-episode peaks of the same wrench (base frame, each
component zeroed on the first 0.3 s) for
- FER_rigid_mount_demos_v2: 113 teleoperated demos (100 opened), 30 Hz, data/key_in_hole/rigid/v2 (replay buffer + sidecars; per-stage durations and peak forces in HSA-UMI data/figure_data/hardware/episode_forces_FER_and_FR3.csv: median peak 21 N inserting, 30 N turning, 34 N opening)
- FER_rigid_mount_demos_v1: 81 teleoperated demos, first lock arrangement, data/key_in_hole/rigid/v1
- FER_rigid_mount_policy_rollouts: 20 rollouts of the policy trained on the v2 demos (13 opened the door, 7 missed the keyhole), 100 Hz from the bags, data/key_in_hole/rigid/v2/eval/v2f_best; `time_s` in the ledger is first chunk to the key, i.e. to the door open on successes

Median peak |F|: demos 34-35 N, rollouts 37 N (max 47 N); torque medians 23-26 N m. Bent keys were not instrumented;
the only record is the ledger note on rollout 3. The FER soft-wrist counterpart on the same task (102 demos, 20
rollouts at 22-23 N) is in `HSA-UMI/data/figure_data/hardware/FER/` for a same-arm wrist vs no-wrist comparison.

## timeseries/

The per-trial time series behind the peaks, for traces or your own statistics:
`timeseries/FR3_*/trial_NN_r_MM_<outcome>.csv` at 10 Hz: `t_s`, TCP depth along the key and spin about it, |F|,
`fx fy fz tx ty tz`, wrist command / measured extension, policy level, plate displacement, and all 84 per-axis
wrist-state columns; `timeseries/FER/rollouts/rigid_v2f_best/` at 100 Hz (`fx..tz`, zeroed |F|) and
`timeseries/FER/demos/rigid_v2/` at 30 Hz (pose, stage, wrench). The 100 Hz FR3 wrench is only in the bags; ask if
the peaks are not enough.
