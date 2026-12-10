# Running the arm: demos and rollouts

Same shape as `WORKSPACE_SETUP.md` (install) and `TRAINING.md` (training): the commands and keys first, the
explanations under Details, failures under Troubleshooting. **laptop** = the operator PC, **NUC** = the arm box
(`ssh jailfranka`), **gpu** = the policy server (`ssh gpu`).

## Quick reference

### Every session (laptop)

```bash
cd ~/hsa-ws/HSA-UMI && export HSA_ROBOT=fr3 && source setup_franka_env.sh && source ros2_ws/install/setup.bash   # any terminal that talks to the arm
ssh jailfranka 'nmcli radio wifi off; pkill firefox; nmcli radio wifi'        # before bringup: Wi-Fi off, no browser on the NUC
# Desk (browser on the laptop, https://10.0.0.19): joints unlocked, FCI active, errors acknowledged, key out of the lock
```

### 1. Station: the arm (always first)

```bash
cd ~/hsa-ws/HSA-UMI && HSA_ROBOT=fr3 ./station_session.sh                 # deploy nuc/ + controller to the NUC, open tmux 'station'
cd ~/hsa-ws/HSA-UMI && HSA_ROBOT=fr3 SKIP_DEPLOY=1 ./station_session.sh   # restart / re-attach without deploying
cd ~/hsa-ws/HSA-UMI && HSA_ROBOT=fr3 HSA_TOOL=rigid HOME_POSE=key_in_hole_rigid ./station_session.sh   # rigid key mount instead of the wrist
cd ~/hsa-ws/HSA-UMI && ./station_session.sh --kill                        # close it
# tmux 'station', every pane is ssh jailfranka:
#   bringup    left          runs   franka_bringup, payload, controllers; moves nothing; wait for "no abort"
#   inference  top right     Enter  move_group, home service, impedance controller; prints "home called"
#   check      bottom right  Enter  ros2 control list_controllers: the impedance controller must be active
```

```bash
tools/home.sh where     # the taught home and how far the arm is from it (moves nothing)
tools/home.sh set       # record the current pose as the home (moves nothing; parks the teleop first)
tools/home.sh go        # MOVES THE ARM to the home
tools/home.sh release   # let the SpaceMouse drive again
```

### 2. Record demos

```bash
cd ~/hsa-ws/HSA-UMI && HSA_ROBOT=fr3 ./record_session.sh data/key_in_hole/fr3_wrist_ee_cam/v2 wrist_extended            # scheduled-level set
cd ~/hsa-ws/HSA-UMI && HSA_ROBOT=fr3 ./record_session.sh data/key_in_hole/fr3_wrist_ee_cam/stiff wrist_extended          # wrist held at 0 deg
cd ~/hsa-ws/HSA-UMI && HSA_ROBOT=fr3 SCENE=1 ./record_session.sh data/key_in_hole/fr3_wrist_ee_cam/extended wrist_extended   # held at 270 deg, with the scene camera
cd ~/hsa-ws/HSA-UMI && HSA_ROBOT=fr3 WRIST=0 ./record_session.sh data/key_in_hole/fr3_rigid_ee_cam/v1 rigid               # rigid mount, no wrist
cd ~/hsa-ws/HSA-UMI && HSA_ROBOT=fr3 EXPOSURE=60 WHITE_BALANCE=2800 SATURATION=90 BLUE_GAIN=1.1 ./record_session.sh data/key_in_hole/fr3_wrist_ee_cam/<new set> wrist_extended   # a NEW set: set the camera once; later sessions copy it
cd ~/hsa-ws/HSA-UMI && ./record_session.sh --kill                                                                       # close it
# tmux 'record':
#   wrist    | wrist stack   left          Enter  can0 up (sudo) + wrist launch: ODrives, state publisher, baseplate camera + tags; must show 6/6
#            | joint gui     top right     Enter  Enable -> plate flat: Set Zero Here -> Extend Fully; banner green
#            | wrist topics  bottom right  Enter  ros2 topic hz on wrist state, plate pose, baseplate camera
#   record   | camera        left          runs   tip camera with the folder's exposure / white balance
#            | recorder      top right     Enter  demo_recorder -> replay_buffer.zarr (+ wrench, wrist, plate streams)
#            | session bag   bottom right  Enter  record_rollout.sh -> bags/session_NN (optional)
#   operate  | teleop        left          Enter  SpaceMouse drives the arm; keys below
#            | collect_ui    top right     runs   the operator window; keys below
#            | shell         bottom right  Enter  free sourced shell
#   home     | home          left          Enter  MOVES THE ARM to the taught home; Up+Enter after every demo
#            | saved demos   top right     runs   count of episodes/
#   post     | tap test      left          Enter  check_sync.py: force spike vs camera frame
#            | end of session top right    Enter  ledger.csv, figures/, training .zarr.zip (after --kill)
# per demo: home (Up+Enter) -> c in teleop or collect_ui (episode starts, stage 1) -> drive; 2 3 4 5 as the stages pass -> s (success) or f (failure) -> home
```

```bash
ros2 run hsa_ros2 export_dataset data/key_in_hole/fr3_wrist_ee_cam/v2 --episodes                                                     # per-demo table
ros2 run hsa_ros2 export_dataset data/key_in_hole/fr3_wrist_ee_cam/v2 --csv data/key_in_hole/fr3_wrist_ee_cam/v2/ledger.csv          # ledger
ros2 run hsa_ros2 export_dataset data/key_in_hole/fr3_wrist_ee_cam/v2 --zip -o data/key_in_hole/fr3_wrist_ee_cam/v2/fr3_wrist_v2.zarr.zip   # training export, successes only -> TRAINING.md
```

### 3. Roll out a policy

```bash
~/hsa-ws/HSA-UMI/tools/gpu_tunnel.sh                                                        # its own terminal, keep running: localhost:8002-8004 -> gpu
PORTS="8002 8005" ~/hsa-ws/HSA-UMI/tools/gpu_tunnel.sh                                      # other ports
cd ~/hsa-ws/HSA-UMI && HSA_ROBOT=fr3 ARDUCAM=none INFERENCE_PORT=8002 ./rollout_session.sh v2f_ep025 data/key_in_hole/fr3_wrist_ee_cam/v2        # scheduled-level policy
cd ~/hsa-ws/HSA-UMI && HSA_ROBOT=fr3 ARDUCAM=none INFERENCE_PORT=8003 ./rollout_session.sh stiff_f_ep015 data/key_in_hole/fr3_wrist_ee_cam/stiff  # stiff policy
cd ~/hsa-ws/HSA-UMI && HSA_ROBOT=fr3 ARDUCAM=none INFERENCE_PORT=8005 SCENE=1 ./rollout_session.sh extf_ep020 data/key_in_hole/fr3_wrist_ee_cam/extended   # soft policy, scene camera
cd ~/hsa-ws/HSA-UMI && HSA_ROBOT=fr3 ARDUCAM=plate INFERENCE_PORT=8004 ./rollout_session.sh wplate_ep020 data/key_in_hole/fr3_wrist_ee_cam/v2     # wrist-aware policy
cd ~/hsa-ws/HSA-UMI && HSA_ROBOT=fr3 ARDUCAM=none INFERENCE_PORT=8002 APPLY=0 CONDITION=level_frozen_soft ./rollout_session.sh v2f_ep025_frozen270 data/key_in_hole/fr3_wrist_ee_cam/v2   # wrist frozen at the GUI level
cd ~/hsa-ws/HSA-UMI && ./rollout_session.sh --kill                                                                                  # close it
# tmux 'rollout':
#   wrist      | wrist stack, joint gui, wrist topics   as in record     Enter  6/6 axes; GUI: Enable, Set Zero Here, the start level, Publishing OFF
#              | wrist level applier   under topics     runs (APPLY=1)   applies the policy's level; logs wrist_switches.jsonl
#   trial      | policy client  left          Enter  one trial per Enter; ^C ends it (parks / releases the teleop itself)
#              | trial bag      top right     Enter  record_rollout.sh -> eval/<ckpt>/bags/r_NN; Up+Enter before each trial
#              | home           bottom right  Enter  MOVES THE ARM to the home; Up+Enter between trials
#   ledger     | ledger         left          runs   keys below; writes eval/<ckpt>/ledger.csv
#              | wrench 100 Hz  top right     runs   1 kHz Franka wrench -> /hsa/wrench_100hz; leave it
#   post       | plot newest bag / outcomes / shell   Enter  plot_rollout.py on r_NN; plot_outcomes.py on the ledger
#   reposition | tip camera     left          runs   the camera the client reads
#              | viewer         top right     runs   collect_ui as a viewer: tip camera + force
#              | teleop         bottom right  Enter  SpaceMouse, parked; r to drive, ONLY while the client is stopped
# per trial: home (Enter) -> bag (Up+Enter) -> client (Enter) -> watch -> s or f + code in the ledger -> ^C client -> ^C bag -> wrist down from 270 (key 6)
```

### 4. After a session (laptop)

```bash
cd ~/hsa-ws/HSA-UMI && python3 data/figure_data/scripts/build_figure_data.py rollouts              # new rollouts -> per-trial CSVs + eval_summary.csv
cd ~/hsa-ws/HSA-UMI && python3 data/figure_data/scripts/repair_ledger_times.py <eval dir> --apply   # re-derive a ledger's trial times from the bags
python3 data/figure_data/scripts/make_rollout_video.py trial <eval dir>/bags/r_05 --out out.mp4 --label "..." --color '#7FB3E6' --max-s 20   # clip + animated wrench trace (sourced shell)
```

## Keys

### Teleop pane (`spacemouse_teleop`, needs the pane focused)

| key | does |
|---|---|
| `c` | start an episode (recorder `start_episode`), stage back to 1 (align) |
| `1` … `5` | set the stage: align, insert, hold, turn, push |
| Space | next stage |
| `s` | save the episode as a success |
| `f` | save the episode as a failure |
| Backspace | drop the episode (not saved) |
| `n` | skip to the next plan row |
| `6` `7` `8` `9` | wrist level: 6 = 60°, 7 = 120°, 8 = 180° (home), 9 = 270° (soft); 0° (contracted) via the stiff button from level 6 |
| `x` | toggle the wrist between the stiff and soft setpoints (no level) |
| `p` | print the target and measured TCP pose |
| `r` | re-seed the target from the measured pose; in a rollout's parked teleop: release and drive |
| `q` | quit |

### SpaceMouse (`teleop.yaml`, `operator_facing: -x`: you face the robot's base, lock on your left)

| input | does |
|---|---|
| push / pull / lift | TCP moves the way the hand goes (x, y, z) |
| knob twist | spins the key about its own axis (`rotation_style: tool_twist`) |
| tilt left / right | swings the key about world z, to follow the door |
| left button tap | one level stiffer |
| right button tap | one level softer |
| both buttons | home level (180°) |
| left button held | rotation mode about the base axes, translation locked |

### collect_ui window (click it first)

| key | does |
|---|---|
| `c` | start an episode |
| `1` … `5` | set the stage |
| Space | next stage |
| `s` | save as success |
| `f` | save as failure |
| Backspace twice within 2 s | drop the episode |
| `q` / Esc | close the view |

### Rollout ledger pane

| key | does |
|---|---|
| `s` | success; then depth, HSA hours and a note are asked (Enter leaves each empty) |
| `f` | failure; then a code: `miss` (never seated), `jam` (seated, could not turn), `timeout`, or your own |
| `p` | placement for the trials that follow: `id dx_mm dy_mm dtheta_deg` |
| `c` | clear the clock after an aborted trial (the next chunk starts a fresh one) |
| `u` | undo the last row |
| `q` | quit |

The clock runs from the first action chunk to the `s`/`f` key; pauses over 3 s are summed into `stall_s`, a pause over
10 s is a new trial.

### Joint GUI (wrist window)

Enable → with the plate flat: Set Zero Here → (Set Platform Zero if the mount changed) → Extend Fully or the start
level. Banner must be green (plate mounted the expected way round). For rollouts with `APPLY=1`: Publishing OFF, or
the GUI fights the applier.

## Details

### `station_session.sh`

Deploys `nuc/` and the controller to the arm box, then opens tmux `station` with ssh panes there.

| flag | default | what it does |
|---|---|---|
| `HSA_ROBOT` | `fer` | `fr3` = the FR3 on the NUhaptics NUC over the USB link (ssh `jailfranka`); `fer` = the fall FER station (ssh `station`) |
| `HSA_TOOL` | `wrist` | payload on the flange: `wrist` (HSA wrist + key + EE camera, 1.43 kg), `rigid` (rigid key mount) |
| `HOME_POSE` | `key_in_hole_<tool>` | which taught home file on the NUC; keep one name per tool |
| `SKIP_DEPLOY` | `0` | `1` = re-attach / restart without rsync and rebuild on the arm box |
| `ROBOT_IP` | per robot | override the arm's IP (FR3: 10.0.0.19 side of the NUC) |
| `STATION_SSH_HOST` | `jailfranka` / `station` | the ssh alias of the arm box |
| `STATION_REPO` | `~/HSA-UMI` | where the repo lives on the arm box |
| `--kill` | | ^C every pane and close the session |

### `record_session.sh <dataset dir> <condition>`

| flag / argument | default | what it does |
|---|---|---|
| arg 1 | `data/key_in_hole/[fr3_]wrist_ee_cam/v1` | the dataset folder; created on the first demo, appended to afterwards |
| arg 2 | `wrist_extended` (`rigid` with `WRIST=0`) | the condition label written into every sidecar |
| `HSA_ROBOT` | `fer` | `fr3` (frames `fr3_hsa`, the NUC's DDS); must match the station |
| `WRIST` | `1` | `0` = no wrist window and no wrist streams (rigid mount) |
| `SCENE` | `0` | `1` = also record the scene RealSense as `camera2_rgb`; a folder started with it must be continued with it |
| `CAMERA` | `ee_cam` | `realsense` = the scene RealSense is camera0 (the fall sets) |
| `EXPOSURE` `WHITE_BALANCE` `SATURATION` `BLUE_GAIN` | the folder's earlier demos, else 100 / 4600 / 90 / 1.0 | EE camera settings (exposure in 100 us units, kelvin, 0-128, gain); only override on a brand-new folder |
| `UI_SCALE` | `2.0` | collect_ui window size (× the camera frame) |
| `VIEW_ROTATE` | `90` for ee_cam | collect_ui view rotation, 0 / 90 / -90 / 180 |
| `FACING` | `key` | SpaceMouse mapping: `key` = push drives down the key; `-x` = the old fixed mapping |
| `WRIST_CAM` | the baseplate Arducam's by-id path | which device the plate camera opens |
| `--kill` | | close the session |

Keys above. The recorder stops a demo at `max_episode_s` as a failure (`stopped_by: timeout`).

**A new set:** pick the folder by the naming rules below, run the line with the new path; the first saved demo
creates it. Set the camera once (`EXPOSURE=60 WHITE_BALANCE=2800 SATURATION=90 BLUE_GAIN=1.1`, the December values)
because every later session and every rollout copies the first sidecar's settings.
**Continuing a set after stopping:** the identical line (same folder, condition and `SCENE`). Episode numbering
continues from the store, the camera settings come from the folder, the bag pane opens the next `session_NN`. Check
the count in the home window against `ls episodes | wc -l` before the first new demo.

### `rollout_session.sh <checkpoint label> <dataset dir>`

| flag / argument | default | what it does |
|---|---|---|
| arg 1 | required | the checkpoint label: names `<dataset>/eval/<label>/` and the ledger's checkpoint column |
| arg 2 | `data/key_in_hole/[fr3_]wrist_ee_cam/v1` | the demo set the checkpoint was trained on: camera settings, condition and start pose come from it |
| `HSA_ROBOT` | `fer` | `fr3`; must match the station |
| `INFERENCE_PORT` | `8002` | the checkpoint's server port, reached as localhost through `tools/gpu_tunnel.sh` |
| `INFERENCE_URL` | `http://localhost:$INFERENCE_PORT/predict_cartesian/` | override the whole server URL (a server on the LAN) |
| `HSA_GPU_HOST` | `gpu` (env file) | the ssh alias named in the "server not answering" hint |
| `ARDUCAM` | `1` | what the client sends: `1` wrist state + plate + baseplate image, `0` wrist state only, `plate` wrist state + plate pose, `none` tip camera + force only (the `_f` checkpoints) |
| `WRIST` | `1` | `0` = no wrist window, no wrist channels (rigid-mount checkpoints) |
| `APPLY` | `1` | `1` = the policy's wrist level is applied by the applier; `0` = hold the level set in the GUI (then set `CONDITION`) |
| `CONDITION` | from the folder | ledger condition: `v2` → `learned_level`, `stiff` → `wrist_stiff_0deg`, `extended` → `wrist_soft_270deg`; override for a frozen-level run (`level_frozen_soft`) |
| `TELEOP` | `1` | the reposition window with the parked SpaceMouse; `0` = the client owns the camera |
| `SCENE` | `0` | `1` for checkpoints trained with the scene camera (the `extended` set) |
| `CAMERA` `EXPOSURE` `WHITE_BALANCE` `SATURATION` `BLUE_GAIN` `UI_SCALE` `VIEW_ROTATE` `FACING` `WRIST_CAM` | as in record_session | same meanings; camera settings default to the demo folder's sidecar |
| `EXECUTE_MOTION` | `true` | `false` pre-types the client with motion off (the arm box has its own execute flag too) |
| `MAX_IMAGE_AGE_S` | `0.1` | the client refuses an observation with an older image |
| `WRENCH_SRC` / `WRENCH_TOPIC` | the Franka broadcaster → `/hsa/wrench_100hz` | the 1 kHz → 100 Hz throttle the client and bags use |
| `--kill` | | close the session |

Only the label, the folder, the port and `ARDUCAM`/`SCENE` change between policies; the banner says where the
camera settings came from, the ledger condition, and whether the server answered `/health`. Between trials bring
the wrist down from 270° (key 6, or the applier's idle release): holding full extension heats the FETs to 65-70 °C
in 40 min.

**A new run:** a label that names the checkpoint (`TRAINING.md` "Naming"); the eval folder is created on the first
trial. **Continuing a run after stopping:** the identical line. The ledger appends rows, the bag pane picks the next
`r_NN`, and `session_settings.txt` gets the new launch's settings. Use a suffix (`v2f_ep025_b`) when the run should
be analysed separately. **`NOT STARTING … from the demos' start`:** the arm is not at the home the demos used (home
it, or the station was launched with another `HOME_POSE`). Never re-teach the home to make a rollout start.

### Naming and where everything lives

Every demo set is one folder under `data/key_in_hole/`, and every rollout of a checkpoint is one folder inside the
demo set it was trained on. `data/` is git-ignored (except `data/figure_data`), so these folders exist only on the
operator PC that recorded them and wherever they were rsynced.

```
data/key_in_hole/<robot>_<tool>_<camera>/<set>/        the demo set
    episodes/episode_NNNN.json      one sidecar per demo: outcome, stopped_by, condition, stages, camera settings
    replay_buffer.zarr/             the demos themselves (what training exports from); episode numbering continues on resume
    bags/session_NN/                one ROS bag per recording session (the 1 kHz wrench, TF, teleop targets); optional
    ledger.csv, figures/            written by the post pane at the end of a session
    <set name>.zarr.zip             the training export (successes only): export_dataset --zip
    eval/<checkpoint label>/        one rollout run of one checkpoint
        ledger.csv                  one row per trial (outcome, code, time_s, stall_s, placement, bag)
        bags/r_NN/                  one bag per trial
        session_settings.txt        every launch's flags, appended (camera settings, condition, port, server state)
        figures/                    plot_rollout / plot_outcomes output
```

**Demo set folder, `<robot>_<tool>_<camera>/<set>`:**
- `<robot>`: `fr3_` for the FR3 on the NUhaptics NUC, nothing for the FER (the fall sets: `rigid/`, `wrist/`).
- `<tool>`: `wrist` (the HSA wrist), `rigid` (the rigid key mount), `passive` (the old passive wrist).
- `<camera>`: `_ee_cam` for the Arducam at the key tip (everything since 2026-11-11); nothing for the RealSense sets.
- `<set>`: what the wrist did. `v1`, `v2` = scheduled level (the operator stepped the wrist, the policy learns the
  level); `stiff` = held at 0 deg; `extended` = held at 270 deg. A new set with a new wrist behaviour gets a new,
  descriptive folder (`soft_insert_v3`, `level_schedule_b`), never a folder that already has demos of another kind:
  the recorder refuses a mixed camera set (`SCENE`) and training treats one folder as one distribution.
- The **condition label** (2nd argument of `record_session.sh`) is stored in every sidecar and the ledger; it is the
  per-episode tag, the folder is the dataset. Used: `rigid`, `wrist_extended`, `passive_wrist`. Keep one label per
  folder unless a change inside the set must be tagged (the cheat sheet's `rigid_key2` after a key swap).

**Checkpoint label (1st argument of `rollout_session.sh`), `<data>_<variant>_ep<NNN>[_<suffix>]`:** the demo set it
was trained on, the input variant, the epoch; a suffix for a repeat of the same checkpoint. Used:
`v2f_ep025` (v2 demos, force variant, epoch 25), `v2f_ep025_b` (its repeat on a second day), `stiff_f_ep015`,
`extf_ep020` (extended demos, force), `wplate_ep020` (v2 demos, wrist-state + plate inputs). The label is the eval
folder's name and the ledger's `checkpoint` column, so make it say which checkpoint it is without the server.

**Existing sets on handell (2026-12-07):** FR3: `fr3_wrist_ee_cam/v2` (116 demos, scheduled), `stiff` (80),
`extended` (80, `SCENE=1`), `v1` (1, abandoned); `fr3_rigid_ee_cam/v1` (empty). FER (fall): `rigid/v1` (81),
`rigid/v2` (113), `wrist/v1` (102), `wrist_ee_cam/v1`, `passive/v1`. Evals: `fr3_wrist_ee_cam/v2/eval/{v2f_ep025,
v2f_ep025_b, wplate_ep020}`, `stiff/eval/stiff_f_ep015`, `extended/eval/extf_ep020`.

**Home poses** live on the NUC as `~/.ros/hsa_home_<HOME_POSE>.yaml`, one per tool (`key_in_hole_wrist`,
`key_in_hole_rigid`). Every demo set and every rollout of it must use the same taught home: the policy client
refuses to start more than 5 mm / 2 deg from the home latched by the station. Re-teach only when the fixture moved,
and then note the date in the set's folder (`echo "home re-taught 2026-12-02 14:13" >> <set>/NOTES.txt`).

### The tmux windows, pane by pane

Every window has the same layout: one pane on the left, two stacked on the right (left | top right | bottom right).
Each pane's title is on its top border. **Runs** means the pane starts by itself; **Enter** means the command is
typed into the pane and waits for you to read it and press Enter. Mouse is on: click a pane to focus it, scroll with
the wheel, drag a border to resize. Switch windows with `Ctrl-b n` / `Ctrl-b p` or `Ctrl-b <number>`. Every operator PC
pane has `setup_franka_env.sh` sourced already.

#### `station` (from `station_session.sh`)

One window, every pane an `ssh -t` to the arm box (`jailfranka` for the FR3, `station` for the FER) with
`nuc/station_env.sh` sourced. A laptop sleep kills these panes and bringup with them.

| pane | position | starts | what it does |
|---|---|---|---|
| **bringup** | left | runs | `bringup.launch.py`: franka_bringup, the end-effector frame check, the payload push (`SetLoad`), the arm controller, the static TCP frames. Moves nothing. Logged to `~/.local/state/hsa/<robot>_bringup_<date>.log` on the arm box. Wait for the controllers to come up with no abort before going on. |
| **inference** | top right | Enter | `inference.launch.py ... home_pose:=<HOME_POSE> execute_arm:=true`: the home service and the streaming impedance controller. Prints "home called" when a home request lands. |
| **check** | bottom right | Enter | `ros2 control list_controllers`: the impedance controller should be `active` once the inference pane is up. |

#### `record` (from `record_session.sh`)

| window | pane | position | starts | what it does |
|---|---|---|---|---|
| **wrist** (not with `WRIST=0`) | wrist stack | left | Enter | Brings up `can0` (asks for sudo) and launches `wrist_control`: the ODrive CAN bridges, the wrist controller, the wrist state publisher, the baseplate camera with AprilTags and the plate pose. |
| | joint gui | top right | Enter | `joint_commander_gui`: the wrist's joint sliders, mount banner and publishing switch. |
| | wrist topics | bottom right | Enter | `ros2 topic hz` on the wrist state, the plate pose and the baseplate camera: all three should be ticking before you record. |
| **record** | camera | left | runs | The tip camera (`camera0`) with the folder's exposure / white balance / saturation / gain. With `SCENE=1`, a **scene camera** pane under it runs the RealSense too. |
| | recorder | top right | Enter | `demo_recorder`: writes each demo into the folder's `replay_buffer.zarr`, with the wrench, wrist, plate and baseplate camera streams turned on to match `WRIST`. |
| | session bag | bottom right | Enter | `record_rollout.sh` into the next free `bags/session_NN`. After a `^C`, Up+Enter opens the next number. |
| **operate** | teleop | left | Enter | First prints any leftover `spacemouse_teleop` (two teleops fight over the arm), then the teleop command is pre-typed: the SpaceMouse drives the arm, and keys 7/8/9 step the wrist. |
| | collect_ui | top right | runs | The operator's window: rotated tip camera, stage, force, plate numbers. The keys for stages, save, fail and discard go here. |
| | shell | bottom right | Enter | A free sourced shell. |
| **home** | home | left | Enter | Parks the teleop, calls `/polyumi/home` (MOVES THE ARM to the taught home), then releases the teleop. Up+Enter after every demo. |
| | saved demos | top right | runs | Counts `episodes/` every 2 s. Check it against `ls episodes \| wc -l` before the first new demo. |
| | shell | bottom right | Enter | A free sourced shell. |
| **post** | tap test | left | Enter | `check_sync.py` on episode 0: record a short demo, tap the tool where the camera sees it, and check that the force spike lines up with the frame. |
| | end of session | top right | Enter | Writes `ledger.csv`, draws the dataset figures into `figures/`, and exports the training `.zarr.zip` (successes only). Run it after `--kill`. |
| | shell | bottom right | Enter | `export_dataset <folder> --episodes`: the per-demo table. |

#### `rollout` (from `rollout_session.sh`)

| window | pane | position | starts | what it does |
|---|---|---|---|---|
| **wrist** (not with `WRIST=0`) | wrist stack, joint gui, wrist topics | as in `record` | Enter | As in `record`. With `ARDUCAM=0` the baseplate camera is off and the topic check watches only the wrist state. |
| | wrist level applier | under wrist topics | runs (only with `APPLY=1`) | Applies the policy's stiffness output to the wrist and logs every switch to `<eval>/wrist_switches.jsonl`. With `APPLY=0` the wrist holds whatever the joint GUI set. |
| **trial** | policy client | left | Enter | `inference.launch.xml` with the server URL, camera settings and what to send (`ARDUCAM`). With `TELEOP=1` it parks the teleop while it runs and releases it on `^C`. Enter starts a trial; `^C` ends it. |
| | trial bag | top right | Enter | `record_rollout.sh` into the next free `<eval>/bags/r_NN`. Up+Enter before each trial. |
| | home | bottom right | Enter | Calls `/polyumi/home` (MOVES THE ARM). Up+Enter between trials. With `SCENE=1`, a **scene camera** pane under it runs the RealSense. |
| **ledger** | ledger | left | runs | `rollout_ledger`: type `s` or `f` (plus a code) to record the outcome; `p` placement, `c` clear, `u` undo, `q` quit. Writes `<eval>/ledger.csv`. |
| | wrench 100 Hz | top right | runs | Throttles the 1 kHz Franka wrench to `/hsa/wrench_100hz` for the client and the bags. Leave it running. |
| | shell | bottom right | Enter | A free sourced shell. |
| **post** | plot newest bag | left | Enter | `plot_rollout.py` on the newest `r_NN`: chunks vs executed, latency, tracking and force. |
| | outcomes | top right | Enter | `plot_outcomes.py` on the ledger into `<eval>/figures`. |
| | shell | bottom right | Enter | `cat <eval>/ledger.csv`. |
| **reposition** (not with `TELEOP=0`) | tip camera | left | runs | The tip camera. With this window the client does not open the camera itself. |
| | viewer (tip cam + force) | top right | runs | `collect_ui` as a viewer: the tip camera and force the whole time. |
| | teleop | bottom right | Enter | SpaceMouse teleop, started held. Use it ONLY while the client is stopped, to move the arm or wrist between trials. |

## Troubleshooting

| symptom | cause | fix |
|---|---|---|
| bringup dies at once with `motion aborted by reflex` | NUC Wi-Fi roaming / Firefox on the NUC; an unacknowledged Desk error; contact at activation | the ssh line above; Desk; key out of the lock |
| `No route to host` at deploy | two NM profiles with 10.0.0.1, one on a dead port | `nmcli con down <the dead one>` |
| teleop runs and seeds from TF, the arm does not move; teleop warns `arm is N m from the target: reseeding`; the NUC bringup pane says `Whole chunk of N waypoints was already in the past; arm is holding` | the NUC's clock is ahead of the laptop's, so every chunk is already expired when it lands: this laptop does not serve time to the NUC (no chrony, or no `allow`), or the operator PC was just swapped | "Clock sync" in One-time setup; then `ssh jailfranka 'sudo chronyc makestep'` and restart the teleop. Check: `ssh jailfranka chronyc sources` → `^* 10.0.0.1`; `date +%s.%N; ssh jailfranka date +%s.%N` agree to a few ms |
| TF `extrapolation into the past` / `into the future` | the same clock disagreement | the same fix |
| a service call sits after the "type hash" warnings | shell not sourced, or the first call after a restart | source; wait, watch the inference pane |
| policy client logs `NOT STARTING … from the demos' start` | the arm was not homed, or a different home name was launched | home; same `HOME_POSE=` |
| client never moves, `POST … timed out` | tunnel down, or the GPU server busy (inference > 1 s) | restart `tools/gpu_tunnel.sh`; `post_timeout_s` in inference.yaml |
| yellow tip-camera image | wrong exposure / white balance | the session takes them from the demos now; `EXPOSURE= WHITE_BALANCE=` to override |
| `plate NO TAGS`, baseplate camera silent | USB re-enumeration moved /dev/videoN | relaunch the wrist stack |
| wrist stack `0/6` axes, `candump can0` silent | CAN dongle wedged (USB), or ODrive power / cable | replug the dongle on a direct port, `ip link set can0 down/up`; then the 12 V supply, the cable, the terminator |
| `EXPOSURE: unbound variable` or `display_scale` type error | an old checkout of the session scripts | `git pull` on main |
