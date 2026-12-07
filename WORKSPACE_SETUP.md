# The HSA experiment workspace: set it up on another machine

Everything that ran the FR3 + HSA wrist demos and rollouts in Nov-Dec 2026 lives in four repositories, checked out side
by side under `~/hsa-ws`, each on its `amber-main` branch. Since 2026-12-07 `main` and `amber-main` are the same commit
in every repo (everything used for demos, rollouts and recordings is merged); `amber-main` stays the branch to run and
to branch from, `main` is what gets pushed and shared. The arm box (the NUhaptics NUC,
`jailfranka`) and the GPU server that serves and trains policies (`lamb` so far; any GPU machine with ssh and Docker,
section 2 below) are separate: the laptop deploys `nuc/` to the NUC at every station start, and the GPU server keeps
its own clone, the Docker image and the checkpoints.

| repo | what | upstream it forks |
|---|---|---|
| `HSA-UMI` | the ROS 2 client side: recorder, teleop, policy client, wrist applier, ledger, session scripts, `nuc/` for the arm box, figure data | PolyUMI (aravindramaswami2030) |
| `wrist_control` | the ODrive HSA wrist: CAN bridges, wrist controller, state publisher, telemetry, baseplate camera + AprilTags, the joint GUI | javtges/wrist_control |
| `robosuite_wrist` | the MuJoCo KeyDoor sim with the Stewart wrist, the expert, the arm-impedance and residual studies | javtges/robosuite_wrist |
| `HSA-UMI/external/polyumi_diffusion_policy` | the diffusion-policy fork with the `hsa_umi_*` task configs (submodule) | aravindramaswami2030 |
| `HSA-UMI/external/franka_streaming_impedance_controller` | the streaming Cartesian impedance controller, Kilted activation fix (submodule) | cwoodhayes |

`robosuite_wrist` merged javtges's November main on 2026-12-07 (pushed to his repo). `door_demos.py` is his version
(`--cameras` records images at demo time); the `--ee-camera`, `--hover`, `--home`, `--retry` and `--wrist-mode` options
the December sim demos were recorded with exist only in history (commit `5fa3c7e` and before). `validate_demos.py`
rebuilds the camera from either file format.

## Install

Ubuntu 24.04 with ROS 2 Kilted's apt source added (docs.ros.org, "Install Debs"). Then:

```bash
git clone https://github.com/amberhandal/HSA-UMI.git ~/hsa-ws/HSA-UMI
~/hsa-ws/HSA-UMI/tools/bootstrap_workspace.sh
```

The script installs the apt packages, uv, clones the other repos and the submodules, creates `config/env.<hostname>.sh`
from handell's, installs the ROS-python packages and the inference library, makes the two uv venvs (Python 3.14), builds
the wrist workspace (with the patched usb_cam overlay) and `ros2_ws`, installs the udev rules and the CPU governor. Rerun
it after a failure; every step is idempotent. `--no-apt` skips the sudo steps.

### Bootstrap issues met on a new laptop (2026-12-07)

| symptom | cause | fix |
|---|---|---|
| `fatal: remote branch amber-main not found` at the first clone | only `main` is on GitHub; it is the same commit | clone without `-b` (the guide and the script now default to `main`) |
| `unable to locate package librealsense2-utils` | not in Ubuntu's repos (handell got it from Intel's apt source); nothing here needs `realsense-viewer` | dropped from the apt list; `ros-kilted-realsense2-camera` brings its own librealsense. Rerun the script, apt installed nothing on the failed attempt |

### One-time, by hand

1. **ssh keys and config.** Two machines need key login from the laptop: the arm box (the NUC, `jailfranka`) and the
   GPU server that serves and trains policies (any machine with a GPU, Docker and ssh; the guide calls it `gpu`).
   One key per target keeps them revocable separately:
   ```bash
   ssh-keygen -t ed25519 -f ~/.ssh/id_ed25519_jailfranka -C "$(whoami)@$(hostname -s) jailfranka" -N ""
   ssh-keygen -t ed25519 -f ~/.ssh/id_ed25519_gpu       -C "$(whoami)@$(hostname -s) gpu"       -N ""
   ```
   Add to `~/.ssh/config` (create it with `chmod 600`); fill in the GPU server's host name and your user there:
   ```
   Host jailfranka        # the NUhaptics NUC, over the USB link
       HostName 10.0.0.2
       User nuhaptics
       IdentityFile ~/.ssh/id_ed25519_jailfranka
       IdentitiesOnly yes
       SetEnv HSA_ROBOT=fr3
   Host gpu               # the policy server / training machine
       HostName <gpu-server.example.edu>
       User <your user there>
       IdentityFile ~/.ssh/id_ed25519_gpu
       IdentitiesOnly yes
       ServerAliveInterval 15
   ```
   Install the public keys with the password login you already have (the NUC needs the USB link below up first):
   ```bash
   ssh-copy-id -i ~/.ssh/id_ed25519_jailfranka.pub jailfranka
   ssh-copy-id -i ~/.ssh/id_ed25519_gpu.pub gpu
   ```
   (`ssh-copy-id` is OpenSSH's; if the server only allows keys already, paste the `.pub` line into its
   `~/.ssh/authorized_keys` by another route.) Check both: `ssh jailfranka hostname` and `ssh gpu hostname` must
   answer without a password prompt. If the GPU server sits behind a VPN, connect it first. The NUC's
   `/etc/ssh/sshd_config` accepts `SetEnv HSA_ROBOT` already.

   Then tell the scripts the alias: in `config/env.<hostname>.sh` (the bootstrap copies it from handell's) set
   `HSA_GPU_HOST=gpu`. `tools/gpu_tunnel.sh` and `rollout_session.sh` read it; handell's file says
   `lamb.mech.northwestern.edu`. GitHub: `ssh-keygen -t ed25519 -f ~/.ssh/id_ed25519 -N ""`, add the `.pub` at
   https://github.com/settings/keys, and clone with `git@github.com:` URLs, or keep HTTPS and let git ask for a token.
2. **The NUC link.** A USB Ethernet adapter cabled to the NUC's own adapter. One NetworkManager profile, and only one
   (a second profile with the same address on a dead port routes the NUC traffic into nothing, which is the
   "No route to host" at deploy):
   ```bash
   nmcli con add type ethernet ifname <the adapter, e.g. enx00e04c433708> con-name fr3-link-usb ipv4.method manual ipv4.addresses 10.0.0.1/24
   ```
   `config/env.<host>.sh` finds the interface from the route to 10.0.0.2 and pins CycloneDDS to it. On the NUC,
   `~/.ros/cyclonedds_hsa_usb.xml` names its adapter (`nuc/config/cyclonedds_hsa_usb.xml` is a copy).
3. **USB.** CAN dongle (the Adafruit RP2040 CAN Feather, `gs_usb`), the EE Arducam OV9782, the baseplate Arducam OV9281,
   the RealSense D435i and the SpaceMouse, each on its own port where possible: a shared hub re-enumerated the cameras
   mid-session and wedged the CAN dongle. The dongle's firmware is `wrist_control/rp2040-can-mcp2515` (BOOT button,
   copy the .uf2 onto the RPI-RP2 drive).
4. **Optional: `~/ws/franka`** for Foxglove's URDF panel only: m-elwin's `franka_description`, `franka_ros2` and
   `libfranka` (branch `panda`) built with colcon; `setup_franka_env.sh` picks it up when it exists and runs without it.
5. **Data.** `data/` is git-ignored except `data/figure_data` (the CSV tables). The demos and rollout bags are on
   handell under `data/key_in_hole/` (about 220 GB for the FR3 sets) and on the external drive; copy the sets you need
   with rsync. A new recording session creates its folder itself.

## A session

Every terminal that talks to the arm sources the environment first (the tmux sessions below do it per pane):

```bash
cd ~/hsa-ws/HSA-UMI && export HSA_ROBOT=fr3 && source setup_franka_env.sh && source ros2_ws/install/setup.bash
```

**Before bringup, on the NUC** (both have bitten more than once): Wi-Fi off and no browser, or the 1 kHz loop stalls
and libfranka aborts with "motion aborted by reflex" at every start.
```bash
ssh jailfranka 'nmcli radio wifi off; pkill firefox; nmcli radio wifi'
```
Desk: FCI active, arm unlocked, any error acknowledged, key out of the lock.

### 1. Station (the arm)

```bash
cd ~/hsa-ws/HSA-UMI && HSA_ROBOT=fr3 ./station_session.sh          # deploys nuc/ + the controller to the NUC, then tmux 'station'
cd ~/hsa-ws/HSA-UMI && HSA_ROBOT=fr3 SKIP_DEPLOY=1 ./station_session.sh   # re-attach / restart without deploying
```
Window `station`: the **bringup** pane (Enter; moves nothing; wait for the controllers to come up with no abort), then
the **inference** pane (Enter: move_group, the home service, the impedance controller spawned inactive). `HOME_POSE=`
names the taught start pose on the NUC (default `key_in_hole_wrist` → `~/.ros/hsa_home_key_in_hole_wrist.yaml`
there); use the same name every time, mixing names is how the arm "went to the wrong home".

Home and teach, from any sourced terminal (the first call after a restart can take a minute to be found; later ones
answer in seconds; the inference pane prints "home called" when it lands):
```bash
ros2 topic pub -t 3 -r 5 -w 1 /hsa/teleop_hold std_msgs/msg/Bool "{data: true}" >/dev/null && ros2 service call /polyumi/set_home std_srvs/srv/Trigger "{}"   # record the current pose (moves nothing)
ros2 topic pub -t 3 -r 5 -w 1 /hsa/teleop_hold std_msgs/msg/Bool "{data: true}" >/dev/null && ros2 service call /polyumi/home std_srvs/srv/Trigger "{}"       # go there (MOVES THE ARM)
ros2 topic pub -t 3 -r 5 -w 1 /hsa/teleop_hold std_msgs/msg/Bool "{data: false}" >/dev/null                                                                 # release the teleop
```
The home response ends with "settled onto the taught TCP pose: … after the joint move, … after the settle"; under
3 mm / 1 deg is normal. The home service latches the taught pose for the policy client, which refuses to start an
episode more than 5 mm / 2 deg from it.

### 2. The GPU server and the tunnel (rollouts)

The laptop never runs a network: a policy server on the GPU machine answers `POST /predict_cartesian/` and the ROS
client posts observations to it at `INFERENCE_URL`. What that machine needs, once:
- ssh (key login as above), rootless Docker, an NVIDIA GPU with the container toolkit, and the policy fork:
  `git clone https://github.com/amberhandal/hsa_diffusion_policy.git` plus this repo, which carries the server
  orchestration (`serve_policy.sh`, `docker/polyumi_inference.Dockerfile`). `./deploy_lamb.sh gpu ~/repos/HSA-UMI`
  from the laptop rsyncs this working copy there and builds the image (the script's name is historical; the first
  argument is any ssh alias).
- the checkpoints: `dp_outputs/<run>/checkpoints/epoch=NNNN-*.ckpt`, copied from lamb's
  `/data/users/yui0833/dp_outputs/` (or retrained; `notes/QUEST_TRAINING.md` is the recipe for a cluster).
- one server per checkpoint, each on its own port, from a tmux shell in the repo there:
  `GPU_FLAG='--gpus device=0' PORT=8002 POLICY=hsa_umi CKPT=/abs/path/epoch=0025-....ckpt ./serve_policy.sh`
  (~30 s to load; `curl localhost:8002/health` answers 200). One client per port: a second client on the same
  server corrupts the first one's observations.

The server's ports are usually not reachable from the laptop directly (VPN), so keep this running in its own terminal:
```bash
~/hsa-ws/HSA-UMI/tools/gpu_tunnel.sh        # localhost:8002-8004 -> $HSA_GPU_HOST (PORTS="8002 8005" for others)
```
Checkpoints served on lamb for the December evals: 8002 `fr3_wrist_v2_sched_force` ep 25 (scheduled demos,
camera + force), 8003 `fr3_wrist_stiff_force` ep 15 (stiff demos), 8004 the wrist-aware
`fr3_wrist_v2_sched_wrist_plate`, 8005 `fr3_wrist_extended_force` ep 20 (soft-wrist demos).

### 3. Rollouts

```bash
cd ~/hsa-ws/HSA-UMI && HSA_ROBOT=fr3 ARDUCAM=none INFERENCE_PORT=8003 ./rollout_session.sh stiff_f_ep015 data/key_in_hole/fr3_wrist_ee_cam/stiff
cd ~/hsa-ws/HSA-UMI && HSA_ROBOT=fr3 ARDUCAM=none INFERENCE_PORT=8002 ./rollout_session.sh v2f_ep025 data/key_in_hole/fr3_wrist_ee_cam/v2
cd ~/hsa-ws/HSA-UMI && HSA_ROBOT=fr3 ARDUCAM=none INFERENCE_PORT=8002 ./rollout_session.sh extf_ep020 data/key_in_hole/fr3_wrist_ee_cam/extended
```
Only the checkpoint label, the demo folder and the port change between policies. The script takes the EE camera
settings from that folder's demos, names the ledger condition from the folder (v2 → `learned_level`, stiff →
`wrist_stiff_0deg`, extended → `wrist_soft_270deg`; `CONDITION=` overrides, e.g. `APPLY=0 CONDITION=level_frozen_soft`
with the wrist set in the joint GUI), checks the server's /health, and appends every launch's settings to
`<eval>/session_settings.txt`. The banner says where the camera settings came from and whether the server answers.

Windows of tmux session `rollout`:
- **wrist**: wrist stack (Enter, sudo password: `can0` up + the launch) | joint GUI (Enter → Enable → plate flat:
  Set Zero Here → the start level) with Publishing OFF | topic check. The stack must show `6/6` axes.
- **trial**: policy client (Enter per trial) | trial bag (Up+Enter per trial) | home (Enter: MOVES THE ARM).
- **ledger**: `s` success, `f` failure + code (miss / jam / timeout), `p` placement, `c` clear an aborted trial,
  `u` undo, `q` quit. The clock runs from the first action chunk to the key; pauses over 3 s show as STALLED and are
  summed into `stall_s`; a pause over 10 s is a new trial.
- **post**: plot the newest bag | outcomes figure.
- **reposition**: the tip camera on its own + a viewer + the SpaceMouse teleop, typed and parked. Enter to start it,
  `r` to drive (keys 7 8 9 and the puck buttons step the wrist level); the client line parks it while the policy runs
  and releases it on ^C. Never drive while the client runs.

Per trial: home → bag (Up+Enter) → client (Enter) → watch → `s` / `f` → ^C client → ^C bag. Between trials bring the
wrist down from 270 deg (key 6, or the applier's idle release): holding full extension draws 1.8-2.6 A per motor and
the FETs reached 65-70 C after 40 minutes.

### 4. Recording demos

```bash
cd ~/hsa-ws/HSA-UMI && HSA_ROBOT=fr3 SCENE=1 ./record_session.sh data/key_in_hole/fr3_wrist_ee_cam/extended wrist_extended
```
Same wrist window as above; `record` window: camera | recorder (Enter) | session bag (Enter; without it only the replay
buffer is written, which is what training uses); `operate`: teleop | collect_ui | shell; `home`: home (Up+Enter after
every demo). A folder recorded with `SCENE=1` must be continued with `SCENE=1`; the camera settings follow the folder's
earlier demos. Stage keys 1-5 (align, insert, hold, turn, push), `s` saves, `f` discards.

### 5. Figure data

`data/figure_data/README.md`: `scripts/build_figure_data.py rollouts` cuts new rollouts into per-trial CSVs,
`scripts/repair_ledger_times.py <eval dir> --apply` re-derives a ledger's trial times from the bags,
`scripts/make_paper_figures.py` draws the abstract figures.

## Troubleshooting that has actually happened

| symptom | cause | fix |
|---|---|---|
| bringup dies at once with `motion aborted by reflex` | NUC Wi-Fi roaming / Firefox on the NUC; an unacknowledged Desk error; contact at activation | the ssh line above; Desk; key out of the lock |
| `No route to host` at deploy | two NM profiles with 10.0.0.1, one on a dead port | `nmcli con down <the dead one>` |
| a service call sits after the "type hash" warnings | shell not sourced, or the first call after a restart | source; wait, watch the inference pane |
| policy client logs `NOT STARTING … from the demos' start` | the arm was not homed, or a different home name was launched | home; same `HOME_POSE=` |
| client never moves, `POST … timed out` | tunnel down, or the GPU server busy (inference > 1 s) | restart `tools/gpu_tunnel.sh`; `post_timeout_s` in inference.yaml |
| yellow tip-camera image | wrong exposure / white balance | the session takes them from the demos now; `EXPOSURE= WHITE_BALANCE=` to override |
| `plate NO TAGS`, baseplate camera silent | USB re-enumeration moved /dev/videoN | relaunch the wrist stack |
| wrist stack `0/6` axes, `candump can0` silent | CAN dongle wedged (USB), or ODrive power / cable | replug the dongle on a direct port, `ip link set can0 down/up`; then the 12 V supply, the cable, the terminator |
| `EXPOSURE: unbound variable` or `display_scale` type error | an old checkout of the session scripts | pull amber-main |
