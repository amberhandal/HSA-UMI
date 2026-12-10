# The HSA experiment workspace: set it up on another machine
**NOTE:** This guide assumes you are at Northwestern and have access to CRB resources.

Everything necessary for the FER/FR3 + HSA wrist demos and rollouts lives in four repositories, checked out side
by side under `~/hsa-ws`, each on its `main` branch. The arm box (NUhaptics NUC,
`jailfranka`) and the GPU server that serves and trains policies (any GPU machine with ssh and Docker,
check out section 2 below) are separate: the laptop deploys `nuc/` to the NUC at every station start, and the GPU server keeps
its own clone, the Docker image and the checkpoints.

| repo | what | upstream it forks |
|---|---|---|
| `HSA-UMI` | the ROS 2 client side: recorder, teleop, policy client, wrist applier, ledger, session scripts, `nuc/` for the arm box, figure data | PolyUMI (aravindramaswami2030) |
| `wrist_control` | the ODrive HSA wrist: CAN bridges, wrist controller, state publisher, telemetry, baseplate camera + AprilTags, the joint GUI | javtges/wrist_control |
| `robosuite_wrist` | the MuJoCo KeyDoor sim with the Stewart wrist, the expert, the arm-impedance and residual studies | javtges/robosuite_wrist |
| `HSA-UMI/external/polyumi_diffusion_policy` | the diffusion-policy fork with the `hsa_umi_*` task configs (submodule) | aravindramaswami2030 |
| `HSA-UMI/external/franka_streaming_impedance_controller` | the streaming Cartesian impedance controller, Kilted activation fix (submodule) | cwoodhayes |


`RUNNING.md` covers sessions (demos, rollouts, every key) and `TRAINING.md` training and serving; this file is the
install and the one-time setup, with the session commands repeated below for convenience.

## Quick reference

Every line, where it runs, in the order you need it. Explanations are in the Details below; failures are in
Troubleshooting at the bottom. **laptop** = the operator PC, **NUC** = the arm box (`ssh jailfranka`), **gpu** = the
policy server (`ssh gpu`).

### Install (laptop, once)

```bash
# Ubuntu 24.04 with the ROS 2 Kilted apt source added first (docs.ros.org, "Install Debs")
git clone https://github.com/amberhandal/HSA-UMI.git ~/hsa-ws/HSA-UMI      # the client-side repo
~/hsa-ws/HSA-UMI/tools/bootstrap_workspace.sh                              # apt, uv, the other repos, submodules, venvs, both ROS builds, udev
~/hsa-ws/HSA-UMI/tools/bootstrap_workspace.sh --no-apt                     # rerun after a failure without the sudo steps
```

### Build by hand (laptop; the bootstrap does these, rerun one after editing its sources)

```bash
cd ~/hsa-ws/wrist_control/odrive_ros_ws && bash -c 'unset VIRTUAL_ENV; src/camera_tracking/tools/build_usb_cam_patched.sh'   # usb_cam overlay with the timestamp fix
~/hsa-ws/HSA-UMI/tools/make_ros_venv.sh                                    # the ROS venv (~/hsa-ws/ros_venv) + both workspaces below; after a pull that changes requirements.txt
cd ~/hsa-ws/wrist_control/odrive_ros_ws && bash -c 'unset VIRTUAL_ENV; source /opt/ros/kilted/setup.bash && PATH=/usr/bin:$PATH ~/hsa-ws/ros_venv/bin/python -m colcon build --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3'   # the wrist workspace
cd ~/hsa-ws/HSA-UMI/ros2_ws && bash -c 'unset VIRTUAL_ENV; source /opt/ros/kilted/setup.bash && ~/hsa-ws/ros_venv/bin/python -m colcon build --packages-up-to polyumi_ros2 hsa_ros2'   # the client workspace
cd ~/hsa-ws/HSA-UMI && git pull --ff-only && git submodule update --init --recursive                                      # update the checkout (then rebuild ros2_ws)
```

### ssh keys and config (laptop, once)

```bash
ssh-keygen -t ed25519 -f ~/.ssh/id_ed25519_jailfranka -C "$(whoami)@$(hostname -s) jailfranka" -N ""   # key for the NUC
ssh-keygen -t ed25519 -f ~/.ssh/id_ed25519_gpu       -C "$(whoami)@$(hostname -s) gpu"       -N ""   # key for the GPU server
```
```
# ~/.ssh/config (create with chmod 600); fill in the GPU server's host name and user
Host jailfranka
    HostName 10.0.0.2
    User nuhaptics
    IdentityFile ~/.ssh/id_ed25519_jailfranka
    IdentitiesOnly yes
    SetEnv HSA_ROBOT=fr3
Host gpu
    HostName <gpu-server.example.edu>
    User <your user there>
    IdentityFile ~/.ssh/id_ed25519_gpu
    IdentitiesOnly yes
    ServerAliveInterval 15
```
```bash
ssh-copy-id -i ~/.ssh/id_ed25519_jailfranka.pub jailfranka   # after the NUC link below is up; asks the nuhaptics password once
ssh-copy-id -i ~/.ssh/id_ed25519_gpu.pub gpu                 # VPN first if the server needs it
ssh jailfranka hostname && ssh gpu hostname                  # both must answer with no password prompt
sed -i 's/^: "${HSA_GPU_HOST:=.*}"/: "${HSA_GPU_HOST:=gpu}"/' ~/hsa-ws/HSA-UMI/config/env.$(hostname -s).sh   # tell the scripts the alias
```

### NUC link (laptop, once; cable in at both ends)

```bash
nmcli -t -f DEVICE,TYPE,STATE device | grep ethernet          # the port: enp... built-in, enx... USB adapter; "disconnected" = cabled and free
nmcli con add type ethernet ifname <interface> con-name fr3-link ipv4.method manual ipv4.addresses 10.0.0.1/24 ipv4.never-default yes   # one profile, bound to that port
nmcli con up fr3-link && ping -c 2 10.0.0.2                    # laptop 10.0.0.1, NUC 10.0.0.2
ip route get 10.0.0.2                                          # must say "dev <interface>" with no "via"
nmcli con modify fr3-link connection.interface-name <interface> && nmcli con up fr3-link   # if "no suitable device found": rebind the profile
```

### Clock sync (laptop, once; the NUC takes its time from this laptop)

```bash
sudo apt install chrony                                                    # replaces systemd-timesyncd
printf 'allow 10.0.0.0/24\nlocal stratum 5\n' | sudo tee /etc/chrony/conf.d/fr3-link.conf   # serve time to the NUC, even offline
sudo systemctl restart chrony
ssh jailfranka 'sudo chronyc makestep'                                     # step the NUC onto this laptop's clock now
ssh jailfranka chronyc sources                                             # must show ^* 10.0.0.1 (within a minute)
date +%s.%N; ssh jailfranka date +%s.%N                                    # the two agree to a few ms
```

### GPU server (gpu, once)

```bash
# on the laptop
./deploy_lamb.sh gpu ~/repos/HSA-UMI                                           # rsync this working copy to the server and build the image (any ssh alias works)
# on gpu
git clone https://github.com/amberhandal/hsa_diffusion_policy.git             # the policy fork (also pulled in as the HSA-UMI submodule)
rsync -av <laptop>:~/hsa-ws/HSA-UMI/data/key_in_hole/<set>/<set>.zarr.zip ~/repos/HSA-UMI/data/   # a training export
./train_policy.sh                                                               # train (task config hsa_umi_<task>); checkpoints every 5 epochs under dp_outputs/
GPU_FLAG='--gpus device=0' PORT=8002 POLICY=hsa_umi CKPT=/abs/path/epoch=0025-....ckpt ./serve_policy.sh   # serve one checkpoint on one port (tmux shell)
curl localhost:8002/health                                                      # 200 when loaded (~30 s)
```

## Everything above should be run once and only once before connecting and using the arm.
### Now, make sure you have, plugged in:
- yellow ethernet cable -> NUC -> Franka
- spacemouse
- USB CAN Adapter
- 2 Arducam USBs
- 1 Realsense (optional)

This totals 1 ethernet port, 5 USBs (Realsense and the CAN adapter can be USBC)

Then, make sure the franka is unlocked, the "soft stop" switch is on, and FCI is active.

### Every session (laptop)

```bash
cd ~/hsa-ws/HSA-UMI && export HSA_ROBOT=fr3 && source setup_franka_env.sh && source ros2_ws/install/setup.bash   # any terminal that talks to the arm
ssh jailfranka 'nmcli radio wifi off; pkill firefox; nmcli radio wifi'        # before bringup: Wi-Fi off, no browser on the NUC (Desk: FCI on, arm unlocked, errors cleared, key out)
```

#### 1. Station (the arm; always first) -- run these on your laptop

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

#### 2. Record demos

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
#   operate  | teleop        left          Enter  SpaceMouse drives the arm; keys 7 8 9 step the wrist level
#            | collect_ui    top right     runs   the operator window: stages 1-5, s save, f fail, Backspace discard
#            | shell         bottom right  Enter  free sourced shell
#   home     | home          left          Enter  MOVES THE ARM to the taught home; Up+Enter after every demo
#            | saved demos   top right     runs   count of episodes/
#   post     | tap test      left          Enter  check_sync.py: force spike vs camera frame
#            | end of session top right    Enter  ledger.csv, figures/, training .zarr.zip (after --kill)
```

```bash
ros2 run hsa_ros2 export_dataset data/key_in_hole/fr3_wrist_ee_cam/v2 --episodes                                                     # per-demo table
ros2 run hsa_ros2 export_dataset data/key_in_hole/fr3_wrist_ee_cam/v2 --csv data/key_in_hole/fr3_wrist_ee_cam/v2/ledger.csv          # ledger
ros2 run hsa_ros2 export_dataset data/key_in_hole/fr3_wrist_ee_cam/v2 --zip -o data/key_in_hole/fr3_wrist_ee_cam/v2/fr3_wrist_v2.zarr.zip   # training export, successes only -> rsync to gpu
```

#### 3. Roll out a policy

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
#   ledger     | ledger         left          runs   s success / f failure + code (miss jam timeout) / p placement / c clear / u undo / q quit
#              | wrench 100 Hz  top right     runs   1 kHz Franka wrench -> /hsa/wrench_100hz; leave it
#   post       | plot newest bag / outcomes / shell   Enter  plot_rollout.py on r_NN; plot_outcomes.py on the ledger
#   reposition | tip camera     left          runs   the camera the client reads
#              | viewer         top right     runs   collect_ui as a viewer: tip camera + force
#              | teleop         bottom right  Enter  SpaceMouse, parked; drive ONLY while the client is stopped
# per trial: home -> bag (Up+Enter) -> client (Enter) -> watch -> s / f in the ledger -> ^C client -> ^C bag; bring the wrist down from 270 between trials
```

#### 4. Figure data (laptop)

```bash
cd ~/hsa-ws/HSA-UMI && python3 data/figure_data/scripts/build_figure_data.py rollouts              # new rollouts -> per-trial CSVs + eval_summary.csv
cd ~/hsa-ws/HSA-UMI && python3 data/figure_data/scripts/repair_ledger_times.py <eval dir> --apply   # re-derive a ledger's trial times from the bags
cd ~/hsa-ws/HSA-UMI && python3 data/figure_data/scripts/make_paper_figures.py                       # the abstract figures
```

## Keys

**Recording a demo:** press these in the **collect_ui camera window** (click it first: keys typed into its tmux pane
do nothing) or in the **teleop pane**. Per demo: home → `c` → stage keys as you go → `s` / `f` / Backspace.

| Key | What it does |
|---|---|
| `c` | start a demo (stage 1, align) |
| `1`-`5` | jump to a stage: align, insert, hold, turn, push |
| `Space` | next stage |
| `s` | stop and save as a success |
| `f` | stop and save as a failure |
| Backspace | discard the demo (collect_ui: press twice within 2 s; teleop pane: once) |
| `q` | quit that node (`Esc` too in collect_ui) |

**Teleop pane only:**

| Key | What it does |
|---|---|
| `6` / `7` / `8` / `9` | wrist level: extra stiff 60° / stiff 120° / home 180° / soft 270° (fully extended) |
| `x` | toggle the wrist between its stiff and soft setpoints |
| `r` | re-seed the target from the arm's measured pose; in a rollout, release the parked teleop |
| `p` | print the target and measured pose |
| `n` | skip a row of the demo plan |

**SpaceMouse buttons** (wrist levels need the wrist on): tap left = one level stiffer (down to 0°, contracted), tap
right = one level softer, both together = home level, hold either = rotation / z mode while held.

**Rollout ledger pane:** `s` success / `f` failure, each followed by a code (`miss`, `jam`, `timeout`); `p` log a
placement; `c` clear an aborted trial; `u` undo the last row; `q` quit.

**Panes in every session:** Enter runs a pre-typed command, Up + Enter repeats the last one, `^C` stops it.

**tmux:** `C-b` (Ctrl+b, release, then the key) `n` / `p` next / previous window, `o` next pane, `z` zoom a pane
(again to unzoom), `d` detach (the session keeps running; re-run the script to attach), `[` scroll (`q` to leave);
the mouse also works: click a pane, scroll, drag a border. Close a session with `./record_session.sh --kill` (or
`station_session.sh` / `rollout_session.sh`).

## Details

### Install

Ubuntu 24.04 with ROS 2 Kilted's apt source added (docs.ros.org, "Install Debs"). This is the only way it has been tested so far. Then:

```bash
git clone https://github.com/amberhandal/HSA-UMI.git ~/hsa-ws/HSA-UMI
~/hsa-ws/HSA-UMI/tools/bootstrap_workspace.sh
```

The script installs the apt packages, uv, clones the other repos and the submodules, creates `config/env.<hostname>.sh`, 
makes the two uv venvs (Python 3.14), makes the ROS venv and builds the wrist workspace and `ros2_ws` with it
(`tools/make_ros_venv.sh`), installs the udev rules and the CPU governor.

**The ROS venv**, `~/hsa-ws/ros_venv`: the system Python 3.12 (rclpy and the apt ROS packages are built for it) with
`--system-site-packages`, plus the pinned `requirements.txt` and the inference library, so nothing is pip-installed
into the system Python. Building with its python (`ros_venv/bin/python -m colcon build`) writes it into every node's
launcher, so `ros2 run` uses it; `setup_franka_env.sh` also activates it, which replaces any other active venv. Always
rebuild that way or with `tools/make_ros_venv.sh`: a bare `colcon build` puts the nodes back on `/usr/bin/python3` and
the system packages (apt's scipy 1.11 crashes the teleop: `Rotation ** int`).


### One-time setup

1. **ssh keys and config.** Two machines need key login from the operator PC: the arm box (the NUC, `jailfranka`) and the
   GPU server that serves and trains policies (any machine with a GPU, Docker and ssh; this guide refers to it as `gpu`).
   One key per target keeps them revocable separately:
   ```bash
   ssh-keygen -t ed25519 -f ~/.ssh/id_ed25519_jailfranka -C "$(whoami)@$(hostname -s) jailfranka" -N ""
   ssh-keygen -t ed25519 -f ~/.ssh/id_ed25519_gpu       -C "$(whoami)@$(hostname -s) gpu"       -N ""
   ```
   Add to `~/.ssh/config`; fill in the GPU server's host name and your user there:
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
   ssh server already accepts the `SetEnv HSA_ROBOT` line (`AcceptEnv HSA_ROBOT` in
   `/etc/ssh/sshd_config.d/hsa.conf`); a new arm box needs that line too, or `HSA_ROBOT` is silently dropped.

   Then tell the scripts the alias: in `config/env.<hostname>.sh` set `HSA_GPU_HOST=gpu`. `tools/gpu_tunnel.sh` and `rollout_session.sh` read it.

2. **The NUC link.** The laptop talks to the arm box over a direct Ethernet cable, operator PC 10.0.0.1, NUC 10.0.0.2.
   Either the operator PC's built-in port or a USB Ethernet adapter works; what matters is the interface name, which the
   NetworkManager profile is bound to.

   *Find the interface name.* With the cable plugged in at both ends:
   ```bash
   nmcli -t -f DEVICE,TYPE,STATE device | grep ethernet
   ```
   A built-in port is named like `enp0s31f6` or `eno1`; a USB adapter is `enx` followed by its MAC
   (`enx00e04c433708`). The one you want shows `connected` or `connecting`, or flips from `unavailable` to
   `disconnected` when you plug the cable in (`ip link` shows the same names; `ip -br link` is the short form).
   Unplug and replug the adapter and watch `nmcli device monitor` if several ports exist.

   *Make the profile, once.* One profile and only one for that interface (a second profile with 10.0.0.1 on a
   dead port routes the NUC traffic into nothing, which is the "No route to host" at deploy):
   ```bash
   nmcli con add type ethernet ifname <interface> con-name fr3-link ipv4.method manual ipv4.addresses 10.0.0.1/24 ipv4.never-default yes
   nmcli con up fr3-link
   ping -c 2 10.0.0.2
   ```
   Call it `<franka_model>-link` for a built-in port and `<franka_model>-link-usb` for an adapter, if you keep both operator PCs' habits; the
   name is free. `ipv4.never-default` keeps the internet route on Wi-Fi. If NetworkManager auto-created a
   "Wired connection 1" on that port when the cable went in, delete it (`nmcli con delete "Wired connection 1"`)
   so the two don't compete. The profile sticks to the interface, so a USB adapter must be the same adapter each
   time (its MAC is in the name); another adapter means another profile.

   *Nothing else to configure.* `config/env.<host>.sh` reads the interface from the live route to 10.0.0.2 at source
   time and pins CycloneDDS to it, so neither the scripts nor the DDS config carry the name. On the NUC side
   `~/.ros/cyclonedds_hsa_usb.xml` names the NUC's own adapter (`nuc/config/cyclonedds_hsa_usb.xml` is a copy), and
   that does not change with the operator PC.

   *Device states:* `disconnected` is what a cabled port with no active profile shows and is fine; `unavailable`
   means no cable or carrier; `connected` means a profile holds it. *"no suitable device found for this
   connection"* at `nmcli con up` means the profile's interface name is not a device on this operator PC (the
   placeholder left in, or the cable is in the USB adapter while the profile names the built-in port): compare
   `nmcli -g connection.interface-name con show fr3-link` with the device list and rebind it in place,
   `nmcli con modify fr3-link connection.interface-name <device>`, then `nmcli con up fr3-link`.

   *Check:* `ip route get 10.0.0.2` must say `dev <your interface>` with no `via`; `ssh jailfranka hostname`
   answers. "No route to host" or a `via` means the wrong profile is up: `nmcli con show --active`, bring the
   stray one down. `ssh-copy-id` or ssh timing out on 10.0.0.2 means this step is not done yet: no profile, or
   the profile on the wrong device.

   *Clock sync, once.* The NUC's network blocks internet time (NTP), so its chrony takes its time from whatever machine
   is at 10.0.0.1 (its chrony has `server 10.0.0.1 iburst prefer`). The operator PC
   has to answer: Ubuntu does not run chrony by default, and without it the NUC drifts off on its own clock. The
   clocks matter because every teleop / policy chunk is stamped with when the arm should be at each waypoint, about
   120 ms ahead; if the NUC runs ahead of the laptop by more than that, every chunk arrives already in the past, the
   controller drops it and the arm holds still.
   ```bash
   sudo apt install chrony
   printf 'allow 10.0.0.0/24\nlocal stratum 5\n' | sudo tee /etc/chrony/conf.d/fr3-link.conf
   sudo systemctl restart chrony
   ssh jailfranka 'sudo chronyc makestep'
   ssh jailfranka chronyc sources
   ```
   `allow` lets the NUC ask; `local stratum 5` keeps answering when this laptop is offline itself. The last line must
   show `^* 10.0.0.1` (`^?` for the first seconds; `*` = selected). *Switching operator PCs:* the NUC follows whichever
   laptop is on the cable, but slews slowly toward the new one; run `ssh jailfranka 'sudo chronyc makestep'` once
   after plugging in a different laptop.
3. **USB.** CAN dongle (the Adafruit RP2040 CAN Feather, `gs_usb`), the EE Arducam OV9782, the baseplate Arducam OV9281,
   the RealSense D435i and the SpaceMouse, each on its own port where possible.
4. **Data.** `data/` is git-ignored except `data/figure_data` (the CSV tables).
   On a new operator PC everything is written inside the checkout, `~/hsa-ws/HSA-UMI/data/`: `record_session.sh`
   defaults to `data/key_in_hole/[fr3_]wrist_ee_cam/v1` (`[fr3_]rigid_ee_cam/v1` with `WRIST=0`), and
   `rollout_session.sh` writes into the demo set's `eval/<checkpoint label>/` (layout in "Naming and where everything
   lives" below). Run by hand outside the session scripts, `demo_recorder` defaults to `~/hsa_data/session` and
   `record_rollout.sh` to `~/hsa_data/rollouts/`.

### A session

Every terminal that talks to the arm sources the environment first (the tmux sessions below do it per pane):

```bash
cd ~/hsa-ws/HSA-UMI && export HSA_ROBOT=fr3 && source setup_franka_env.sh && source ros2_ws/install/setup.bash
```

**Before bringup, on the NUC**: Wi-Fi off and no browser running on Franka NUC after unlocking joints and activating FCI, or the 1 kHz loop stalls
and libfranka aborts with "motion aborted by reflex" at every start.

Desk: FCI active, arm unlocked, any error acknowledged, key out of the lock.
```bash
ssh jailfranka 'nmcli radio wifi off; pkill firefox; nmcli radio wifi'
```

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

The operator PC never runs a network: a policy server on the GPU machine answers `POST /predict_cartesian/` and the ROS
client posts observations to it at `INFERENCE_URL`. What that machine needs, once:
- ssh (key login as above), rootless Docker, an NVIDIA GPU with the container toolkit, and the policy fork:
  `git clone https://github.com/amberhandal/hsa_diffusion_policy.git` plus this repo, which carries the server
  orchestration (`serve_policy.sh`, `docker/polyumi_inference.Dockerfile`). `./deploy_lamb.sh gpu ~/repos/HSA-UMI`
  from the operator PC rsyncs this working copy there and builds the image (the script's name is historical; the first
  argument is any ssh alias).
- the checkpoints: `dp_outputs/<run>/checkpoints/epoch=NNNN-*.ckpt`, copied from the GPU server's
  `/data/users/yui0833/dp_outputs/` (or retrained; `notes/QUEST_TRAINING.md` is the recipe for a cluster).
- one server per checkpoint, each on its own port, from a tmux shell in the repo there:
  `GPU_FLAG='--gpus device=0' PORT=8002 POLICY=hsa_umi CKPT=/abs/path/epoch=0025-....ckpt ./serve_policy.sh`
  (~30 s to load; `curl localhost:8002/health` answers 200). One client per port: a second client on the same
  server corrupts the first one's observations.

The server's ports are usually not reachable from the operator PC directly (VPN), so keep this running in its own terminal:
```bash
~/hsa-ws/HSA-UMI/tools/gpu_tunnel.sh        # localhost:8002-8004 -> $HSA_GPU_HOST (PORTS="8002 8005" for others)
```

### 3. Naming and where to find everything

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

### 4. The three session scripts

All three build a tmux session of pre-typed panes; Enter runs a pane, `--kill` closes the session. Each pane sources
`setup_franka_env.sh` itself, so nothing needs sourcing before calling them. For your own terminal:
```bash
cd ~/hsa-ws/HSA-UMI && export HSA_ROBOT=fr3 && source setup_franka_env.sh && source ros2_ws/install/setup.bash
```

#### `station_session.sh`: the arm (always first)

Deploys `nuc/` and the controller to the arm box, then opens tmux `station` with ssh panes there: **bringup** (runs
at once; moves nothing), **inference** (Enter: move_group, the home service, the impedance controller), **check**.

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

```bash
cd ~/hsa-ws/HSA-UMI && HSA_ROBOT=fr3 ./station_session.sh                    # used for every FR3 session
cd ~/hsa-ws/HSA-UMI && HSA_ROBOT=fr3 SKIP_DEPLOY=1 ./station_session.sh       # restart after a bringup crash
cd ~/hsa-ws/HSA-UMI && HSA_ROBOT=fr3 HSA_TOOL=rigid HOME_POSE=key_in_hole_rigid ./station_session.sh   # rigid mount
```

Home, from any sourced terminal (`tools/home.sh` sources the env itself):
```bash
tools/home.sh where     # the recorded home and how far the arm is from it (moves nothing)
tools/home.sh set       # record the current pose as the home (moves nothing; parks the teleop first)
tools/home.sh go        # MOVES THE ARM to the home
tools/home.sh release   # let the SpaceMouse drive again
```

#### `record_session.sh <dataset dir> <condition>`: demos

Opens tmux `record`. Windows: **wrist** (can0 + wrist launch | joint GUI | topic check), **record** (camera, runs |
recorder, Enter | session bag, Enter), **operate** (teleop | collect_ui, runs | shell), **home** (home, Up+Enter after
every demo | saved-demo count), **post** (tap test; ledger / plots / zip at the end).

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

Keys while recording: stages `1`-`5` (align, insert, hold, turn, push), `s` save as success, `f` save as failure,
Backspace discard; the recorder stops a demo at `max_episode_s` as a failure (`stopped_by: timeout`). The wrist is
stepped from the SpaceMouse (keys 7 8 9 and the puck buttons).

```bash
cd ~/hsa-ws/HSA-UMI && HSA_ROBOT=fr3 ./record_session.sh data/key_in_hole/fr3_wrist_ee_cam/v2 wrist_extended            # the scheduled set
cd ~/hsa-ws/HSA-UMI && HSA_ROBOT=fr3 ./record_session.sh data/key_in_hole/fr3_wrist_ee_cam/stiff wrist_extended          # held at 0 deg
cd ~/hsa-ws/HSA-UMI && HSA_ROBOT=fr3 SCENE=1 ./record_session.sh data/key_in_hole/fr3_wrist_ee_cam/extended wrist_extended   # held at 270, with the scene camera
cd ~/hsa-ws/HSA-UMI && HSA_ROBOT=fr3 WRIST=0 ./record_session.sh data/key_in_hole/fr3_rigid_ee_cam/v1 rigid               # rigid mount, no wrist
```

**A new set:** pick the folder name by the rules above, run the line with the new path; the first saved demo creates
it. Set the camera once (`EXPOSURE=60 WHITE_BALANCE=2800 SATURATION=90 BLUE_GAIN=1.1`, the values the December sets
used) because every later session and every rollout copies the first sidecar's settings.
**Continuing a set after stopping:** the identical line (same folder, condition and `SCENE`). The recorder continues
the episode numbering from the store, the camera settings come from the folder, the bag pane opens the next
`session_NN`. Check the count in the home window matches `ls episodes | wc -l` before the first new demo.
**Closing a session:** `f`/`s` the running demo, `--kill`, then from the post pane (or any sourced shell):
```bash
ros2 run hsa_ros2 export_dataset data/key_in_hole/fr3_wrist_ee_cam/v2 --episodes                  # per-demo table
ros2 run hsa_ros2 export_dataset data/key_in_hole/fr3_wrist_ee_cam/v2 --csv data/key_in_hole/fr3_wrist_ee_cam/v2/ledger.csv
ros2 run hsa_ros2 export_dataset data/key_in_hole/fr3_wrist_ee_cam/v2 --zip -o data/key_in_hole/fr3_wrist_ee_cam/v2/fr3_wrist_v2.zarr.zip   # training export, successes only
```
The zip goes to the GPU server (`rsync` into its `data/`), and the training run is named after the set
(`hsa_umi_<set>_<variant>`, e.g. `fr3_wrist_v2_sched_force`): the checkpoint label at rollout time comes from that name.

#### `rollout_session.sh <checkpoint label> <dataset dir>`: evaluation

Opens tmux `rollout`. Windows: **wrist** (as above), **trial** (policy client | trial bag | home), **ledger** (the
ledger, runs | wrench throttle, runs | shell), **post** (plots), **reposition** (tip camera viewer + parked teleop).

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

```bash
~/hsa-ws/HSA-UMI/tools/gpu_tunnel.sh                                                        # its own terminal, first
cd ~/hsa-ws/HSA-UMI && HSA_ROBOT=fr3 ARDUCAM=none INFERENCE_PORT=8002 ./rollout_session.sh v2f_ep025 data/key_in_hole/fr3_wrist_ee_cam/v2
cd ~/hsa-ws/HSA-UMI && HSA_ROBOT=fr3 ARDUCAM=none INFERENCE_PORT=8003 ./rollout_session.sh stiff_f_ep015 data/key_in_hole/fr3_wrist_ee_cam/stiff
cd ~/hsa-ws/HSA-UMI && HSA_ROBOT=fr3 ARDUCAM=none INFERENCE_PORT=8005 SCENE=1 ./rollout_session.sh extf_ep020 data/key_in_hole/fr3_wrist_ee_cam/extended
cd ~/hsa-ws/HSA-UMI && HSA_ROBOT=fr3 ARDUCAM=plate INFERENCE_PORT=8004 ./rollout_session.sh wplate_ep020 data/key_in_hole/fr3_wrist_ee_cam/v2
cd ~/hsa-ws/HSA-UMI && HSA_ROBOT=fr3 ARDUCAM=none INFERENCE_PORT=8002 APPLY=0 CONDITION=level_frozen_soft ./rollout_session.sh v2f_ep025_frozen270 data/key_in_hole/fr3_wrist_ee_cam/v2
```
Only the label, the folder, the port and `ARDUCAM`/`SCENE` change between policies; the banner says where the
camera settings came from, the ledger condition, and whether the server answered `/health`.

Per trial: home (Enter in the home pane; MOVES THE ARM) → bag (Up+Enter) → client (Enter) → watch → `s` or `f`
plus a code (`miss`, `jam`, `timeout`) in the ledger → ^C the client → ^C the bag. `p` logs a placement, `c`
clears an aborted trial, `u` undoes the last row, `q` quits. The clock runs from the first action chunk to the key;
pauses over 3 s are summed into `stall_s`, a pause over 10 s starts a new trial. Between trials bring the wrist
down from 270 deg (key 6, or the applier's idle release): holding full extension heats the FETs to 65-70 C in 40 min.

**A new run:** a label that names the checkpoint; the eval folder is created on the first trial.
**Continuing a run after stopping:** the identical line. The ledger appends rows, the bag pane picks the next
`r_NN`, and `session_settings.txt` gets the new launch's settings, so a changed port or camera setting is on record.
Use a suffix (`v2f_ep025_b`) when the run should be analysed separately (another day, a different server load).
**When the policy client prints `NOT STARTING … from the demos' start`:** the arm is not at the home the demos used
(home it, or the station was launched with another `HOME_POSE`). Never re-teach the home to make a rollout start.

### 5. The tmux windows, pane by pane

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

### 6. Figure data

`data/figure_data/README.md`: `scripts/build_figure_data.py rollouts` cuts new rollouts into per-trial CSVs,
`scripts/repair_ledger_times.py <eval dir> --apply` re-derives a ledger's trial times from the bags,
`scripts/make_paper_figures.py` draws the abstract figures.

## Troubleshooting

### Bootstrap and first setup

| symptom | cause | fix |
|---|---|---|
| `fatal: remote branch amber-main not found` at the first clone | only `main` is on GitHub; it is the same commit | clone without `-b` |
| `unable to locate package librealsense2-utils` | not in Ubuntu's repos; nothing here needs `realsense-viewer` | dropped from the apt list; rerun the script (apt installed nothing on the failed attempt) |
| `ros2_ws/install/setup.bash: No such file or directory` at the source line | the ros2_ws build did not run or failed; `setup_franka_env.sh` warns about it just above | run the ros2_ws build line from "Build by hand" and read its error |
| `ssh: connect to host 10.0.0.2 port 22: Connection timed out` at `ssh-copy-id` | the NUC-link profile did not exist yet ("The NUC link", step 2 of the section below, was skipped) | do that step first; ssh needs the link |
| `nmcli con up fr3-link`: "no suitable device found for this connection" | the profile named the built-in port `enp0s31f6` while the cable was in the USB adapter `enx00e04c433708` | `nmcli con modify fr3-link connection.interface-name enx00e04c433708`, then up; the device list shows the real name, `disconnected` = cabled and free |

### Sessions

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
