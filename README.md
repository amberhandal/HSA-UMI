# HSA-UMI: Imitation Learning with a Soft HSA Wrist on a Franka Arm

HSA-UMI is a fork of [PolyUMI](https://github.com/cwoodhayes/PolyUMI) that teaches a Franka arm contact-rich tasks (peg insertion, key-in-lock and door opening) through a **soft, variable-stiffness wrist** made of handed shearing auxetics (HSAs). PolyUMI collects demonstrations with a handheld UMI-style gripper. HSA-UMI instead collects them **on the robot**: an operator drives the arm with a SpaceMouse, and the demonstrations are recorded straight from the robot into the same UMI ReplayBuffer format that PolyUMI's diffusion-policy fork trains on. The resulting policy then runs on the arm through PolyUMI's unchanged inference layer: the same controller, client, server and wire contract.

The end effector is a **6-HSA soft Stewart-platform wrist** bolted to the Franka flange, carrying the tool (a key or peg) and a camera at the tool tip. The wrist's stiffness is set by its HSA extension angle: 0° is fully contracted (stiffest) and 270° is fully extended (softest). The policy outputs the wrist's stiffness level along with the arm's target pose, so it learns *when* to be soft (aligning, inserting) and when to be stiff (turning, pushing).

Observations:
- **vision**: a colour Arducam OV9782 at the tool tip (`camera0`), optionally a scene RealSense and the wrist's baseplate camera
- **force**: the Franka's estimated external wrench at the end effector
- **proprioception**: the end-effector pose from the robot's joint encoders + FK (no SLAM needed, since the demos are recorded on the robot)
- **wrist state**: the HSA extension and command angles, ODrive motor telemetry, and optionally the wrist plate's pose from AprilTags

It combines the [Universal Manipulation Interface (UMI)](https://umi-gripper.github.io/) policy and data format with PolyUMI's modern robotics stack (ROS2 Kilted/Humble, Python 3.13, Foxglove), and adds the HSA wrist, on-robot teleoperated data collection, and support for two Franka arms (`robot:=fer|fr3`).

## Built on PolyUMI

All of the platform under this repo (the inference protocol and server, the streaming impedance controller, the ROS client, the training/serving Docker pipeline, the Pi app, ingest and catalog) was designed and built by **[Conor Wood Hayes](https://cwoodhayes.github.io/projects/polyumi)**, a member of my Northwestern MSR cohort, as PolyUMI. HSA-UMI keeps that code as close to upstream as it can and adds the HSA work next to it. See [Acknowledgments](#acknowledgments--maintenance) and [Citation](#citation).

**PolyUMI project website:** https://cwoodhayes.github.io/projects/polyumi<br>
**PolyUMI hardware build guide:** [Google Doc](https://docs.google.com/document/d/1T0v_7H8YAJjOud9QWYlQct29a78YKvELPIpKTzajFs0/edit?usp=sharing)

https://github.com/user-attachments/assets/2f902600-9682-4e67-a75c-fc8fa358cb92

PolyUMI itself is an imitation learning platform supporting UMI-style data collection via a handheld gripper, which unifies the following sensor modalities in a single end-effector:
- **touch** (via a custom optical tactile-sensing finger, based on [PolyTouch](https://polytouch.alanz.info/)) - *10fps 540x480 MJPEG video (MP4)*
- **mechanical vibration** (via a contact microphone fixed to the finger housing) - *16kHz PCM audio (WAV)*
- **vision** (via GoPro camera on wrist + finger camera peripheral vision) - *60fps 1920x1080 MJPEG video (MP4) + 10fps 540x480 MJPEG video*
- **proprioception** (via monocular inertial SLAM from GoPro + IMU in gripper, or OptiTrack for the same, plus robot joint encoders + FK in embodiments)

The handheld-gripper path (Pi, ingest, catalog) is still in this repo and still works. Its sections below are PolyUMI's own documentation.

<div align="center" style="display: flex; flex-wrap: wrap; gap: 12px; justify-content: center;">
  <div style="flex: 1 1 480px; min-width: 320px; max-width: 600px;">
    <img src="docs/dataflow_overview.png" alt="Dataflow Overview" style="width: 100%;"/>
    <p style="margin: 6px 0 0; font-size: 0.9em; color: #666;">Data flow through the PolyUMI system.</p>
  </div>
  <div style="flex: 1 1 480px; min-width: 320px; max-width: 600px;">
    <img src="docs/polyumi sw components.png" alt="Software Components" style="width: 100%;"/>
    <p style="margin: 6px 0 0; font-size: 0.9em; color: #666;">General summary of software components in this repo.</p>
  </div>
</div>

## What runs where

HSA-UMI keeps PolyUMI's three-machine layout:

| Machine | Runs |
|---|---|
| **Arm box**: the Franka station (FER) or a NUC (FR3), RT kernel | the arm only: `franka_ros2`, the streaming Cartesian impedance controller, the home service (`nuc/`) |
| **Laptop / dev PC** | the cameras, the HSA wrist stack, SpaceMouse teleop, the demo recorder, `policy_client_node`, Foxglove, and the session scripts |
| **GPU server**: any machine with an NVIDIA GPU, Docker and ssh | policy training and the policy server (`POST /predict_cartesian/`) |

The GPU server is not tied to a host name. Give it an ssh alias (the docs use `gpu`) and set `HSA_GPU_HOST` in `config/env.<hostname>.sh`. `tools/gpu_tunnel.sh` and the session scripts read it. See [WORKSPACE_SETUP.md](WORKSPACE_SETUP.md).

The HSA wrist's own driver (ODrive CAN bridges, wrist controller, state publisher, baseplate camera) lives in the companion [`wrist_control`](https://github.com/javtges/wrist_control) repo, and the MuJoCo sim of the arm and wrist lives in [`robosuite_wrist`](https://github.com/javtges/robosuite_wrist). WORKSPACE_SETUP.md checks all of them out side by side.

## Repo Structure

```
catalog/          # Catalog UI: Web UI for organizing datasets collected on the gripper
config/           # per-host link settings (env.<hostname>.sh), policy fork selection (policy.<name>.env), taught home poses
docs/             # Documentation for this repo
external/         # Git submodules
  franka_gripper_control/   # FAULHABER gripper driver (CANopen CSP); runs on the NUC, speaks our
                            #   /polyumi/target_gripper contract unmodified
  franka_ros2/              # ROS2 control stack for Franka Emika Panda robot arm
  franka_streaming_impedance_controller/  # the streaming Cartesian impedance controller (+ its Python client)
  ORB_SLAM3_PolyUMI/        # PolyUMI's ORB_SLAM3 fork (monocular visual-inertial SLAM for the GoPro Hero 12)
  polyumi_diffusion_policy  # control policy implementations, dockerized & wrapped in an API server
                            #   (HSA fork: adds the hsa_umi_* task configs)
  polyumi_vista_policy      # multimodal policy zoo (finger camera + contact mic)
inference_server/ # polyumi_inference: the inference wire protocol and both ends of it
                  #   (the ROS client imports it; so does the policy server. See docs/crb-fr3-inference.md)
infra/            # RPi provisioning infrastructure (see docs/pi-provisioning.md)
ingest/           # PC-side CLI: fetch sessions from Pi, run preprocessing pipeline, and export training datasets
notebooks/        # jupyter notebooks for bringup/debugging
nuc/              # arm-box code: bringup + inference launch files for the FER and FR3 (robot:=fer|fr3),
                  #   home service, TCP/payload calibration (tcp_calib.py, hsa_calib.py), controller configs
pi/               # RPi app: streaming server for video + audio on the EE, gripper episode recording, etc
ros2_ws/
  src/
    hsa_ros2/          # HSA: SpaceMouse teleop, on-robot demo recorder, collect UI, rollout ledger, inference launch
    polyumi_pi_msgs/   # Protobuf message definitions (camera frame, audio chunk)
    polyumi_ros2/      # ROS 2 nodes + Foxglove launch files
tools/            # workspace bootstrap, GPU-server ssh tunnel, policy launcher, W&B upload
```

**Additional scripts:**
```
station_session.sh  # HSA: the arm box (bringup, inference stack, controller check) as one tmux window; always first
record_session.sh   # HSA: laptop side of demo collection (wrist, camera, recorder, teleop, collect UI)
rollout_session.sh  # HSA: laptop side of policy evaluation (wrist, policy client, per-trial bag, ledger)
hsa_session.sh      # HSA: the whole inference stack (arm box, policy server, ROS client) as one tmux session
deploy_station.sh   # HSA: pushes nuc/ and the impedance controller to the arm box and builds it there
deploy_lamb.sh      # pushes this working copy to the GPU server and builds the policy image (name is historical;
                    #   pass any ssh alias)
deploy.sh           # deploys code updates to the pi
fr3_session.sh      # brings up tmux sessions for inference on the CRB's arm
serve_policy.sh     # brings up inference server for a trained model
setup_franka_env.sh # sets up PC-side environment for interacting with the CRB's arm
train_policy.sh     # starts model training
```

## Prerequisites

**PC** (ingest, ROS 2 nodes, catalog): Ubuntu 24.04, Python 3.13, [uv](https://github.com/astral-sh/uv), ROS 2 Kilted, `ffmpeg`, `protobuf-compiler`, plus the ORB-SLAM3 build deps (`cmake`, `libopencv-dev`, `libeigen3-dev`, `libboost-serialization-dev`) — see [Installation](#installation) below. For HSA demos and rollouts, also a 3Dconnexion SpaceMouse and the tool-tip camera.

**HSA wrist**: the 6-HSA Stewart wrist on ODrive motor controllers over CAN, driven by the [`wrist_control`](https://github.com/javtges/wrist_control) workspace on the laptop.

**RPi** (gripper, PolyUMI path only): Raspberry Pi Zero 2W flashed with Raspberry Pi OS, plus a GoPro Hero 12. See [docs/pi-provisioning.md](docs/pi-provisioning.md) for setup, and the hardware build guide linked above for instructions on building the data collection gripper + Franka end-effector.

**GPU server** (training + policy serving via [`train_policy.sh`](train_policy.sh) / [`serve_policy.sh`](serve_policy.sh)): our code has only been tested to run on
an NVIDIA RTX 6000 Ada GPU (48GB VRAM), but should run with at least 32GB. You need Docker with the NVIDIA container toolkit (ours runs rootless). Everything else lives in the image, so no host conda or CUDA toolkit is needed, nor is ROS. Optionally a [Weights & Biases](https://wandb.ai) API key for logging. See [docs/training-instructions.md](docs/training-instructions.md).

**Robot arm**: a Franka FER (Panda) or FR3, selected with `robot:=fer|fr3` (or `HSA_ROBOT=fer|fr3` for the session scripts). The FER runs from a Franka station on Ubuntu with an RT kernel and ROS 2 Kilted; the FR3 runs from a NUC on Ubuntu 22.04 / ROS 2 Humble with the Franka stack. Both talk to the laptop over DDS on a direct cable, and the arm-side code is in [nuc/](nuc/). See [docs/hsa-arm-inference.md](docs/hsa-arm-inference.md) (FER) and [docs/crb-fr3-inference.md](docs/crb-fr3-inference.md) (FR3).

## Installation

### HSA workspace (laptop)

The whole HSA workspace (this repo, `wrist_control` and `robosuite_wrist`, each on its `amber-main` branch) is set up by one script on Ubuntu 24.04 with ROS 2 Kilted's apt source added:

```bash
git clone https://github.com/amberhandal/HSA-UMI.git ~/hsa-ws/HSA-UMI
~/hsa-ws/HSA-UMI/tools/bootstrap_workspace.sh
```

The one-time manual steps (ssh keys for the arm box and the GPU server, the arm-box Ethernet link, clock sync) and the troubleshooting list are in [WORKSPACE_SETUP.md](WORKSPACE_SETUP.md).

### PC

Clone the repo and initialize the ORB-SLAM3 submodule (used by the SLAM
preprocessing step):

```bash
git clone https://github.com/amberhandal/HSA-UMI.git
cd HSA-UMI
git submodule update --init --recursive
```

Install ingest dependencies (includes the `polyumi_pi` package for shared data types):

```bash
uv sync --group dev
```

Install the inference protocol library for the ROS nodes' interpreter. `policy_client_node`
runs in the ROS venv (`~/hsa-ws/ros_venv`, the system Python 3.12 with its site packages), not the
uv venv, and imports `polyumi_inference` for the client half of the protocol.
`tools/make_ros_venv.sh` makes the venv, installs `requirements.txt` and this library into it, and
builds the workspaces with its python:

```bash
tools/make_ros_venv.sh
```

`--no-deps` throughout, because numpy arrives from apt; letting pip resolve it would shadow the
system numpy the rest of the ROS stack links against.

Build the ROS 2 workspace:

```bash
cd ros2_ws
rosdep install --from-paths src --ignore-src -r --rosdistro kilted
colcon build
source install/setup.bash
cd ..
```

Build the [ORB-SLAM3 fork](https://github.com/cwoodhayes/ORB_SLAM3_PolyUMI). First, install the system dependencies (Ubuntu;
the fork's [README.md](external/ORB_SLAM3_PolyUMI/README.md) has more detail):

```bash
sudo apt install libopencv-dev libeigen3-dev libboost-serialization-dev
```

Then run the build script (~15 minutes; also builds the nested Pangolin,
DBoW2, g2o, and Sophus submodules in-tree):

```bash
cd external/ORB_SLAM3_PolyUMI
bash build.sh
cd ../..
```

The ingest CLI then finds the binaries automatically — no env vars needed.
Set `ORB_SLAM3_DIR` and `ORB_SLAM3_BIN_SUBDIR` only if pointing at an
out-of-tree build.

### RPi

Follow the instructions in [docs/pi-provisioning.md](docs/pi-provisioning.md) to set up the pi for both gripper and end-effector.

After the setup instructions for the gripper above, the `polyumi-pi` systemd service will run every time the Pi boots, enabling you to record right away by pressing the button on the audio HAT.

## Recording HSA Demos on the Robot

A session is three tmux sessions, started from the laptop in this order. The full reference, including every environment variable, the dataset naming and folder layout, and the camera settings, is in [WORKSPACE_SETUP.md](WORKSPACE_SETUP.md) ("A session").

```bash
./station_session.sh                     # 1. the arm box: bringup (run), inference stack + controller check (pre-typed)
HSA_ROBOT=fr3 ./station_session.sh       #    ...the FR3 on its NUC instead of the FER station
./record_session.sh data/key_in_hole/wrist_ee_cam/v1 wrist_extended   # 2. demos: wrist, camera, recorder, teleop, collect UI
```

`record_session.sh` drives the arm with the SpaceMouse through the same streaming impedance controller the policy uses (one action path, `/polyumi/target_poses_traj`), and writes one stored step per camera frame, with every stream sampled at that frame's capture instant, into a zarr store in the UMI ReplayBuffer layout. Export it to a `.zarr.zip` for training from the collect UI or with `hsa_ros2`'s `export_dataset`. Package details, topics and frames are in [ros2_ws/src/hsa_ros2/README.md](ros2_ws/src/hsa_ros2/README.md).

## Recording on the Gripper
1. Turn on the GoPro attached to the UMI (until it's turned on, the Pi will not let you record)
2. Turn on the Pi using the small button on the side of the PiSugar battery unit (short press, then long hold until all 4 LEDs light up, then release)
3. Follow the [original UMI data collection instructions](https://swanky-sphere-ad1.notion.site/UMI-Data-Collection-Instruction-4db1a1f0f2aa4a2e84d9742720428b4c#Step-0) (Step 0) to scan the configuration QR code for the GoPro.
4. Wait until the red indicator LED on the audio HAT lights up red, indicating PolyUMI is ready to record. This may take 30-40 seconds after startup; the pi takes a while to boot.
5. Press the button on the audio HAT to start recording an episode; the LED will pulse and the GoPro will start recording; press the button again to stop recording. **Do not press the GoPro's shutter button or otherwise interact with the GoPro after powering it on; the pi will handle starting/stopping the GoPro's recording for synchronization.**

## Ingest

Data ingestion scripts that fetch recorded sessions from the Pi and pre-process them for use in training.
From the repo root:

```bash
uv sync --group dev
uv tool install --editable ingest
```

```bash
# Show all ingest commands:
pingest --help
# Fetch only the latest session from the Pi:
uv run pingest fetch --host <pi_ssh_hostname> --latest
# Fetch all new sessions:
uv run pingest fetch --host <pi_ssh_hostname>
# Plug in the GoPro's SD card before running the fetch commands above to automatically fetch the GoPro's footage for each session
# OR download gopro footage from the SD later for all sessions you've fetched:
pingest fetch-gopro --host <pi_ssh_hostname>

# PROCESSING SESSIONS ON DISK
# ingest all new scenes on disk into their pzarr form, skipping already-processed scenes:
pingest process-all
# run the preprocessing pipeline on a particular scene (time alignment, SLAM, etc)
pingest pp <scene_directory>
# export a single session to MCAP for easy visualization in foxglove (use the foxglove config
# in ingest/foxglove)
pingest export-mcap <scene_directory> <session_number>
# export a scene's EPISODE sessions to a UMI-format ReplayBuffer (.zarr.zip) for training:
pingest export <scene_directory> --output <output.zarr.zip>
```

The at-rest data format used during the preprocessing stage managed by `pingest` is a
zarr-based format stored in `scene.zarr` in each scene directory, referred to in these docs as `pzarr`. See [docs/data-format.md](docs/data-format.md) for details on the format & the rationale behind it. The GoPro camera calibration shared by SLAM and the ArUco gripper-width step is documented in [docs/camera-calibration.md](docs/camera-calibration.md).

HSA demos recorded on the robot skip this step: the recorder already writes the ReplayBuffer.

## Data Management

Main article: [catalog/README.md](/catalog/README.md)

Collecting demonstration data, running preprocessing pipelines, and training models results in a bunch of files that can quickly
become confusing & disorganized on disk.
A lightweight web UI helps manage this data and keep it organized; hence the existence of the `polyumi-catalog` web tool.

It provides a GUI for managing episodes, scenes, tasks, and datasets, creating associations to keep your data organized, and providing
a convenient UI to access the ingestion scripts & foxglove viewer described above.

Run the server with: `uv run polyumi-catalog serve --recordings <path-to-your-recordings-dir>` to explore the UI.

## Training

Once a dataset is exported (`pingest export` for the gripper, or the HSA recorder's `.zarr.zip`), train the visuomotor
diffusion policy in Docker on the GPU server. See
[docs/training-instructions.md](docs/training-instructions.md) for the build/run walkthrough,
the rootless-Docker notes, and how the trained policy is served back to the ROS inference node.

The HSA tasks are the `hsa_umi_*` configs in the diffusion-policy fork (`external/polyumi_diffusion_policy`), selected with `POLICY=hsa_umi` (`config/policy.hsa_umi.env`). They differ in which observations they read (tip camera, force, wrist state, plate pose, scene camera) and add the wrist's stiffness level to the action.

## Inference

### Running an HSA policy on the arm

On the GPU server, serve one checkpoint per port:

```bash
GPU_FLAG='--gpus device=0' PORT=8002 POLICY=hsa_umi CKPT=/abs/path/epoch=0025-....ckpt ./serve_policy.sh
```

On the laptop, with `station_session.sh` already up:

```bash
tools/gpu_tunnel.sh                    # localhost:8002-8004 -> $HSA_GPU_HOST, in its own terminal
./rollout_session.sh ep025             # trials for checkpoint 'ep025' of data/key_in_hole/wrist_ee_cam/v1
```

`rollout_session.sh` runs the wrist stack, `policy_client_node`, a bag per trial, homing between trials and the evaluation ledger. A policy server holds one client's state, so use one client per port. The FER walkthrough (what runs where, bringup, mock-hardware tests, the files and their PolyUMI equivalents) is [docs/hsa-arm-inference.md](docs/hsa-arm-inference.md).

### Streaming Demo

Streams camera, audio, and GoPro wrist camera into Foxglove.

On the Pi:

```bash
polyumi-pi stream
```

On the PC:

```bash
ros2 launch polyumi_ros2 stream_demo.launch.xml
```

Open [Foxglove](https://app.foxglove.dev), connect to `ws://localhost:8765`, and drag in `ros2_ws/src/polyumi_ros2/foxglove/layouts/stream_demo.json`.

The launch file accepts two arguments: `pi_host` (default `10.106.10.62`) and `video_device` (default `/dev/video2`) for the GoPro capture device.

### Running on a robot arm

First, see the [system calibration instructions](/docs/calibration-instructions.md) and update the values relevant to your setup.

`policy_client_node` drives a robot arm from a diffusion-policy inference server.
The arm's control stack typically runs on its own machine and is reached over ROS2;
how you bring that up, network the two machines, and configure DDS depends on your
robot and lab. The protocol — the wire format, the client, and the server app — is the `polyumi_inference` library in
[inference_server/](inference_server/).

[docs/crb-fr3-inference.md](docs/crb-fr3-inference.md) is a worked example for one
specific Franka FR3 setup that you can adapt.

## Hardware Notes

The Raspberry Pi app in `pi/` also depends upon a custom fork of [OpenGoPro](https://github.com/cwoodhayes/OpenGoPro) with some specific extra capabilities & one bugfix; without these the library cannot connect over BLE on Debian Trixie (and its downsteam RPi fork which we are using.)

### PiSugar Battery

Battery status is accessible at `http://<pi_ip>:8421` or via I2C:

```bash
sudo i2cdetect -y 1
sudo i2cget -y 0x57 0x2a   # battery percentage; 100% = 0x64, 50% = 0x32, etc.
```

### Troubleshooting the Pi

**`_version.py` missing on the Pi** — run `./deploy.sh <pi_ssh_hostname>` from the PC; this generates the file from the current git HEAD.

**Audio not detected** — confirm `wm8960-soundcard` appears in `arecord -l`. If the default RaspiAudio driver was previously installed, the Waveshare DKMS driver may need to be reinstalled after a kernel update.

**Wi-Fi not listing on the Pi** — run `sudo modprobe brcmfmac`, then retry `nmcli dev wifi connect "your-network"`.

**`protoc` not found during `polyumi_pi_msgs` install** — install `protobuf-compiler` (`sudo apt install protobuf-compiler` on the Pi, or via your system package manager on the PC).

**PiSugar 3 battery board won't turn off** - the `pisugar-server` service has probably crashed. SSH into the Pi and run `sudo systemctl restart pisugar-server` to fix it. You can also interactively communicate with the service with `nc -U /tmp/pisugar-server.sock`; then send `help` to show commands. This has worked for me in all my cases; if this doesn't work for you, check the PiSugar documentation for more ideas.

```bash
arecord -D hw:wm8960soundcard -r 48000 -f S16_LE -c 2 -d 5 test.wav
```

## Development

### Linting

Autofix everything fixable before you push — CI enforces it:

```bash
uv run ruff check --fix . && uv run ruff format .
```

Formatting is fully automatic; missing docstrings (`D1xx`) are not, and are left for you to write.

### Developing the polyumi-pi app

To deploy the latest code to the Pi, run from the PC:

```bash
./deploy.sh <pi_ssh_hostname>
```

Then on the Pi, install the Python environment and the `polyumi-pi` script:

```bash
cd ~/PolyUMI/pi
# venv should have already been created by cloud-init, but run this if you need to recreate it for any reason (e.g. to pull in new system packages like picamera2):
# uv venv --system-site-packages
uv sync --no-dev --extra pi
source .venv/bin/activate
```

The `pi` extra pulls in the Raspberry Pi hardware-only dependencies (`lgpio`, `gpiozero`, `rpi-hardware-pwm`) that the full app needs at runtime. They are gated behind this extra because `lgpio` can't build off-Pi (it needs `swig`), so a plain PC dev sync omits them. `deploy.sh` passes `--extra pi` automatically.

`picamera2` must be installed via `apt`, not pip — the `--system-site-packages` flag above pulls it in from the system.
(this apt install & others is handled by the `cloud-init` [provisioning](docs/pi-provisioning.md) workflow).

**Tip for development:** add the `deploy.sh` invocation to `.vscode/tasks.json` as a build task so it runs with Ctrl+Shift+B.

Run `polyumi-pi --help` for a full list of commands.

## Citation

HSA-UMI builds directly on PolyUMI. If you use this repo, please cite PolyUMI's workshop paper:

```bibtex
@inproceedings{hayes2026polyumi,
  title     = {PolyUMI: Visual + Auditory + Tactile Manipulation Platform for Imitation Learning},
  author    = {Hayes, Conor Wood},
  booktitle = {IEEE ICRA 2026 Workshop on Contact-Rich Robotic Manipulation (CR2)},
  year      = {2026},
  url       = {https://openreview.net/forum?id=Ou39QMiCMP}
}
```

If you wish to cite the full PolyUMI tactile learning system (including models, datasets, inference pipeline, etc),
please contact the PolyUMI authors, as this will be released in an upcoming work.

## Acknowledgments & Maintenance

HSA-UMI is developed by Amber Handal at Northwestern University.

It is built on **PolyUMI**, which was originally developed by **Conor Wood Hayes**, a fellow member of my cohort in the Master of Science in Robotics (MSR) program at Northwestern University. PolyUMI's architecture, inference protocol, streaming impedance controller, training and serving pipeline, Pi app, ingest and catalog are his work, and HSA-UMI would not exist without them. PolyUMI is maintained by the **[Center for Robotics and Biosystems](https://robotics.northwestern.edu/)** at Northwestern University.

The HSA wrist driver and simulation build on [`wrist_control`](https://github.com/javtges/wrist_control) and [`robosuite_wrist`](https://github.com/javtges/robosuite_wrist).
