#!/usr/bin/env bash
# Recreate the HSA experiment workspace (~/hsa-ws) on a fresh Ubuntu 24.04 + ROS 2 Kilted laptop, exactly as it runs
# on handell: the four repos on their amber-main branches, the submodules, the Python environments, the ROS builds,
# the udev rules. Idempotent: rerun after a failure and it continues. See WORKSPACE_SETUP.md for the hand steps that
# remain (ssh keys, the NUC link profile, the CAN dongle) and for starting a session.
#
#     git clone -b amber-main https://github.com/amberhandal/HSA-UMI.git ~/hsa-ws/HSA-UMI
#     ~/hsa-ws/HSA-UMI/tools/bootstrap_workspace.sh            # everything
#     ~/hsa-ws/HSA-UMI/tools/bootstrap_workspace.sh --no-apt    # skip the apt step (already done / no sudo)
set -euo pipefail
WS="${HSA_WS:-$HOME/hsa-ws}"
GH="${HSA_GITHUB:-https://github.com/amberhandal}"
BRANCH="${HSA_BRANCH:-amber-main}"
DO_APT=1; [ "${1:-}" = --no-apt ] && DO_APT=0
log() { printf '\n==> %s\n' "$*"; }

# --- 1. apt: ROS Kilted desktop + the packages the stack imports, CAN tools, the Python libraries from apt ---
if [ "$DO_APT" = 1 ]; then
  log "apt packages (sudo)"
  [ -f /etc/apt/sources.list.d/ros2.list ] || [ -f /etc/apt/sources.list.d/ros2.sources ] || {
    echo "ROS 2 apt source missing: follow https://docs.ros.org/en/kilted/Installation/Ubuntu-Install-Debs.html first" >&2; exit 1; }
  sudo apt-get update -q
  sudo apt-get install -y -q ros-kilted-desktop ros-kilted-rmw-cyclonedds-cpp ros-kilted-realsense2-camera ros-kilted-usb-cam \
    ros-kilted-apriltag ros-kilted-apriltag-ros ros-kilted-image-proc ros-kilted-image-transport-plugins \
    ros-kilted-compressed-image-transport ros-kilted-camera-info-manager ros-kilted-rosbag2-storage-mcap \
    ros-kilted-controller-manager ros-kilted-ros2-control ros-kilted-ros2-controllers ros-kilted-hardware-interface \
    ros-kilted-xacro ros-kilted-tf2-ros ros-kilted-trajectory-msgs ros-kilted-control-msgs ros-kilted-moveit-msgs \
    ros-kilted-diagnostic-msgs ros-kilted-joint-state-publisher ros-kilted-robot-state-publisher \
    ros-kilted-rosidl-default-generators python3-rosdep python3-colcon-common-extensions python3-vcstool python3-empy \
    can-utils v4l-utils librealsense2-utils tmux spacenavd git curl rsync \
    python3-pip python3-opencv python3-scipy python3-pandas python3-matplotlib python3-yaml python3-pil python3-requests
  sudo rosdep init 2>/dev/null || true
  rosdep update -q || true
fi

# --- 2. uv (the HSA-UMI and sim venvs are uv-managed, Python 3.14) ---
command -v uv >/dev/null || { log "installing uv"; curl -LsSf https://astral.sh/uv/install.sh | sh; export PATH="$HOME/.local/bin:$PATH"; }

# --- 3. the repos, side by side under $WS, all on $BRANCH ---
mkdir -p "$WS"; cd "$WS"
clone() { # name url [branch]
  local b="${3:-$BRANCH}"
  if [ -d "$1/.git" ]; then log "$1: already cloned, fetching $b"; git -C "$1" fetch -q origin "$b" && git -C "$1" checkout -q "$b" && git -C "$1" pull -q --ff-only origin "$b" || true
  else log "cloning $1"; git clone -q -b "$b" "$2" "$1"; fi
}
clone HSA-UMI "$GH/HSA-UMI.git"
# the wrist and sim repos are James's; their main carries everything that ran (merged 2026-12-07)
clone wrist_control "${HSA_WRIST_GITHUB:-https://github.com/javtges}/wrist_control.git" main
clone robosuite_wrist "${HSA_WRIST_GITHUB:-https://github.com/javtges}/robosuite_wrist.git" main
log "HSA-UMI submodules (the policy fork, the impedance controller, franka_ros2 for franka_msgs, the gripper driver)"
git -C HSA-UMI submodule update --init --recursive -- external/polyumi_diffusion_policy external/franka_streaming_impedance_controller external/franka_ros2 external/franka_gripper_control
for r in HSA-UMI wrist_control robosuite_wrist HSA-UMI/external/polyumi_diffusion_policy HSA-UMI/external/franka_streaming_impedance_controller; do
  git -C "$r" config user.name amberhandal; git -C "$r" config user.email ambahjh@gmail.com; done

# --- 4. this laptop's host config: setup_franka_env.sh reads config/env.$(hostname -s).sh ---
cd "$WS/HSA-UMI"
HOSTENV="config/env.$(hostname -s).sh"
[ -f "$HOSTENV" ] || { log "creating $HOSTENV from handell's"; cp config/env.handell.sh "$HOSTENV"; }

# --- 5. Python: the system python packages the ROS nodes import, the inference library, the two uv venvs ---
log "pip --user packages for the ROS python"
pip install --user --break-system-packages -q pyspacemouse easyhid==0.0.10 'zarr<3' numcodecs python-docx \
  'grpcio-tools==1.71.2' 'protobuf>=5.26.1,<6' wandb
pip install --user --break-system-packages -q --no-deps -e inference_server/
log "uv sync (HSA-UMI venv: ingest, lint)"
uv sync -q
log "sim venv (robosuite_env, Python 3.14)"
cd "$WS/robosuite_wrist"
[ -d robosuite_env ] || uv venv -q robosuite_env --python 3.14
uv pip install -q --python robosuite_env/bin/python -r requirements.txt

# --- 6. ROS builds: the wrist workspace (with the patched usb_cam overlay), then HSA-UMI's ros2_ws ---
log "wrist_control/odrive_ros_ws"
cd "$WS/wrist_control/odrive_ros_ws"
bash -c 'unset VIRTUAL_ENV; source /opt/ros/kilted/setup.bash && rosdep install --from-paths src --ignore-src -r -y --rosdistro kilted -q || true'
bash -c 'unset VIRTUAL_ENV; src/camera_tracking/tools/build_usb_cam_patched.sh'
bash -c 'unset VIRTUAL_ENV; source /opt/ros/kilted/setup.bash && PATH=/usr/bin:$PATH colcon build --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3'
log "HSA-UMI/ros2_ws"
cd "$WS/HSA-UMI/ros2_ws"
bash -c 'unset VIRTUAL_ENV; source /opt/ros/kilted/setup.bash && rosdep install --from-paths src --ignore-src -r -y --rosdistro kilted -q || true'
bash -c 'unset VIRTUAL_ENV; source /opt/ros/kilted/setup.bash && colcon build --packages-up-to polyumi_ros2 hsa_ros2'

# --- 7. udev rules and the CPU governor (sudo) ---
if [ "$DO_APT" = 1 ]; then
  log "udev rules (cameras awake, SpaceMouse, ODrive, CAN dongle bootloader) and the performance governor (sudo)"
  cd "$WS/HSA-UMI"
  sudo cp config/laptop/99-hsa-arducam-no-autosuspend.rules config/laptop/99-hsa-realsense-no-autosuspend.rules \
          config/laptop/99-spacemouse.rules config/laptop/91-odrive.rules config/laptop/99-pico.rules /etc/udev/rules.d/
  sudo udevadm control --reload && sudo udevadm trigger
  sudo cp config/laptop/hsa-performance-governor.service /etc/systemd/system/ && sudo systemctl daemon-reload && sudo systemctl enable --now hsa-performance-governor || true
fi

cat <<DONE

Workspace ready under $WS. Still by hand (WORKSPACE_SETUP.md, "One-time, by hand"):
  - ssh keys + ~/.ssh/config entries for jailfranka (the NUC) and lamb
  - the NUC link profile: nmcli con add type ethernet ifname <usb adapter> con-name fr3-link-usb ipv4.method manual ipv4.addresses 10.0.0.1/24
  - plug in: CAN dongle, EE Arducam, baseplate Arducam, RealSense, SpaceMouse (direct ports, not one hub)
Then: cd $WS/HSA-UMI && HSA_ROBOT=fr3 ./station_session.sh
DONE
