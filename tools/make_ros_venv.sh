#!/usr/bin/env bash
# The venv the ROS nodes run in: the system Python 3.12 (rclpy and the apt ROS packages are built for it, so the
# Python 3.14 uv venvs cannot run them) with --system-site-packages, plus requirements.txt and the inference library.
# Then both colcon workspaces are rebuilt by this venv's python, which writes it into every node's launcher: `ros2 run`
# uses the venv whether or not it is active. setup_franka_env.sh activates it for scripts run as `python3 ...`.
#
#     tools/make_ros_venv.sh              # create / update ~/hsa-ws/ros_venv, rebuild the wrist workspace and ros2_ws
#     NO_BUILD=1 tools/make_ros_venv.sh   # the venv only
#
# Rebuild with this script (or `$ROS_VENV/bin/python -m colcon build`), not a bare `colcon build`: apt's colcon writes
# /usr/bin/python3 into the launchers, and the nodes silently go back to the system packages.

set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS="$(dirname "$REPO")"
VENV="${ROS_VENV:-$WS/ros_venv}"
DISTRO="${ROS_DISTRO_DIR:-/opt/ros/kilted}"
log() { printf '\n[make_ros_venv] %s\n' "$*"; }

[ -f "$DISTRO/setup.bash" ] || { echo "error: no ROS at $DISTRO (install ros-kilted; never jazzy)" >&2; exit 1; }
# Another venv on PATH (the uv one) must not leak into the builds.
unset VIRTUAL_ENV

if [ ! -x "$VENV/bin/python" ]; then
  log "creating $VENV (system python3, --system-site-packages)"
  /usr/bin/python3 -m venv --system-site-packages "$VENV"
fi
grep -q '^include-system-site-packages = true' "$VENV/pyvenv.cfg" \
  || { echo "error: $VENV was made without --system-site-packages: rm -rf it and re-run" >&2; exit 1; }

log "requirements.txt + the inference library into $VENV"
# --no-deps: opencv-python declares numpy>=2, and the apt numpy 1.26 the ROS packages are built against must stay.
# --ignore-installed: a copy in ~/.local or apt satisfies pip otherwise, and the venv would not hold the pinned one.
"$VENV/bin/python" -m pip install -q --no-deps --ignore-installed -r "$REPO/requirements.txt"
"$VENV/bin/python" -m pip install -q --no-deps -e "$REPO/inference_server"

log "check: what the venv's python imports"
bash -c "source '$DISTRO/setup.bash' && '$VENV/bin/python' -c '
import numpy, scipy, cv2, rclpy, pyspacemouse, zarr, polyumi_inference
from scipy.spatial.transform import Rotation
Rotation.from_rotvec([0, 0, 0.1]) ** 2
print(\"numpy\", numpy.__version__, \"| scipy\", scipy.__version__, scipy.__file__)
print(\"rclpy\", rclpy.__file__)
'"

[ "${NO_BUILD:-0}" = 1 ] && { log "NO_BUILD=1: workspaces not rebuilt"; exit 0; }

COLCON="$VENV/bin/python -m colcon build"
if [ -d "$WS/wrist_control/odrive_ros_ws/src" ]; then
  log "wrist_control/odrive_ros_ws"
  # Message packages stay on /usr/bin/python3 for CMake; the Python packages get the venv's launchers.
  bash -c "cd '$WS/wrist_control/odrive_ros_ws' && source '$DISTRO/setup.bash' && PATH=/usr/bin:\$PATH $COLCON --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3"
else
  log "no $WS/wrist_control/odrive_ros_ws: skipped"
fi
log "HSA-UMI/ros2_ws"
bash -c "cd '$REPO/ros2_ws' && source '$DISTRO/setup.bash' && $COLCON --packages-up-to polyumi_ros2 hsa_ros2"

head -1 "$REPO/ros2_ws/install/hsa_ros2/lib/hsa_ros2/spacemouse_teleop" | grep -q "$VENV" \
  && log "done: the nodes run in $VENV (open a new terminal / tmux session)" \
  || { echo "error: spacemouse_teleop does not point at $VENV" >&2; exit 1; }
