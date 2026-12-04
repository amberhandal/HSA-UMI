#!/usr/bin/env bash
# The arm's home, from any terminal: sources the arm environment itself, so it works where a plain `ros2 service call`
# silently waits forever (a shell that was not sourced, or the desktop app's terminal panel, which forgets the
# environment between commands).
#
#     tools/home.sh set       record the arm's current pose as the home (moves nothing; parks the teleop first)
#     tools/home.sh go        MOVE THE ARM to the home (parks the teleop first)
#     tools/home.sh release   let the SpaceMouse teleop drive again
#     tools/home.sh where     print the recorded home and how far the arm is from it
set -o pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$HERE"
export HSA_ROBOT="${HSA_ROBOT:-fr3}"
# shellcheck disable=SC1091
source setup_franka_env.sh >/dev/null 2>&1
# shellcheck disable=SC1091
source ros2_ws/install/setup.bash
quiet() { "$@" 2>&1 | grep -v "Failed to parse type hash" || true; }
hold() { timeout 8 ros2 topic pub -t 3 -r 5 -w 1 /hsa/teleop_hold std_msgs/msg/Bool "{data: $1}" >/dev/null 2>&1 || true; }
case "${1:-}" in
  set)
    hold true
    echo "[home] recording the current pose (the first call after a station restart can take up to a minute)"
    quiet timeout 90 ros2 service call /polyumi/set_home std_srvs/srv/Trigger "{}" | grep -i "message\|success" ;;
  go)
    hold true
    echo "[home] MOVING THE ARM to the home"
    quiet timeout 120 ros2 service call /polyumi/home std_srvs/srv/Trigger "{}" | grep -i "message\|success" ;;
  release) hold false; echo "[home] teleop released" ;;
  where)
    out="$(timeout 20 python3 -m hsa_ros2.start_pose_align --ros-args --params-file ros2_ws/src/hsa_ros2/config/robots/fr3_hsa.yaml -p from_home_topic:=true 2>&1 | grep "home from the service\|to reference" | head -2 | sed 's/.*start_pose_align\]: //' || true)"
    echo "${out:-[home] no answer (station up? the home service running?)}"
    echo "[home] offsets are from the latched home; the client refuses an episode start beyond 5 mm / 2 deg" ;;
  *) sed -n '2,10p' "$0"; exit 2 ;;
esac
