#!/usr/bin/env bash
# Laptop side of policy evaluation (wrist stack, policy client, per-trial bag, home, ledger) as one tmux session.
#
#     ./rollout_session.sh ep025                                   # trials for checkpoint 'ep025' of data/key_in_hole/wrist_ee_cam/v1
#     ./rollout_session.sh ep045 data/key_in_hole/wrist_ee_cam/v1  # another checkpoint / dataset folder
#     WRIST=0 ./rollout_session.sh ep045                           # no wrist window, no wrist channels: data/key_in_hole/rigid_ee_cam/v1
#     EXPOSURE=150 WHITE_BALANCE=5000 ./rollout_session.sh ep025   # override the EE camera settings (default: the demos' sidecar camera0_settings)
#     SATURATION=70 BLUE_GAIN=1.3 ./rollout_session.sh ep025       # ...including saturation and blue gain
#     CAMERA=realsense ./rollout_session.sh ep030                  # a RealSense checkpoint: data/key_in_hole/wrist/v1 (rigid/v1)
#     ARDUCAM=0 ./rollout_session.sh noarducam_ep025               # task=hsa_umi_wrist_no_arducam: wrist state only, no baseplate camera
#     ARDUCAM=plate ./rollout_session.sh plate_ep030               # task=hsa_umi_wrist_plate: wrist state + plate pose, no camera image
#     ARDUCAM=none ./rollout_session.sh v2f_ep025                 # task=hsa_umi_force on the wrist: nothing but tip camera + force sent; the wrist stack runs for the applier
#     INFERENCE_PORT=8003 ./rollout_session.sh stiff_f_ep015 ...     # the checkpoint's server port on the GPU server, through the ssh tunnel (localhost)
#     TELEOP=0 ./rollout_session.sh ep025                          # no reposition window (teleop + tip camera viewer); the client runs the camera
#     ./rollout_session.sh --kill                                  # ^C every pane, then close the session
#
# Everything lands in <dataset>/eval/<checkpoint>/: ledger.csv (one row per trial), bags/r_NN (one bag per
# trial), figures/. Start ./station_session.sh first (the arm) and serve the checkpoint on the GPU server
# (RUNBOOK §8); the client's URL is $INFERENCE_URL. Every pane is sourced (setup_franka_env.sh, which overlays
# the wrist workspace). The camera and the ledger are RUN; the wrist stack, the GUI, the client, the bag and
# home are only PRE-TYPED: press Enter.
#
#   window 'wrist'    can0 up + wrist launch | joint GUI | topic check         (WRIST=1)
#   window 'trial'    policy client (execute_motion on the line) | trial bag (next bags/r_NN) | home
#   window 'ledger'   rollout_ledger (s / f / p / u / q) | wrench throttle (1 kHz -> 100 Hz, RUN) | shell
#   window 'post'     plot_rollout on the newest bag | plot_outcomes on the ledger | shell
#
# Per trial: home (Enter; MOVES THE ARM) -> trial bag (Up + Enter) -> client (Up + Enter) -> the ledger's clock
# starts on the first chunk -> s or f in the ledger pane -> ^C the client -> ^C the bag -> home. The client has
# to be stopped before a home: /polyumi/home borrows the arm from the servo and hands it back, and a client
# still streaming would carry straight on from the home pose without a fresh /reset.

set -euo pipefail

SESSION="${SESSION:-rollout}"
ROBOT="${HSA_ROBOT:-fer}"
# Without HSA_ROBOT=fr3 this laptop talks FastDDS over the Wi-Fi (the FER station's setup); the FR3 NUC runs
# CycloneDDS on the USB link, and its Humble nodes segfault on FastDDS type objects ("ddsi_xt_type_init_impl").
[ -z "${HSA_ROBOT:-}" ] && echo "note: HSA_ROBOT unset -> fer (FastDDS over Wi-Fi). For the FR3 run: HSA_ROBOT=fr3 $0 ..." >&2
# The client's frames (inference.launch.xml frames:=): the FR3 carries an HSA tool, so hsa_tcp off fr3_link0 (fr3_hsa).
# Plain fr3 is CRB's polyumi_tcp, Rz(+90 deg) from hsa_tcp: an HSA policy then asks for a quarter turn.
case "$ROBOT" in fer) FRAMES="${FRAMES:-fer}" ;; fr3) FRAMES="${FRAMES:-fr3_hsa}" ;; *) echo "error: HSA_ROBOT=$ROBOT (fer | fr3)" >&2; exit 1 ;; esac
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

command -v tmux >/dev/null || { echo "error: tmux is not installed (sudo apt install tmux)" >&2; exit 1; }

if [ "${1:-}" = --kill ]; then
  if tmux has-session -t "$SESSION" 2>/dev/null; then
    # ^C first so the client stops streaming and the bag closes its files.
    tmux list-panes -s -t "$SESSION" -F '#{pane_id}' | xargs -r -I{} tmux send-keys -t {} C-c
    echo "Waiting 4s for shutdown ..."; sleep 4
    tmux kill-session -t "$SESSION" && echo "Killed session '$SESSION'."
  fi
  exit 0
fi

WRIST="${WRIST:-1}"
# 0 for a checkpoint trained without the baseplate camera (no camera1_rgb, no plate pose): the wrist stack starts
# without the camera and the client sends only the wrist state. plate: the camera runs for the plate pose but its
# image is not sent (task=hsa_umi_wrist_plate).
ARDUCAM="${ARDUCAM:-1}"
# The baseplate Arducam OV9281 by its stable path: /dev/videoN moves whenever another camera enumerates first.
WRIST_CAM="${WRIST_CAM:-/dev/v4l/by-id/usb-Arducam_Technology_Co.__Ltd._Arducam_OV9281_USB_Camera_UC762-video-index0}"
CKPT_LABEL="${1:?usage: $0 <checkpoint label, e.g. ep025> [dataset dir]}"
# camera0 must be the camera the demos were recorded with; its exposure / white balance / saturation / blue gain
# default to the demos' own (the dataset's first sidecar, camera0_settings), see below EVAL.
CAMERA="${CAMERA:-ee_cam}"
case "$CAMERA" in
  ee_cam) DEFAULT_WRIST_DATA=data/key_in_hole/wrist_ee_cam/v1; DEFAULT_RIGID_DATA=data/key_in_hole/rigid_ee_cam/v1 ;;
  realsense) DEFAULT_WRIST_DATA=data/key_in_hole/wrist/v1; DEFAULT_RIGID_DATA=data/key_in_hole/rigid/v1 ;;
  *) echo "error: CAMERA=$CAMERA (ee_cam | realsense)" >&2; exit 1 ;;
esac
if [ "$ROBOT" = fr3 ]; then
  DEFAULT_WRIST_DATA="${DEFAULT_WRIST_DATA/key_in_hole\//key_in_hole/fr3_}"
  DEFAULT_RIGID_DATA="${DEFAULT_RIGID_DATA/key_in_hole\//key_in_hole/fr3_}"
fi
if [ "$WRIST" = 1 ]; then
  DATA="${2:-$DEFAULT_WRIST_DATA}"
else
  DATA="${2:-$DEFAULT_RIGID_DATA}"
fi
DATA="${DATA%/}"
EVAL="$DATA/eval/$CKPT_LABEL"
# The ledger's condition column names what the wrist did during the trials. Default from the FR3 demo set the
# checkpoint was trained on (the data folder's name); CONDITION= overrides, e.g. for a frozen-level run.
if [ -z "${CONDITION:-}" ]; then
  case "$WRIST:$(basename "$DATA")" in
    1:v2) CONDITION=learned_level ;;            # scheduled demos: the policy's level is applied
    1:stiff) CONDITION=wrist_stiff_0deg ;;      # fixed-stiff demos: the policy holds 0 deg
    1:extended) CONDITION=wrist_soft_270deg ;;  # fixed-soft demos: the policy holds 270 deg
    1:*) CONDITION=wrist_extended ;;
    *) CONDITION=rigid ;;
  esac
fi
# The EE camera's settings from the demos' sidecar (ee_cam exposure=60 white_balance=2800 saturation=90 blue_gain=1.1),
# so a checkpoint is evaluated with the image it was trained on; EXPOSURE= etc. override, and the old defaults apply
# when the dataset has no sidecar.
SIDECAR="$(ls "$DATA"/episodes/episode_*.json 2>/dev/null | head -1)" || true   # no demos yet: ls fails, and pipefail + set -e would exit silently
S_EXP=""; S_WB=""; S_SAT=""; S_BG=""
if [ -n "$SIDECAR" ]; then
  read -r S_EXP S_WB S_SAT S_BG < <(python3 - "$SIDECAR" <<'PY'
import json, re, sys
d = dict(re.findall(r'(\w+)=([\d.]+)', json.load(open(sys.argv[1])).get('camera0_settings', '')))
print(d.get('exposure', ''), d.get('white_balance', ''), d.get('saturation', ''), d.get('blue_gain', ''))
PY
)
fi
EXPOSURE="${EXPOSURE:-${S_EXP:-100}}"
WHITE_BALANCE="${WHITE_BALANCE:-${S_WB:-4600}}"
SATURATION="${SATURATION:-${S_SAT:-90}}"          # 0-128, the camera's default 90
BLUE_GAIN="${BLUE_GAIN:-${S_BG:-1.0}}"            # restamp_image multiplies the blue channel
CAMERA_FROM="$([ -n "$S_EXP" ] && echo "from the demos' sidecar" || echo "script defaults: no sidecar in $DATA")"
# The policy server. The GPU server's ports are usually not reachable directly (VPN), so the default goes through the
# ssh tunnel (tools/gpu_tunnel.sh: ssh -N -L 800N:localhost:800N $HSA_GPU_HOST); INFERENCE_PORT picks the
# checkpoint's port, INFERENCE_URL overrides the whole URL. The launch checks /health and says if nothing answers.
INFERENCE_PORT="${INFERENCE_PORT:-8002}"
INFERENCE_URL="${INFERENCE_URL:-http://localhost:$INFERENCE_PORT/predict_cartesian/}"
INFERENCE_HEALTH="${INFERENCE_URL%predict_cartesian/}health"
if curl -s -m 4 -o /dev/null -w '%{http_code}' "$INFERENCE_HEALTH" 2>/dev/null | grep -q 200; then
  INFERENCE_STATE="answers /health"
else
  INFERENCE_STATE="NOT ANSWERING $INFERENCE_HEALTH -- start tools/gpu_tunnel.sh (ssh -N -L $INFERENCE_PORT:localhost:$INFERENCE_PORT ${HSA_GPU_HOST:-gpu}) or check the server before the first trial"
  echo "WARNING: policy server $INFERENCE_STATE" >&2
fi
# Defaults true because the line is only PRE-TYPED, never run, and the station has its own execute_arm flag.
EXECUTE_MOTION="${EXECUTE_MOTION:-true}"
MAX_IMAGE_AGE_S="${MAX_IMAGE_AGE_S:-0.1}"
# The client reads a 100 Hz copy of the station's 1 kHz wrench: at 1 kHz the subscription starves its camera
# callback. topic_tools throttle makes the copy; it is RUN in the ledger window.
WRENCH_SRC="${WRENCH_SRC:-/franka_robot_state_broadcaster/external_wrench_in_base_frame}"
WRENCH_TOPIC="${WRENCH_TOPIC:-/hsa/wrench_100hz}"

attach() { if [ -n "${TMUX:-}" ]; then exec tmux switch-client -t "$SESSION"; else exec tmux attach -t "$SESSION"; fi; }

if tmux has-session -t "$SESSION" 2>/dev/null; then
  echo "Session '$SESSION' exists; attaching."
  attach
fi

mkdir -p "$REPO_DIR/$EVAL/bags"
DONE=0
[ -f "$REPO_DIR/$EVAL/ledger.csv" ] && DONE=$(( $(wc -l < "$REPO_DIR/$EVAL/ledger.csv") - 1 ))

ENV="export HSA_ROBOT=$ROBOT && source setup_franka_env.sh"
(cd "$REPO_DIR" && HSA_ROBOT="$ROBOT" bash -c 'source setup_franka_env.sh' >/dev/null) || true

WRIST_FLAGS=""
if [ "$WRIST" = 1 ] && [ "$ARDUCAM" = 1 ]; then WRIST_FLAGS=" send_wrist:=true send_plate:=true send_camera1:=true"
elif [ "$WRIST" = 1 ] && [ "$ARDUCAM" = plate ]; then WRIST_FLAGS=" send_wrist:=true send_plate:=true"
elif [ "$WRIST" = 1 ] && [ "$ARDUCAM" = none ]; then WRIST_FLAGS=""   # a tip-camera + force checkpoint (hsa_umi_force): the wrist runs for the applier only
elif [ "$WRIST" = 1 ]; then WRIST_FLAGS=" send_wrist:=true"; fi
# TELEOP=1 (the default): a 'reposition' window: the camera runs on its own (the client gets camera:=false), a
# collect_ui viewer shows the tip camera + force the whole time, and a SpaceMouse teleop (pre-typed, parked) moves the
# arm and the wrist between trials. The teleop and the client both drive the arm: the client line parks the teleop
# while the policy runs and releases it on ^C. TELEOP=0: no window; the client starts camera0 itself.
TELEOP="${TELEOP:-1}"
UI_SCALE="${UI_SCALE:-2.0}"
case "$UI_SCALE" in *.*) ;; *) UI_SCALE="$UI_SCALE.0" ;; esac   # collect_ui declares display_scale as a double: 2 is refused, 2.0 is not
VIEW_ROTATE="${VIEW_ROTATE:-$([ "$CAMERA" = ee_cam ] && echo 90 || echo 0)}"
CAMERA_CMD="ros2 launch hsa_ros2 camera.launch.xml camera_type:=$CAMERA exposure:=$EXPOSURE white_balance:=$WHITE_BALANCE saturation:=$SATURATION blue_gain:=$BLUE_GAIN"
VIEWER_CMD="ros2 run hsa_ros2 collect_ui --ros-args -p rotate_deg:=$VIEW_ROTATE -p display_scale:=$UI_SCALE"
# The same puck mapping as record_session.sh (FACING, default key = from the key's point of view).
FACING="${FACING:-key}"
TELEOP_CMD="ros2 run hsa_ros2 spacemouse_teleop --ros-args --params-file ros2_ws/src/hsa_ros2/config/teleop.yaml --params-file ros2_ws/src/hsa_ros2/config/robots/$FRAMES.yaml -p execute:=true -p max_pos_speed:=0.1 -p spacemouse.operator_facing:=$FACING -p wrist.enabled:=true -p start_held:=true"
CLIENT_CAMERA=""; [ "$TELEOP" = 1 ] && CLIENT_CAMERA=" camera:=false"
# With the teleop left running, the client line parks it first (/hsa/teleop_hold true: it publishes nothing, arm or
# wrist) and releases it when the client exits (^C), so the puck takes over from the arm's pose without a restart.
HOLD_TELEOP=""; RESUME_TELEOP=""
if [ "$TELEOP" = 1 ]; then
  HOLD_TELEOP='timeout 6 ros2 topic pub -t 3 -r 5 -w 1 /hsa/teleop_hold std_msgs/msg/Bool "{data: true}" >/dev/null 2>&1; '
  RESUME_TELEOP='; timeout 6 ros2 topic pub -t 3 -r 5 -w 1 /hsa/teleop_hold std_msgs/msg/Bool "{data: false}" >/dev/null 2>&1'
fi
# SCENE=1: the RealSense side view runs too (not sent to the policy; its /compressed stream goes into the trial bag).
SCENE="${SCENE:-0}"
SCENE_CMD="ros2 launch hsa_ros2 realsense.launch.xml name:=scene_cam topic:=/scene_cam/color"
CLIENT="${HOLD_TELEOP}ros2 launch hsa_ros2 inference.launch.xml robot:=$ROBOT frames:=$FRAMES camera_type:=$CAMERA exposure:=$EXPOSURE white_balance:=$WHITE_BALANCE saturation:=$SATURATION blue_gain:=$BLUE_GAIN inference_server_url:=$INFERENCE_URL execute_motion:=$EXECUTE_MOTION max_image_age_s:=$MAX_IMAGE_AGE_S send_wrench:=true wrench_topic:=$WRENCH_TOPIC$WRIST_FLAGS$CLIENT_CAMERA${RESUME_TELEOP}"
# Numbered when it runs, so Up + Enter after a ^C opens the next r_NN.
BAG_CMD="n=1; while [ -e $EVAL/bags/r_\$(printf %02d \$n) ]; do n=\$((n + 1)); done; ros2_ws/src/hsa_ros2/scripts/record_rollout.sh $EVAL/bags/r_\$(printf %02d \$n)"
HOME_CMD='ros2 service call /polyumi/home std_srvs/srv/Trigger "{}"'
LEDGER="ros2 run hsa_ros2 rollout_ledger --ros-args -p ledger:=$REPO_DIR/$EVAL/ledger.csv -p checkpoint:=$CKPT_LABEL -p condition:=$CONDITION -p wrench_topic:=$WRENCH_TOPIC"
# modprobe first: the candleLight enumerates on USB without gs_usb loaded, and then there is no can0 to bring up.
WRIST_LAUNCH="sudo modprobe gs_usb && sudo ip link set can0 up type can bitrate 500000 && sudo ip link set can0 txqueuelen 1000; ros2 launch wrist_control wrist_control.launch.py show_window:=false video_device:=$WRIST_CAM"
WRIST_GUI="ros2 run wrist_control joint_commander_gui"
WRIST_CHECK="ros2 topic hz /hsa/wrist/state /platform_pose /tracking_cam/image_raw"
# The policy's stiffness output drives the wrist through wrist_level_applier (python -m: no console script yet).
# APPLY=0 keeps the wrist at its GUI setting (the level-frozen conditions: set it in the joint GUI, Publishing off).
APPLY="${APPLY:-1}"
APPLIER="python3 -m hsa_ros2.wrist_level_applier --ros-args --params-file ros2_ws/src/hsa_ros2/config/wrist_applier.yaml -p log_path:=$REPO_DIR/$EVAL/wrist_switches.jsonl"
if [ "$ARDUCAM" = 0 ]; then
  WRIST_LAUNCH="${WRIST_LAUNCH/ video_device:=$WRIST_CAM/ camera:=false}"
  WRIST_CHECK="ros2 topic hz /hsa/wrist/state"
fi
PLOT_LAST="ros2_ws/src/hsa_ros2/scripts/plot_rollout.py \$(ls -td $EVAL/bags/r_* | head -1)"
PLOT_OUTCOMES="ros2_ws/src/hsa_ros2/scripts/plot_outcomes.py $EVAL/ledger.csv --out $EVAL/figures"
THROTTLE="ros2 run topic_tools throttle messages $WRENCH_SRC 100 $WRENCH_TOPIC"

new_window() {  # $1 = window name; prints three pane IDs
  local a b c
  a="$(tmux new-window -t "$SESSION:" -n "$1" -P -F '#{pane_id}' -c "$REPO_DIR")"
  pin_size "$a"
  b="$(tmux split-window -t "$a" -h -P -F '#{pane_id}' -c "$REPO_DIR")"
  c="$(tmux split-window -t "$b" -v -P -F '#{pane_id}' -c "$REPO_DIR")"
  tmux set-option -w -t "$a" pane-border-status top
  echo "$a $b $c"
}
Q_PANE=(); Q_CMD=(); Q_MODE=()
pane() {  # $1 = pane, $2 = title, $3 = command, $4 = run|pretype
  tmux select-pane -t "$1" -T "$2"
  tmux send-keys -t "$1" "$ENV" C-m
  Q_PANE+=("$1"); Q_CMD+=("$3"); Q_MODE+=("$4")
}
type_commands() {
  sleep "${SHELL_SETTLE_S:-3}"
  for i in "${!Q_PANE[@]}"; do
    [ -n "${Q_CMD[i]}" ] || continue
    [ "$i" -gt 0 ] && [ "${Q_PANE[i]}" = "${Q_PANE[i-1]}" ] && sleep 1
    if [ "${Q_MODE[i]}" = run ]; then tmux send-keys -t "${Q_PANE[i]}" "${Q_CMD[i]}" C-m
    else tmux send-keys -t "${Q_PANE[i]}" "${Q_CMD[i]}"; fi
  done
}

# Build every window at a fixed size: with window-size latest a detached session takes the size of the last
# active client (a short VS Code panel gives 3 rows: "no space for new pane"). Unpinned before attach.
pin_size() { tmux set-option -w -t "$1" window-size manual \; resize-window -t "$1" -x 240 -y 64; }
tmux new-session -d -s "$SESSION" -n _init -c "$REPO_DIR"
tmux set-option -t "$SESSION" mouse on
tmux set-option -t "$SESSION" status-right ''
tmux set-option -g history-limit "${HISTORY_LIMIT:-50000}"
[ "$WRIST" = 1 ] && read -r P_WRIST P_GUI P_WCHECK < <(new_window wrist)
[ "$WRIST" = 1 ] && [ "$APPLY" = 1 ] && P_APPLIER="$(tmux split-window -t "$P_WCHECK" -v -P -F '#{pane_id}' -c "$REPO_DIR")"
read -r P_CLIENT P_BAG P_HOME < <(new_window trial)
[ "$SCENE" = 1 ] && P_SCENE="$(tmux split-window -t "$P_HOME" -v -P -F '#{pane_id}' -c "$REPO_DIR")"
read -r P_LEDGER P_CHECK P_L_SHELL < <(new_window ledger)
read -r P_PLOT P_OUTCOMES P_SHELL < <(new_window post)
[ "$TELEOP" = 1 ] && read -r P_CAM P_VIEW P_TELEOP < <(new_window reposition)
tmux kill-window -t "$SESSION:_init"
tmux move-window -r -t "$SESSION:"

if [ "$WRIST" = 1 ]; then
  pane "$P_WRIST" "wrist stack" "$WRIST_LAUNCH" pretype
  pane "$P_GUI" "joint gui" "$WRIST_GUI" pretype
  pane "$P_WCHECK" "wrist topics" "$WRIST_CHECK" pretype
  [ "$APPLY" = 1 ] && pane "$P_APPLIER" "wrist level applier" "$APPLIER" run
fi
pane "$P_CLIENT" "policy client" "$CLIENT" pretype
pane "$P_BAG" "trial bag" "$BAG_CMD" pretype
pane "$P_HOME" home "$HOME_CMD" pretype
[ "$SCENE" = 1 ] && pane "$P_SCENE" "scene camera (RealSense)" "$SCENE_CMD" run
pane "$P_LEDGER" "ledger" "$LEDGER" run
pane "$P_CHECK" "wrench 100 Hz" "$THROTTLE" run
pane "$P_L_SHELL" shell "" pretype
pane "$P_PLOT" "plot newest bag" "$PLOT_LAST" pretype
pane "$P_OUTCOMES" "outcomes" "$PLOT_OUTCOMES" pretype
pane "$P_SHELL" shell "cat $EVAL/ledger.csv" pretype
if [ "$TELEOP" = 1 ]; then
  pane "$P_CAM" "tip camera" "$CAMERA_CMD" run
  pane "$P_VIEW" "viewer (tip cam + force)" "$VIEWER_CMD" run
  pane "$P_TELEOP" "teleop (ONLY while the client is stopped)" "$TELEOP_CMD" pretype
fi
type_commands

if [ "$WRIST" = 1 ]; then
  tmux select-window -t "$SESSION:wrist"; tmux select-pane -t "$P_WRIST"
else
  tmux select-window -t "$SESSION:trial"; tmux select-pane -t "$P_HOME"
fi

mkdir -p "$EVAL" && {
  echo "$(date '+%F %T') checkpoint=$CKPT_LABEL data=$DATA condition=$CONDITION server=$INFERENCE_URL camera=$CAMERA exposure=$EXPOSURE white_balance=$WHITE_BALANCE saturation=$SATURATION blue_gain=$BLUE_GAIN wrist=$WRIST arducam=$ARDUCAM apply=$APPLY teleop=$TELEOP scene=$SCENE facing=$FACING execute_motion=$EXECUTE_MOTION"
} >> "$EVAL/session_settings.txt"

cat <<EOF

Session '$SESSION' is up: checkpoint $CKPT_LABEL, $EVAL ($DONE trials in the ledger), server $INFERENCE_URL ($INFERENCE_STATE).
  camera0: $CAMERA$([ "$CAMERA" = ee_cam ] && echo " exposure=$EXPOSURE white_balance=$WHITE_BALANCE saturation=$SATURATION blue_gain=$BLUE_GAIN") ($CAMERA_FROM)
  ledger condition: $CONDITION (CONDITION= to override); settings of this launch appended to $EVAL/session_settings.txt
$([ "$WRIST" = 1 ] && echo "  wrist:   wrist stack: Enter (sudo password) | joint gui: Enter -> Enable, set the start level, then Publishing OFF (on = fights the applier: buzzing) | topics: Enter")
  trial:   policy client: Enter per trial (execute_motion:=$EXECUTE_MOTION on the line) | trial bag: Enter per trial | home: Enter (MOVES THE ARM)
  ledger:  rollout_ledger running: s success, f failure, p placement, u undo, q quit | wrench throttle running | shell
  post:    plot newest bag | outcomes figure + success rate | shell
Per trial: home -> bag (Up+Enter) -> client (Up+Enter) -> watch -> s / f -> ^C client -> ^C bag -> home.
$([ "$TELEOP" = 1 ] && echo "  reposition: tip camera + viewer running; teleop pre-typed: it starts PARKED: press r in its pane to drive the puck; the client line parks it again while the policy runs and releases it on ^C.")
A dry run first: edit the client line to execute_motion:=false and watch /polyumi/target_poses_preview.

tmux: C-b n/p window, C-b o next pane, C-b z zoom, C-b d detach. Stop: ./rollout_session.sh --kill

EOF
for w in $(tmux list-windows -t "$SESSION" -F '#{window_id}'); do tmux set-option -wu -t "$w" window-size; done
attach
