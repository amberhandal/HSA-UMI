# shellcheck shell=sh
# handell (Amber's dev laptop): its link to the HSA lab's Franka station. Sourced by
# setup_franka_env.sh when `hostname -s` is handell. `:=` throughout, so an exported override wins.
#
# The station is an NU-MSR Franka workstation (https://nu-msr.github.io): br0 = 192.168.18.1
# leases 192.168.18.0/24, names the laptop from its lease, points the station's chrony at it and
# default-routes the station through it (franka_route.sh). All of that keys off the DHCP LEASE, so
# this laptop must keep taking one -- a manual static IP breaks the hostname, the clock source and
# the route -- and the existing DHCP profile is named below so setup_franka_env.sh reuses it.
# Measured 2026-09-28: 1 Gbit, 0.4 ms RTT to the station.
#
# HSA_ROBOT=fr3 (this laptop cabled to the FR3's NUC instead): the else branch below finds the NUC link's
# interface; setup_franka_env.sh supplies the rest (10.0.0.1, CycloneDDS).
if [ "${HSA_ROBOT:-fer}" = fer ]; then
  # The cable may be in the built-in port (enp0s31f6) or a USB adapter (enx...) and the address is a
  # lease, so both are read off the live routing table at source time rather than pinned.
  _hsa_route="$(ip -o route get 192.168.18.1 2>/dev/null)"
  _hsa_iface="$(printf '%s' "$_hsa_route" | sed -n 's/.* dev \([^ ]*\).*/\1/p')"
  _hsa_self="$(printf '%s' "$_hsa_route" | sed -n 's/.* src \([^ ]*\).*/\1/p')"
  if [ -z "$_hsa_iface" ] || printf '%s' "$_hsa_route" | grep -q '^default\|via'; then
    echo "[env.handell] WARNING: no direct route to the station (192.168.18.1) -- is the cable in? Falling back to enp0s31f6." >&2
    _hsa_iface="${_hsa_iface:-enp0s31f6}"; _hsa_self="${_hsa_self:-192.168.18.62}"
  fi
  : "${FR3_IFACE:=$_hsa_iface}"
  : "${FR3_SELF_IP:=${_hsa_self}/24}"
  # The DHCP profile owning the live interface, so setup_franka_env.sh finds it "already active".
  : "${FR3_NM_PROFILE:=$(nmcli -t -f NAME,DEVICE connection show --active 2>/dev/null | awk -F: -v d="$FR3_IFACE" '$2==d{print $1; exit}')}"
  : "${FR3_NM_PROFILE:=Wired connection 1}"
  # CycloneDDS: the interface name is baked into the config, so write one for today's interface.
  _hsa_dds_dir="${XDG_STATE_HOME:-$HOME/.local/state}/hsa"; mkdir -p "$_hsa_dds_dir"
  sed -e "s/enp0s31f6/${FR3_IFACE}/" -e "s#192.168.18.62#${_hsa_self}#" \
    "${POLYUMI_ROOT}/ros2_ws/config/cyclonedds_handell.xml" > "${_hsa_dds_dir}/cyclonedds_handell.xml"
  : "${CYCLONEDDS_CONFIG_FILE:=${_hsa_dds_dir}/cyclonedds_handell.xml}"
  echo "[env.handell] station link: ${FR3_IFACE} ${_hsa_self} (profile '${FR3_NM_PROFILE}'); DDS config ${CYCLONEDDS_CONFIG_FILE}"
  unset _hsa_route _hsa_iface _hsa_self _hsa_dds_dir
else
  # The NUC link (10.0.0.1 here, 10.0.0.2 the NUC) runs in the built-in port (profile fr3-link) or a USB adapter
  # (fr3-link-usb): take the interface and its active profile from the route to the NUC, and pin CycloneDDS to it.
  _hsa_route="$(ip -o route get 10.0.0.2 2>/dev/null)"
  _hsa_iface="$(printf '%s' "$_hsa_route" | sed -n 's/.* dev \([^ ]*\).*/\1/p')"
  if [ -z "$_hsa_iface" ] || printf '%s' "$_hsa_route" | grep -q 'via'; then
    echo "[env.handell] WARNING: no direct route to the NUC (10.0.0.2) -- cable in, fr3-link(-usb) up? Falling back to enp0s31f6." >&2
    _hsa_iface=enp0s31f6
  fi
  : "${FR3_IFACE:=$_hsa_iface}"
  : "${FR3_NM_PROFILE:=$(nmcli -t -f NAME,DEVICE connection show --active 2>/dev/null | awk -F: -v d="$FR3_IFACE" '$2==d{print $1; exit}')}"
  : "${FR3_NM_PROFILE:=fr3-link}"
  _hsa_dds_dir="${XDG_STATE_HOME:-$HOME/.local/state}/hsa"; mkdir -p "$_hsa_dds_dir"
  sed -e "s/enp0s31f6/${FR3_IFACE}/" "${POLYUMI_ROOT}/ros2_ws/config/cyclonedds_laptop.xml" \
    > "${_hsa_dds_dir}/cyclonedds_laptop.xml"
  : "${CYCLONEDDS_CONFIG_FILE:=${_hsa_dds_dir}/cyclonedds_laptop.xml}"
  echo "[env.handell] NUC link: ${FR3_IFACE} (profile '${FR3_NM_PROFILE}'); DDS config ${CYCLONEDDS_CONFIG_FILE}"
  unset _hsa_route _hsa_iface _hsa_dds_dir
fi
# The GPU server that serves policies (tools/gpu_tunnel.sh, rollout_session.sh) and trains: an ssh alias or host
# name from ~/.ssh/config. On a new laptop point this at that machine's alias (the guide uses `gpu`).
: "${HSA_GPU_HOST:=lamb.mech.northwestern.edu}"; export HSA_GPU_HOST

# franka_description for Foxglove's URDF panel: this laptop has franka_ros2 v0.1.15 built here.
: "${FRANKA_DESCRIPTION_WS:=${HOME}/ws/franka/install}"

# FastDDS on both sides: the station has no rmw_cyclonedds_cpp (nor internet to install it), and on
# one L2 subnet FastDDS needs no config file. nuc/station_env.sh reads the same variable.
if [ "${HSA_ROBOT:-fer}" = fer ]; then : "${HSA_DDS:=fastdds}"; fi

# foxglove_msgs (policy_client_node imports it) is built in an overlay here, not installed from apt.
# Sourced before setup_franka_env.sh adds ROS and this repo's workspace, so it sits between the two.
# Drop this once `sudo apt install ros-kilted-foxglove-msgs` is done.
if [ -f "${HOME}/ros2_overlay_ws/install/setup.bash" ] && ! ros2 pkg prefix foxglove_msgs >/dev/null 2>&1; then
  _hsa_pwd="$PWD"; cd "${HOME}/ros2_overlay_ws/install" && . ./setup.bash; cd "$_hsa_pwd"; unset _hsa_pwd
fi

# The HSA wrist stack (ODrive CAN, baseplate camera, hsa_wrist_msgs) is a separate colcon workspace on this
# laptop. Overlay it in every terminal so `ros2 launch wrist_control ...` works and the recorder can import
# hsa_wrist_msgs (wrist.enabled). HSA_WRIST_WS='' skips it.
: "${HSA_WRIST_WS:=${HOME}/hsa-ws/wrist_control/odrive_ros_ws}"
if [ -n "${HSA_WRIST_WS}" ] && [ -f "${HSA_WRIST_WS}/install/setup.bash" ]; then
  case ":${AMENT_PREFIX_PATH:-}:" in
    *":${HSA_WRIST_WS}/install/"*) ;;
    *) _hsa_pwd="$PWD"; cd "${HSA_WRIST_WS}/install" && . ./setup.bash; cd "$_hsa_pwd"; unset _hsa_pwd
       echo "[env.handell] wrist workspace: ${HSA_WRIST_WS}/install" ;;
  esac
fi
