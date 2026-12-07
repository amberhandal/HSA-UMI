#!/usr/bin/env bash
# Keep the policy servers on lamb reachable as localhost:8002-8004 (lamb's ports are not reachable through the VPN).
# Run in its own terminal and leave it; rollout_session.sh's default INFERENCE_URL goes through it (INFERENCE_PORT=800N).
#
#     ./tools/lamb_tunnel.sh                 # 8002 8003 8004
#     PORTS="8002 8005" ./tools/lamb_tunnel.sh
HOST="${LAMB_HOST:-lamb.mech.northwestern.edu}"
PORTS="${PORTS:-8002 8003 8004}"
FWD=""; for p in $PORTS; do FWD="$FWD -L $p:localhost:$p"; done
while true; do
  echo "[lamb_tunnel] $(date '+%T') ssh -N $HOST ($PORTS)"
  # shellcheck disable=SC2086
  ssh -N -o ServerAliveInterval=15 -o ServerAliveCountMax=3 -o ExitOnForwardFailure=yes $FWD "$HOST" || true
  echo "[lamb_tunnel] dropped; reconnecting in 5 s (^C to stop)"; sleep 5
done
