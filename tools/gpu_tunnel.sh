#!/usr/bin/env bash
# Keep the policy servers on the GPU server reachable as localhost:<port> (its ports are usually not reachable
# directly, e.g. through a VPN). Run in its own terminal and leave it; rollout_session.sh's default INFERENCE_URL
# goes through it (INFERENCE_PORT=800N).
#
#     ./tools/gpu_tunnel.sh                  # 8002 8003 8004 on $HSA_GPU_HOST (the `gpu` ssh alias by default)
#     PORTS="8002 8005" ./tools/gpu_tunnel.sh
#     HSA_GPU_HOST=lamb.mech.northwestern.edu ./tools/gpu_tunnel.sh
HOST="${HSA_GPU_HOST:-${LAMB_HOST:-gpu}}"
PORTS="${PORTS:-8002 8003 8004}"
FWD=""; for p in $PORTS; do FWD="$FWD -L $p:localhost:$p"; done
while true; do
  echo "[gpu_tunnel] $(date '+%T') ssh -N $HOST ($PORTS)"
  # shellcheck disable=SC2086
  ssh -N -o ServerAliveInterval=15 -o ServerAliveCountMax=3 -o ExitOnForwardFailure=yes $FWD "$HOST" || true
  echo "[gpu_tunnel] dropped; reconnecting in 5 s (^C to stop)"; sleep 5
done
