#!/usr/bin/env bash
# Old name; the tunnel is tools/gpu_tunnel.sh (HSA_GPU_HOST picks the server, `gpu` ssh alias by default).
exec "$(dirname "$0")/gpu_tunnel.sh" "$@"
