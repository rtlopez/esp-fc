#!/usr/bin/env bash
# Run Gazebo in Docker with GUI, usage: bin/sim.sh [gz sim args], default: quadcopter.sdf
set -e
cd "$(dirname "$0")/.."
export HOST_UID=$(id -u) HOST_GID=$(id -g)
export VIDEO_GID=$(getent group video | cut -d: -f3)
export RENDER_GID=$(getent group render | cut -d: -f3)
export INPUT_GID=$(getent group input | cut -d: -f3)
export XAUTHORITY=${XAUTHORITY:-$HOME/.Xauthority}
[ -e "$XAUTHORITY" ] || { echo "XAUTHORITY not found: $XAUTHORITY" >&2; exit 1; }
docker compose --profile sim build sim
exec docker compose --profile sim run --rm sim gz sim -v3 -r "${@:-quadcopter.sdf}"
