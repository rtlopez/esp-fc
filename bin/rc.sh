#!/usr/bin/env bash
# Joystick to SITL bridge in Docker, usage: bin/rc.sh [--list | rc_bridge.py args]
set -e
cd "$(dirname "$0")/.."
export HOST_UID=$(id -u) HOST_GID=$(id -g)
export VIDEO_GID=$(getent group video | cut -d: -f3)
export RENDER_GID=$(getent group render | cut -d: -f3)
export INPUT_GID=$(getent group input | cut -d: -f3)
export XAUTHORITY=${XAUTHORITY:-$HOME/.Xauthority}
exec docker compose --profile sim run --rm sim python3 tools/rc_bridge.py "$@"
