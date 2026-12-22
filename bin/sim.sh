#!/usr/bin/env bash
# Run Gazebo in Docker with GUI, usage: bin/sim.sh [gz sim args], default: quadcopter.sdf
# SIM_FOLLOW=<model> makes the GUI camera follow the model from the start, SIM_FOLLOW_OFFSET="x y z" (default "-4 0 2")
set -e
cd "$(dirname "$0")/.."
export HOST_UID=$(id -u) HOST_GID=$(id -g)
export VIDEO_GID=$(getent group video | cut -d: -f3)
export RENDER_GID=$(getent group render | cut -d: -f3)
export INPUT_GID=$(getent group input | cut -d: -f3)
export XAUTHORITY=${XAUTHORITY:-$HOME/.Xauthority}
[[ -e "$XAUTHORITY" ]] || { echo "XAUTHORITY not found: $XAUTHORITY" >&2; exit 1; }
docker compose --profile sim build sim
if [[ -n "$SIM_FOLLOW" ]]; then
  read -r FX FY FZ <<<"${SIM_FOLLOW_OFFSET:--4 0 2}"
  # the CameraTracking service appears once the GUI is up, retry until it answers
  docker compose --profile sim run --rm -T sim sh -c "
    for i in \$(seq 60); do
      gz service -s /gui/follow --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --timeout 1000 \
        --req 'data: \"$SIM_FOLLOW\"' 2>/dev/null | grep -q true && break
      sleep 1
    done
    gz service -s /gui/follow/offset --reqtype gz.msgs.Vector3d --reptype gz.msgs.Boolean --timeout 3000 \
      --req 'x: $FX, y: $FY, z: $FZ' >/dev/null 2>&1" >/dev/null 2>&1 &
fi
exec docker compose --profile sim run --rm sim gz sim -v3 -r --gui-config /sim/config/gui.config "${@:-quadcopter.sdf}"
