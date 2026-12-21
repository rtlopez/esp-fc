#!/usr/bin/env bash
# Build the Gazebo plugin in Docker, output: sim/plugin/build/libEspFcSitlPlugin.so
set -e
cd "$(dirname "$0")/.."
export HOST_UID=$(id -u) HOST_GID=$(id -g)
docker compose --profile sim build sim
exec docker compose --profile sim run --rm sim bash -c \
  'cmake -S /sim/plugin -B /sim/plugin/build -DESPFC_HAL_INCLUDE=/opt/espfc/include -DCMAKE_BUILD_TYPE=Release && cmake --build /sim/plugin/build -j"$(nproc)"'
