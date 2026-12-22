#!/usr/bin/env bash
# Manual flight with Gazebo GUI: SITL firmware + espfc_quad world + joystick bridge (sim/tools/rc_bridge.py)
# usage: bin/sim-rc.sh [rc_bridge.py args, e.g. --preset radiomaster -v], see bin/rc.sh --list
# Ctrl+C stops everything. Requires: pio run -e sitl, bin/sim-build.sh, joystick plugged in
set -e
cd "$(dirname "$0")/.."
FC=.pio/build/sitl/program
LOG=$(mktemp)
[[ -x "$FC" ]] || { echo "$FC not found, run: pio run -e sitl" >&2; exit 1; }
[[ -e sim/plugin/build/libEspFcSitlPlugin.so ]] || { echo "plugin not built, run: bin/sim-build.sh" >&2; exit 1; }

PIDS=()
cleanup() {
  trap - EXIT INT TERM
  for p in "${PIDS[@]}"; do kill "$p" 2>/dev/null || true; done
  docker ps -q --filter ancestor=espfc-sim | xargs -r docker stop >/dev/null 2>&1 || true
  rm -f "$LOG"
}
trap cleanup EXIT INT TERM

SIM_FOLLOW=espfc_quad bin/sim.sh espfc_quad.sdf >"$LOG" 2>&1 &
PIDS+=($!)
echo "waiting for Gazebo..."
until grep -q "EspFcSitlPlugin attached" "$LOG"; do
  kill -0 "${PIDS[0]}" 2>/dev/null || { cat "$LOG" >&2; exit 1; }
  sleep 0.5
done
sleep 3

# firmware starts right before RC, otherwise it enters rescue config mode after 30 s without RC
$FC --cli sim/config/sitl.cli >/dev/null 2>&1 &
PIDS+=($!)
sleep 1
echo "joystick bridge running, aux1 = arm, aux2 = angle, Ctrl+C to stop"
bin/rc.sh "$@" || echo "joystick bridge exited with an error, stopping" >&2
