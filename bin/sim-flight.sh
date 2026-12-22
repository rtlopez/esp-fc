#!/usr/bin/env bash
# Closed-loop demo with Gazebo GUI: SITL firmware + espfc_quad world + sim/tools/flight_test.py [scenario]
# usage: bin/sim-flight.sh [scenario file], default: sim/scenarios/hover.fly
# Ctrl+C stops everything. Requires: pio run -e sitl, bin/sim-build.sh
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
python3 -u sim/tools/flight_test.py "$@"
echo "flight test finished, Gazebo is still running, Ctrl+C to stop"
wait "${PIDS[0]}"
