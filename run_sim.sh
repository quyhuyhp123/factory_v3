#!/usr/bin/env bash
# Linux launcher (Isaac Sim python.sh). Flags go straight to scripts/run_factory_g1.py:
#   bash run_sim.sh --factory v2 --agent-bridge --headless
#   bash run_sim.sh --factory v2 --agent-bridge --agent-bridge-port 8766
#   bash run_sim.sh --self-test --headless
# Isaac Sim location: ISAAC_SIM_ROOT (default ~/isaacsim).
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ISAAC_SIM_ROOT="${ISAAC_SIM_ROOT:-$HOME/isaacsim}"
LAUNCHER="$ISAAC_SIM_ROOT/python.sh"
if [[ ! -f "$LAUNCHER" ]]; then
  echo "Missing Isaac launcher: $LAUNCHER. Set ISAAC_SIM_ROOT=<Isaac Sim folder>." >&2
  exit 1
fi
mkdir -p "$ROOT/logs"
LOG="$ROOT/logs/factory_g1_$(date +%Y%m%d_%H%M%S).log"
echo "Starting G1 simulation. Log: $LOG"
cd "$ROOT"
set +e
bash "$LAUNCHER" "$ROOT/scripts/run_factory_g1.py" --no-ros-env "$@" 2>&1 | tee "$LOG"
code=${PIPESTATUS[0]}
set -e
if grep -q '^CONTROLLER_UNAVAILABLE ' "$LOG"; then
  echo "Controller unavailable. See $LOG" >&2; exit 2
fi
if [[ $code -ne 0 ]] || ! grep -q '^FACTORY_FINISHED ' "$LOG"; then
  echo "Simulation failed/crashed (exit $code). See $LOG" >&2
  exit $(( code ? code : 1 ))
fi
