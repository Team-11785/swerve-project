#!/usr/bin/env bash
# Runs the robot sim headless through one plan from tools/starforge-sim.toml and prints the log path.
#
# Usage: tools/sim/run_sim.sh drive [WORK_DIR]
set -euo pipefail
PLAN="$1"
WORK_DIR_ARGS=()
[[ $# -ge 2 ]] && WORK_DIR_ARGS=(--work-dir "$(realpath "$2")")
exec "$(dirname "$0")/../starforge.sh" sim-run "$PLAN" "${WORK_DIR_ARGS[@]}"
