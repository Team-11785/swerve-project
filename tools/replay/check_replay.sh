#!/usr/bin/env bash
# End-to-end replay check: drive the sim with the [replay] plan, replay its log, and compare.
#
# Usage: tools/replay/check_replay.sh            run sim + drive + replay + compare
#        tools/replay/check_replay.sh LOG.wpilog replay and compare an existing log (e.g. a real one)
set -euo pipefail
LOG_ARGS=()
[[ $# -ge 1 ]] && LOG_ARGS=(--log "$(realpath "$1")")
exec "$(dirname "$0")/../starforge.sh" replay-check "${LOG_ARGS[@]}"
