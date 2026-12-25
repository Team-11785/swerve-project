#!/usr/bin/env bash
# Runs the Starforge library's `starforge` command from this robot repo's root.
#
# It looks for the command in $STARFORGE_HOME/tools/.venv (STARFORGE_HOME defaults to a starforge
# checkout next to this repo), then on PATH. Set it up once:
#   cd ../starforge/tools && python3 -m venv .venv && .venv/bin/pip install -e .
#
# Usage: tools/starforge.sh COMMAND [ARGS...]     e.g. tools/starforge.sh ds --timeline disabled:2,auto:15
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
STARFORGE_HOME="${STARFORGE_HOME:-$REPO_ROOT/../starforge}"
VENV_COMMAND="$STARFORGE_HOME/tools/.venv/bin/starforge"

cd "$REPO_ROOT"
if [[ -x "$VENV_COMMAND" ]]; then
  exec "$VENV_COMMAND" "$@"
fi
if command -v starforge > /dev/null; then
  exec starforge "$@"
fi
echo "starforge not found in $STARFORGE_HOME/tools/.venv or on PATH; see docs page 5 of the Book of Starforge" >&2
exit 127
