#!/usr/bin/env bash
set -euo pipefail
if [ $# -lt 1 ]; then
  set -- "nano_cup_to_drawer_status"
fi
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SCRIPT="$HERE/scripts/octos_tool.py"

if [ -d "/dev/serial/by-id" ]; then
  export NANO_LOCAL_EXEC=1
fi
export PYTHONDONTWRITEBYTECODE=1

if [ -n "${NANO_SKILL_PYTHON:-}" ] && [ -x "$NANO_SKILL_PYTHON" ]; then
  exec "$NANO_SKILL_PYTHON" -B "$SCRIPT" "$1"
fi
for cand in \
  "/home/HwHiAiUser/.conda/envs/gosim/bin/python" \
  "$HERE/.venv/bin/python" \
  "$HERE/../.venv/bin/python" \
  "$HERE/../../.venv/bin/python"; do
  if [ -x "$cand" ]; then
    exec "$cand" -B "$SCRIPT" "$1"
  fi
done
if command -v python3 >/dev/null 2>&1; then
  exec python3 -B "$SCRIPT" "$1"
fi
exec python -B "$SCRIPT" "$1"
