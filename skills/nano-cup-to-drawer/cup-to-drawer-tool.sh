#!/usr/bin/env bash
set -euo pipefail
if [ $# -lt 1 ]; then
  exit 2
fi
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SCRIPT="$HERE/scripts/octos_tool.py"

if [ -n "${NANO_SKILL_PYTHON:-}" ] && [ -x "$NANO_SKILL_PYTHON" ]; then
  exec "$NANO_SKILL_PYTHON" -B "$SCRIPT" "$1"
fi
for cand in "$HERE/.venv/bin/python" "$HERE/../.venv/bin/python" "$HERE/../../.venv/bin/python"; do
  if [ -x "$cand" ]; then
    exec "$cand" -B "$SCRIPT" "$1"
  fi
done
if command -v python3 >/dev/null 2>&1; then
  exec python3 -B "$SCRIPT" "$1"
fi
exec python -B "$SCRIPT" "$1"
