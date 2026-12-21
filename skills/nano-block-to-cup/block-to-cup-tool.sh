#!/usr/bin/env bash
set -euo pipefail
if [ $# -lt 1 ]; then exit 2; fi
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SCRIPT="$DIR/scripts/octos_tool.py"

for CAND in \
    "${NANO_SKILL_PYTHON:-}" \
    "$DIR/.venv/bin/python" \
    "$DIR/../.venv/bin/python" \
    "$DIR/../../.venv/bin/python" \
    "$(command -v python3 || true)" \
    "$(command -v python || true)"; do
    if [ -n "$CAND" ] && [ -x "$CAND" ]; then
        if "$CAND" -c "import cv2, paramiko, onnxruntime" >/dev/null 2>&1; then
            exec "$CAND" -B "$SCRIPT" "$1"
        fi
    fi
done

echo '{"success": false, "output": "Python3 missing required packages (cv2, paramiko, onnxruntime). Run: pip install -r requirements.txt"}'
