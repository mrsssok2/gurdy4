#!/usr/bin/env bash
# GUI screenshots -> GIF (host venv, Pillow; no Docker, no GPU).
#   scripts/make_gif.sh results/viewing_only/claw_frames docs/media/claw_mission.gif [--fps 5] [--width 640] [--every 1]
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
PY="${PY:-$ROOT/.venv/bin/python}"; [ -x "$PY" ] || PY=python3
exec "$PY" "$ROOT/scripts/make_gif.py" "$@"
