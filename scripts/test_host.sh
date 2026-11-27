#!/usr/bin/env bash
# All offline tests + the description report (seconds). Run before every commit.
set -euo pipefail
cd "$(dirname "$0")/.."
.venv/bin/python -m pytest -q
.venv/bin/python scripts/check_description.py > /dev/null && echo "description checks: pass"
