#!/usr/bin/env bash
# Create the host venv for offline tests (mocks, description checks). No ROS, no Docker, no GPU.
set -euo pipefail
cd "$(dirname "$0")/.."
python3 -m venv .venv
.venv/bin/pip install -q -r requirements/host.txt
echo "venv ready: .venv/bin/python -m pytest -q"
