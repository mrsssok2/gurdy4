#!/usr/bin/env bash
# Version-clash guard: load an exported policy INSIDE the ROS 2 Jazzy image (gurdy2/ros:jazzy, numpy 1.26, no SB3 / torch)
# and check its actions match the SB3 policy's (reference pairs stored at export time) within 1e-5, on every backend
# available there (numpy, pure Python; onnxruntime if installed).
#   scripts/test_policy_ros_image.sh [export dir]     (default: the newest rl/runs/*/export/ckpt_*/)
# Under the shared GPU lock (waits). Exit 0 PASS, 1 FAIL, 2 nothing to test.
set -euo pipefail
cd "$(dirname "$0")/.."
E="${1:-$(ls -td rl/runs/*/export/ckpt_*/ 2>/dev/null | head -1)}"
[ -n "$E" ] && [ -f "$E/policy.json" ] || { echo "no exported policy (rl/runs/*/export/ckpt_*/policy.json)"; exit 2; }
source scripts/lib_gpu_lock.sh
gurdy4_gpu_lock test_policy_ros_image
docker run --rm --init --name gurdy4_policy_check --memory 2g -v "$PWD":/home/ubuntu/gurdy4:ro -w /home/ubuntu/gurdy4 \
  gurdy2/ros:jazzy python3 rl/policy_runtime.py --check "$E" --backend all --tol 1e-5
