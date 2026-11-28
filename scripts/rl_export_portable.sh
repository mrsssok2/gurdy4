#!/usr/bin/env bash
# Export a Colab run's SB3 checkpoints WITHOUT the numpy-2 image (rl/portable_ckpt.py: weights from policy.pth, observation
# statistics by a restricted unpickler, SB3 policy rebuilt in this image's sb3 for the reference actions):
#   scripts/rl_export_portable.sh <run dir under the repo>      -> <run dir>/export/ckpt_*/
# gurdy2/rl:cpu (read-only, docker run --rm), under the shared GPU lock.
set -euo pipefail
cd "$(dirname "$0")/.."
RD="$1"; [ -f "$RD/checkpoints/latest.zip" ] || { echo "no $RD/checkpoints/latest.zip"; exit 2; }
REL=$(realpath --relative-to="$PWD" "$RD"); case "$REL" in ..*) echo "run dir must be under the repo"; exit 2;; esac
source scripts/lib_gpu_lock.sh
gurdy4_gpu_lock rl_export_portable
docker run --rm --init --name gurdy4_rl_export --memory 4g -v "$PWD":/w -w /w -e MUJOCO_GL=osmesa gurdy2/rl:cpu \
  python3 rl/portable_ckpt.py --run "$REL"
