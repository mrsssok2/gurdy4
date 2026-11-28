#!/usr/bin/env bash
# RL walking training (MuJoCo + PPO, rl/train.py) in the gurdy2/rl:cpu image (read-only use), under the shared GPU lock
# ~/projects/.gpu_lock for the whole run (waits on it; refuses if it does not exist). Replaces the ad-hoc docker runs.
#   scripts/rl_train.sh <name> <reward v1..v4> <minutes>
set -euo pipefail
cd "$(dirname "$0")/.."
NAME="$1"; REWARD="${2:-v4}"; MIN="${3:-60}"
source scripts/lib_gpu_lock.sh
gurdy4_gpu_lock "rl_train:$NAME"
DL=$(( $(date +%s) + 60 * MIN ))
mkdir -p "rl/runs/$NAME"
docker run --rm --init --name gurdy4_rl --memory 6g --shm-size 1g -v "$PWD":/w -w /w -e MUJOCO_GL=osmesa gurdy2/rl:cpu \
  python3 rl/train.py --name "$NAME" --reward "$REWARD" --deadline "$DL" --envs 10 --ckpt-min 15 2>&1 | tee "rl/runs/$NAME/train.log"
