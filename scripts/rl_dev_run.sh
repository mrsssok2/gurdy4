#!/usr/bin/env bash
# RL v6 laptop DEV run (rule 1: one short run), ONE command, under the shared GPU lock for the whole run:
#   scripts/rl_dev_run.sh <name> <train minutes> [checkpoint minutes]
# gurdy2/rl:cpu (read-only, docker run --rm), 10 envs:
#   1. the training script's smoke test (env + short train + resume + export), with reward v6;
#   2. training: reward v6, residual over gentle25, checkpoint + numpy-free export every <ckpt> min, stop at the budget;
#   3. eval of EVERY exported checkpoint (rl/eval.py --pick --exports: the per-gait-cycle tracking error over the 6
#      scenarios + falls), full eval + GIF of the best one.
# Refuses to start if it cannot end by DEADLINE_UTC (HH:MM, default 17:15 = 22:45 IST) with the estimate below.
set -euo pipefail
cd "$(dirname "$0")/.."
NAME="$1"; MIN="${2:-35}"; CK="${3:-6}"
EST=$(( MIN + 5 + 12 ))                                    # smoke ~5 min + eval ~1-1.5 min per checkpoint
DL=$(date -u -d "today ${DEADLINE_UTC:-17:15}" +%s)
if [ $(( $(date -u +%s) + EST * 60 )) -gt "$DL" ]; then
  echo "REFUSED: ${EST} min would end after ${DEADLINE_UTC:-17:15} UTC"; exit 3
fi
AVAIL=$(free -m | awk '/^Mem:/ {print $7}'); [ "$AVAIL" -ge 3000 ] || { echo "REFUSED: ${AVAIL} MB available"; exit 3; }
OUT="rl/runs/$NAME"; mkdir -p "$OUT"
source scripts/lib_gpu_lock.sh
gurdy4_gpu_lock "rl_dev_run:$NAME"
docker run --rm --init --name gurdy4_rl_dev --memory 6g --shm-size 1g -v "$PWD":/w -w /w -e MUJOCO_GL=osmesa gurdy2/rl:cpu bash -c "
  set -e
  python3 rl/kaggle/train_kaggle.py --smoke --reward v6 --crawl gentle25 --out /tmp/smoke
  python3 rl/kaggle/train_kaggle.py --reward v6 --crawl gentle25 --envs 10 --ckpt-min $CK --print-min 3 \
    --max-minutes $MIN --total-steps 30000000 --out $OUT
  python3 rl/eval.py --run $NAME --pick --exports --gif" 2>&1 | tee "$OUT/dev_run.log"
exit "${PIPESTATUS[0]}"
