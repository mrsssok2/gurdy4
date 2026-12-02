#!/usr/bin/env bash
# RL v7 laptop DEV trial (docs/rl_v7_reward.md steps 1-4), ONE command under the shared GPU lock for the whole run:
#   scripts/rl_v7_trial.sh <name> [train minutes 35] [checkpoint minutes 7]
# gurdy2/rl:cpu (read-only, docker run --rm), 10 envs:
#   1. crawl grid (rl/v7_grid.py --in-env): gentle25 capacity + its error scored INSIDE the training env -> v7_base_grid.json;
#      then gentle and gentle25 re-scored on the re-scoped DEV eval (rl/rescore_crawls.py, rl/dev_eval.py) BEFORE training;
#   2. the trainer's smoke test, then a short v7 env check (reset + steps, terms printed);
#   3. training: reward v7 over gentle25, a numpy-free export every <ckpt> min, stop at the budget;
#   4. eval of every export on the re-scoped DEV eval (--grid) + rl/v7_verdict.py --grid (mean + per-direction guard).
# STOP RULE (user, 2026-12-02, fixed before this run): if the best checkpoint does not beat gentle25 on the re-scoped DEV
# eval with every direction within 10 %, RL gait work stops and "scripted gentle25 is the gait" is the recorded result.
# Refuses to start unless it can END by END_UTC (HH:MM, default 12:35 UTC = 18:05 IST: the humanoid needs the lock).
set -euo pipefail
cd "$(dirname "$0")/.."
NAME="$1"; MIN="${2:-35}"; CK="${3:-7}"
EST=$(( MIN + 8 + 4 + 5 + (MIN / CK) * 2 + 3 ))      # grid (+ in-env) + re-score + smoke + evals + verdict
END=$(date -u -d "today ${END_UTC:-12:35}" +%s)
if [ $(( $(date -u +%s) + EST * 60 )) -gt "$END" ]; then
  echo "REFUSED: about ${EST} min would end after ${END_UTC:-12:35} UTC"; exit 3
fi
AVAIL=$(free -m | awk '/^Mem:/ {print $7}'); [ "$AVAIL" -ge 3000 ] || { echo "REFUSED: ${AVAIL} MB available"; exit 3; }
OUT="rl/runs/$NAME"; mkdir -p "$OUT"
source scripts/lib_gpu_lock.sh
GPU_LOCK_TIMEOUT=$(( END - $(date -u +%s) - EST * 60 )) gurdy4_gpu_lock "rl_v7_trial:$NAME"
echo "$(date -u +%H:%M:%S) lock: $(scripts/gpu_lock.sh status | head -1); estimate ${EST} min"
docker run --rm --init --name gurdy4_rl_v7 --memory 6g --shm-size 1g -v "$PWD":/w -w /w -e MUJOCO_GL=osmesa \
  -e GURDY4_V7_GRID=/w/$OUT/v7_base_grid.json gurdy2/rl:cpu bash -c "
  set -e
  python3 rl/v7_grid.py --in-env --out $OUT/v7_base_grid.json
  python3 rl/rescore_crawls.py --grid $OUT/v7_base_grid.json --out $OUT/crawls_rescored.json
  python3 rl/kaggle/train_kaggle.py --smoke --reward v7 --crawl gentle25 --out /tmp/smoke
  python3 -c 'import sys; sys.path.insert(0, \"rl\"); from walk_env import WalkEnv; import numpy as np
e = WalkEnv(reward=\"v7\", crawl=\"gentle25\"); o, i = e.reset(seed=0); R = 0.0
for k in range(400):
    o, r, term, trunc, info = e.step(np.zeros(12)); R += r
    if term or trunc: o, i = e.reset()
print(\"v7 env check: 400 steps, zero residual, reward sum %.3f, terms %s\" % (R, sorted(info[\"terms\"])))'
  python3 rl/kaggle/train_kaggle.py --reward v7 --crawl gentle25 --envs 10 --ckpt-min $CK --print-min 3 \
    --max-minutes $MIN --total-steps 30000000 --out $OUT
  python3 rl/eval.py --run $NAME --pick --exports --grid $OUT/v7_base_grid.json
  python3 rl/v7_verdict.py --run $NAME --grid $OUT/v7_base_grid.json" 2>&1 | tee "$OUT/trial.log"
RC=${PIPESTATUS[0]}
echo "$(date -u +%H:%M:%S) done rc=$RC; lock released on exit"
exit "$RC"
