#!/usr/bin/env bash
# RL walking training (MuJoCo + PPO) under the shared GPU lock ~/projects/.gpu_lock for the whole run (waits on it;
# refuses if it does not exist).
#   scripts/rl_train.sh <name> <reward v1..v5> <minutes>
#       a laptop run of rl/train.py in the gurdy2/rl:cpu image (read-only use)
#   scripts/rl_train.sh --resume <Drive download: zip or folder of runs/v5> <minutes> [name]
#       continues a Colab RL v5 run on the laptop with the SAME script (rl/kaggle/train_kaggle.py): same step counter,
#       10 envs, minibatch = rollout / 4, a checkpoint + export every 15 min. Needs the numpy-2 image gurdy4/rl:np2
#       (scripts/build_rl_np2_image.sh): the Colab checkpoints hold numpy-2 pickles. Output: rl/runs/<name>/; to go back
#       to Colab, upload that folder's contents to MyDrive/gurdy4/runs/v5/ (the notebook resumes from latest.zip there).
set -euo pipefail
cd "$(dirname "$0")/.."
source scripts/lib_gpu_lock.sh
if [ "${1:-}" = "--resume" ]; then
  SRC="$2"; MIN="${3:-60}"; NAME="${4:-colab_v5_resume}"
  docker image inspect gurdy4/rl:np2 >/dev/null 2>&1 || { echo "REFUSED: image gurdy4/rl:np2 missing: scripts/build_rl_np2_image.sh"; exit 3; }
  [ -f "$SRC" ] && { T=$(mktemp -d); python3 -c "import zipfile,sys; zipfile.ZipFile(sys.argv[1]).extractall(sys.argv[2])" "$SRC" "$T"; SRC="$T"; }
  CK=$(find "$SRC" -path '*checkpoints/latest.zip' | head -1); [ -n "$CK" ] || { echo "no checkpoints/latest.zip in $2"; exit 2; }
  mkdir -p "rl/runs/$NAME/_resume_src"; cp -r "$(dirname "$(dirname "$CK")")"/. "rl/runs/$NAME/_resume_src/"
  CFG="rl/runs/$NAME/_resume_src/config.json"
  CRAWL=$(python3 -c "import json;print(json.load(open('$CFG')).get('crawl','gentle'))")
  TOTAL=$(python3 -c "import json;print(json.load(open('$CFG')).get('total_steps',30000000))")
  REWARD=$(python3 -c "import json;print(json.load(open('$CFG')).get('reward','v5'))")
  gurdy4_gpu_lock "rl_train:$NAME"
  docker run --rm --init --name gurdy4_rl --memory 6g --shm-size 1g -v "$PWD":/w -w /w -e MUJOCO_GL=osmesa gurdy4/rl:np2 \
    python3 rl/kaggle/train_kaggle.py --out "rl/runs/$NAME" --resume "rl/runs/$NAME/_resume_src" --reward "$REWARD" \
      --crawl "$CRAWL" --total-steps "$TOTAL" --envs 10 --ckpt-min 15 --print-min 3 --max-minutes "$MIN" 2>&1 | tee -a "rl/runs/$NAME/train.log"
  exit "${PIPESTATUS[0]}"
fi
NAME="$1"; REWARD="${2:-v4}"; MIN="${3:-60}"
gurdy4_gpu_lock "rl_train:$NAME"
DL=$(( $(date +%s) + 60 * MIN ))
mkdir -p "rl/runs/$NAME"
docker run --rm --init --name gurdy4_rl --memory 6g --shm-size 1g -v "$PWD":/w -w /w -e MUJOCO_GL=osmesa gurdy2/rl:cpu \
  python3 rl/train.py --name "$NAME" --reward "$REWARD" --deadline "$DL" --envs 10 --ckpt-min 15 2>&1 | tee "rl/runs/$NAME/train.log"
