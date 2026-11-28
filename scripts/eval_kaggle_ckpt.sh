#!/usr/bin/env bash
# Evaluate a Kaggle RL v5 output locally (rl/kaggle/README.md): <output zip or dir> [run name]
# Under the shared GPU lock; gurdy2/rl:cpu image used read-only (docker run --rm). Writes rl/runs/<run>/eval.md + GIFs and
# the scripted-crawl baselines (rl/runs/scripted_crawl[_gentle]/eval.md), then a comparison table.
set -euo pipefail
cd "$(dirname "$0")/.."
SRC="$1"; RUN="${2:-kaggle_v5_$(date -u +%Y%m%d_%H%M%S)}"
D="rl/runs/$RUN"; mkdir -p "$D"
if [ -f "$SRC" ]; then T=$(mktemp -d); python3 -c "import zipfile,sys; zipfile.ZipFile(sys.argv[1]).extractall(sys.argv[2])" "$SRC" "$T"; SRC="$T"; fi
OUTDIR=$(dirname "$(find "$SRC" -path '*checkpoints/latest.zip' | head -1)")/..
[ -f "$OUTDIR/checkpoints/latest.zip" ] || { echo "no checkpoints/latest.zip in $1"; exit 2; }
cp -r "$OUTDIR/checkpoints" "$D/"; cp "$OUTDIR"/{config.json,progress.csv,state.json} "$D/" 2>/dev/null || true
[ -f "$OUTDIR/baselines.json" ] && cp "$OUTDIR/baselines.json" "$D/"
CRAWL=$(python3 -c "import json;print(json.load(open('$D/config.json')).get('crawl','v1'))")
source scripts/lib_gpu_lock.sh
gurdy4_gpu_lock "eval_kaggle:$RUN"
docker run --rm --init --name gurdy4_rl_eval --memory 6g -v "$PWD":/w -w /w -e MUJOCO_GL=osmesa gurdy2/rl:cpu bash -c "
  python3 rl/eval.py --run $RUN --pick --gif &&
  python3 rl/eval.py --run x --scripted --crawl v1 &&
  python3 rl/eval.py --run x --scripted --crawl gentle &&
  best=\$(python3 -c \"import json;print(json.load(open('rl/runs/$RUN/eval.json'))['ckpt'])\") &&
  python3 rl/compare_gif.py --ckpt rl/runs/$RUN/checkpoints/\$best --out rl/runs/$RUN/compare_scripted_vs_policy.gif"
python3 rl/compare_runs.py "rl/runs/scripted_crawl/eval.json" "rl/runs/scripted_crawl_gentle/eval.json" "$D/eval.json" | tee "$D/comparison.md"
