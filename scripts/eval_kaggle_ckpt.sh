#!/usr/bin/env bash
# Evaluate a Colab / Kaggle RL v5 output locally: <downloaded zip or folder> [run name]
# Loads ONLY the numpy-free exports (export/ckpt_*/policy.json + policy.onnx, rl/policy_runtime.py), NEVER the SB3 .zip /
# .pkl files: those hold numpy-2 pickles (Colab: numpy 2.5 / sb3 2.9) and the local images have numpy 1.26. The SB3
# checkpoints are not even copied. Missing exports: make them where numpy 2 is (Colab notebook cell 7, or
# scripts/rl_export.sh <run dir> in the gurdy4/rl:np2 image).
# Under the shared GPU lock; gurdy2/rl:cpu used read-only (docker run --rm). Writes rl/runs/<run>/eval.md + GIFs, the
# scripted-crawl baselines (rl/runs/scripted_crawl[_<preset>]/eval.md), then comparison.md.
set -euo pipefail
cd "$(dirname "$0")/.."
SRC="$1"; RUN="${2:-kaggle_v5_$(date -u +%Y%m%d_%H%M%S)}"
D="rl/runs/$RUN"; mkdir -p "$D"
if [ -f "$SRC" ]; then T=$(mktemp -d); python3 -c "import zipfile,sys; zipfile.ZipFile(sys.argv[1]).extractall(sys.argv[2])" "$SRC" "$T"; SRC="$T"; fi
PJ=$(find "$SRC" -path '*export/ckpt_*/policy.json' | head -1)
if [ -z "$PJ" ]; then
  echo "REFUSED: no exported policies (export/ckpt_*/policy.json) in $1."
  echo "  The SB3 .zip checkpoints are not loaded here (numpy 2 pickles). Export them first:"
  echo "  Colab notebook cell 6 (rl/policy_export.py --run), or scripts/rl_export.sh <downloaded run dir>."
  exit 2
fi
OUTDIR=$(dirname "$(dirname "$(dirname "$PJ")")")
mkdir -p "$D/export"
for e in "$OUTDIR"/export/ckpt_*; do [ -f "$e/policy.json" ] && cp -r "$e" "$D/export/"; done
for f in config.json progress.csv state.json baselines.json; do [ -f "$OUTDIR/$f" ] && cp "$OUTDIR/$f" "$D/"; done
echo "exports: $(ls "$D/export" | wc -l) (SB3 checkpoints not copied)"
source scripts/lib_gpu_lock.sh
gurdy4_gpu_lock "eval_kaggle:$RUN"
docker run --rm --init --name gurdy4_rl_eval --memory 6g -v "$PWD":/w -w /w -e MUJOCO_GL=osmesa gurdy2/rl:cpu bash -c "
  for e in rl/runs/$RUN/export/ckpt_*; do python3 rl/policy_runtime.py --check \$e > /dev/null || { echo \"export \$e does not match SB3\"; exit 1; }; done &&
  python3 rl/eval.py --run $RUN --pick --exports --gif &&
  for c in v1 gentle gentle25; do python3 rl/eval.py --run x --scripted --crawl \$c || exit 1; done &&
  best=\$(python3 -c \"import json;print(json.load(open('rl/runs/$RUN/eval.json'))['ckpt'])\") &&
  python3 rl/compare_gif.py --ckpt rl/runs/$RUN/export/\$best --out rl/runs/$RUN/compare_scripted_vs_policy.gif"
PY=.venv/bin/python; [ -x "$PY" ] || PY=python3                  # host side: the venv has numpy
"$PY" rl/compare_runs.py rl/runs/scripted_crawl/eval.json rl/runs/scripted_crawl_gentle/eval.json \
  rl/runs/scripted_crawl_gentle25/eval.json "$D/eval.json" | tee "$D/comparison.md"
