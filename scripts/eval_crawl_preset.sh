#!/usr/bin/env bash
# MuJoCo eval of scripted crawl presets alone (zero residual), ONE command:
#   scripts/eval_crawl_preset.sh [preset ...]          (default: gentle25 gentle v1)
# Per preset, rl/eval.py --scripted runs the 6 scenarios (forward 0.10 / 0.15, backward, sideways, turn, stand) and
# measures the mean / max torque % of rating per joint type, the achieved speed and the falls ->
# rl/runs/scripted_crawl[_<preset>]/eval.{json,md}. Then a comparison table -> rl/runs/crawl_presets_<stamp>.md.
# CPU MuJoCo in gurdy2/rl:cpu (read-only, docker run --rm), under the shared GPU lock for the whole run; hard cap
# 40 min (TIMEOUT_S). DRY=1: print the plan only.
set -euo pipefail
cd "$(dirname "$0")/.."
if [ $# -gt 0 ]; then PRESETS=("$@"); else PRESETS=(gentle25 gentle v1); fi
for p in "${PRESETS[@]}"; do                       # rl/crawl.py PRESETS keys (text check: the host python has no numpy)
  grep -qE "^    \"$p\": dict\(" rl/crawl.py || { echo "unknown preset $p"; exit 2; }
done
STAMP=$(date -u +%Y%m%d_%H%M%S)
OUT="rl/runs/crawl_presets_$STAMP.md"
echo "presets: ${PRESETS[*]} -> $OUT"
[ "${DRY:-0}" = "1" ] && exit 0
AVAIL=$(free -m | awk '/^Mem:/ {print $7}'); [ "$AVAIL" -ge 1500 ] || { echo "REFUSED: ${AVAIL} MB available"; exit 3; }
source scripts/lib_gpu_lock.sh
gurdy4_gpu_lock "eval_crawl_preset"
CMDS=""
for p in "${PRESETS[@]}"; do CMDS+="python3 rl/eval.py --run x --scripted --crawl $p && "; done
timeout --foreground "${TIMEOUT_S:-2400}" docker run --rm --init --name gurdy4_crawl_eval --memory 4g -v "$PWD":/w -w /w \
  -e MUJOCO_GL=osmesa gurdy2/rl:cpu bash -c "${CMDS} true"
FILES=()
for p in "${PRESETS[@]}"; do [ "$p" = v1 ] && FILES+=(rl/runs/scripted_crawl/eval.json) || FILES+=("rl/runs/scripted_crawl_$p/eval.json"); done
PY=.venv/bin/python; [ -x "$PY" ] || PY=python3
"$PY" rl/compare_runs.py "${FILES[@]}" | tee "$OUT"
