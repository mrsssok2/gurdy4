#!/usr/bin/env bash
# Build the upload bundle for scripts/cloud_run_rl_v7.sh (Vast): only the files the box needs, code only (no runs, no
# docs), plus REPO_COMMIT. Fails if any file looks like a secret, an e-mail address or a local home path. No network.
#   scripts/make_rl_v7_bundle.sh [OUT.tar.gz]      (default dist/gurdy4_rl_v7.tar.gz)
set -euo pipefail
cd "$(dirname "$0")/.."
OUT=${1:-dist/gurdy4_rl_v7.tar.gz}
B=$(mktemp -d)
trap 'rm -rf "$B"' EXIT
mkdir -p "$B/rl/model" "$B/rl/kaggle" "$B/scripts"
cp rl/walk_env.py rl/crawl.py rl/reward_v5.py rl/reward_v6.py rl/eval.py rl/policy_export.py rl/policy_runtime.py \
   rl/cloud_cost.py rl/v7_verdict.py "$B/rl/"
cp rl/model/gurdy4.xml "$B/rl/model/"
cp rl/kaggle/train_kaggle.py "$B/rl/kaggle/"
cp scripts/cloud_run_rl_v7.sh "$B/scripts/"
echo "$(git rev-parse HEAD)$( [ -n "$(git status --porcelain -- rl scripts)" ] && echo ' (uncommitted changes)')" > "$B/REPO_COMMIT"
if grep -rInEi "((api[_-]?key|secret|token|passw(or)?d)[a-z_]*[\"']?[[:space:]]*[:=][[:space:]]*[\"'][^\"']{8,})|BEGIN [A-Z ]*PRIVATE KEY|ghp_[A-Za-z0-9]{20}|hf_[A-Za-z0-9]{20}|AKIA[0-9A-Z]{12}|[A-Za-z0-9._%+-]+@[A-Za-z0-9-]+\.[A-Za-z.]{2,}|/home/[a-z]+/" "$B"; then
  echo "REFUSED: the lines above look like secrets / personal data"; exit 1
fi
mkdir -p "$(dirname "$OUT")"
tar -czf "$OUT" -C "$B" REPO_COMMIT rl scripts
python3 - "$OUT" <<'PY'
import os, sys, tarfile
files = [m.name for m in tarfile.open(sys.argv[1]).getmembers() if m.isfile()]
print(f"{sys.argv[1]}: {len(files)} files, {os.path.getsize(sys.argv[1]) // 1024} KB")
PY
