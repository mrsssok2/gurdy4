#!/usr/bin/env bash
# Build dist/gurdy4_rl_v5.zip for the Kaggle dataset (rl/kaggle/README.md). Only the files the notebook needs; fails if any
# file contains something that looks like a secret, an e-mail address or a local home path. No network, no Docker.
set -euo pipefail
cd "$(dirname "$0")/.."
B=dist/bundle/gurdy4_rl_v5
rm -rf dist/bundle dist/gurdy4_rl_v5.zip
mkdir -p "$B/rl/model" "$B/rl/kaggle"
cp rl/walk_env.py rl/crawl.py rl/reward_v5.py rl/eval.py rl/policy_export.py rl/policy_runtime.py "$B/rl/"
cp rl/model/gurdy4.xml "$B/rl/model/"
cp rl/kaggle/train_kaggle.py rl/kaggle/README.md "$B/rl/kaggle/"
# values, not words: key = "..." assignments, known key formats, private keys, e-mail addresses, home paths
if grep -rInEi "((api[_-]?key|secret|token|passw(or)?d)[a-z_]*[\"']?[[:space:]]*[:=][[:space:]]*[\"'][^\"']{8,})|BEGIN [A-Z ]*PRIVATE KEY|ghp_[A-Za-z0-9]{20}|hf_[A-Za-z0-9]{20}|AKIA[0-9A-Z]{12}|[A-Za-z0-9._%+-]+@[A-Za-z0-9-]+\.[A-Za-z.]{2,}|/home/[a-z]+/" "$B"; then
  echo "REFUSED: the lines above look like secrets / personal data"; exit 1
fi
python3 - <<'PY'
import os, zipfile
with zipfile.ZipFile("dist/gurdy4_rl_v5.zip", "w", zipfile.ZIP_DEFLATED) as z:
    for root, _, files in os.walk("dist/bundle"):
        for f in sorted(files):
            p = os.path.join(root, f)
            z.write(p, os.path.relpath(p, "dist/bundle"))
names = zipfile.ZipFile("dist/gurdy4_rl_v5.zip").namelist()
print(f"dist/gurdy4_rl_v5.zip: {len(names)} files, {os.path.getsize('dist/gurdy4_rl_v5.zip') // 1024} KB")
for n in names:
    print("  " + n)
PY
