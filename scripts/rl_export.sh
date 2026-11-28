#!/usr/bin/env bash
# Export SB3 checkpoints of a run made with numpy 2 (Colab) to the numpy-free form (rl/policy_export.py):
#   scripts/rl_export.sh <run dir under the repo, or a downloaded zip / folder> [run name]
# -> rl/runs/<name>/export/ckpt_*/policy.{json,onnx}. In gurdy4/rl:np2 (scripts/build_rl_np2_image.sh), under the GPU lock.
set -euo pipefail
cd "$(dirname "$0")/.."
SRC="$1"; NAME="${2:-}"
[ -f "$SRC" ] && { T=$(mktemp -d); python3 -c "import zipfile,sys; zipfile.ZipFile(sys.argv[1]).extractall(sys.argv[2])" "$SRC" "$T"; SRC="$T"; }
CK=$(find "$SRC" -path '*checkpoints/latest.zip' | head -1); [ -n "$CK" ] || { echo "no checkpoints/latest.zip in $1"; exit 2; }
RD=$(dirname "$(dirname "$CK")")
case "$(realpath "$RD")" in
  "$PWD"/*) DEST="$RD" ;;
  *) DEST="rl/runs/${NAME:-colab_v5_$(date -u +%Y%m%d_%H%M%S)}"; mkdir -p "$DEST"; cp -r "$RD"/. "$DEST"/ ;;
esac
docker image inspect gurdy4/rl:np2 >/dev/null 2>&1 || { echo "REFUSED: image gurdy4/rl:np2 missing: scripts/build_rl_np2_image.sh"; exit 3; }
source scripts/lib_gpu_lock.sh
gurdy4_gpu_lock "rl_export"
REL=$(realpath --relative-to="$PWD" "$DEST")
docker run --rm --init --name gurdy4_rl_export --memory 4g -v "$PWD":/w -w /w gurdy4/rl:np2 python3 rl/policy_export.py --run "$REL"
echo "exports: $REL/export"
