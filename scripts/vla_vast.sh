#!/usr/bin/env bash
# Grasp VLA (flag vla_grasp) training on Vast: SmolVLA fine-tune with LeRobot 0.4.2. ADAPTED COPY of Gurdy 3.0's
# scripts/vla_vast.sh (read-only reference): same pack / box / unpack flow, our episode layout and names.
#   laptop: pack ROOT...       -> ~/vast_upload/vla_grasp_v1/vla_grasp_v1_upload.tar + .sha256 (code + data + manifest)
#   box:    box WORK_DIR       -> 1) preflight (manifest, nvidia-smi, driver >= 550, VRAM >= MIN_VRAM_MIB (20000), lerobot 0.4.2,
#                                 torch.cuda) 2) convert (2-episode video smoke first; images if video encoding fails)
#                                 3) probe PROBE_STEPS (thrown away) -> projected hours + cost (PRICE_PER_H) -> STOP y/N (the
#                                 rule-4 speed check: nothing long starts before the projection is seen) 4) train STEPS
#                                 5) vla_grasp_v1_results.tar + sha256
#   laptop: unpack RESULTS.tar SHA -> models/vla/vla_grasp_v1/ (git-ignored) + docs/results/data/vla_grasp_v1/
# Data: only simulator ground-truth successes with demo seeds < 10000 (gurdy4_core.vla_export), deterministic 10 % val split.
# Laptop inference later: carry Gurdy 3.0's two fixes (docker/vla Dockerfile.ldpath: LD_LIBRARY_PATH to the pip nvidia libs,
# else a mismatched libcudnn_graph "undefined symbol: cudnnGetLibConfig"; and bf16 weights to fit the 6 GB GPU).
# Env: STEPS (20000), BATCH (64), PROBE_STEPS (100), WORKERS (8), PRICE_PER_H, YES=1 (skip STOP), LEROBOT_VERSION (0.4.2),
#      RENAME_MAP, POLICY (lerobot/smolvla_base), VLA_OUT, MIN_VRAM_MIB.
main() {
set -uo pipefail
cd "$(dirname "$0")/.."
local NAME=vla_grasp_v1 OUT=${VLA_OUT:-$HOME/vast_upload/vla_grasp_v1}
log() { echo "$(date -u +%H:%M:%S) $*"; }
case "${1:-}" in
pack)
  shift
  local roots=("$@"); [ ${#roots[@]} -gt 0 ] || { echo "usage: pack ROOT [ROOT...] (episode roots under results/vla_demos/)"; return 2; }
  mkdir -p "$OUT"; rm -f "$OUT"/vla_grasp_v1_*
  local PY=${PY:-.venv/bin/python}; [ -x "$PY" ] || PY=python3          # laptop: host venv (numpy)
  PYTHONPATH=. "$PY" - "$OUT" "${roots[@]}" <<'PY' || return 1
import json, sys
from pathlib import Path
from gurdy4_core import vla_export as X
out, roots = Path(sys.argv[1]), [Path(r) for r in sys.argv[2:] if Path(r).exists()]
rep = X.selection_report(roots)
eps = X.select_episodes(roots)
rel = {str(e): str(e.relative_to(e.parents[1])) for e in eps}     # <root name>/NNNNN_seedS
sp = X.split(list(rel.values()), 0.1)
(out / "vla_grasp_v1_selection.json").write_text(json.dumps({"roots": [str(r) for r in roots], **rep, "train": len(sp["train"]),
                                                     "val": len(sp["val"])}, indent=1))
(out / "vla_grasp_v1_train.txt").write_text("\n".join(sp["train"]) + "\n")
(out / "vla_grasp_v1_val.txt").write_text("\n".join(sp["val"]) + "\n")
bases = {str(Path(e).parents[1]) for e in eps}
assert len(bases) <= 1, f"episode roots must share one parent dir: {bases}"
(out / "vla_grasp_v1_base.txt").write_text((bases.pop() if bases else "") + "\n")
print(json.dumps(rep))
PY
  [ "$(wc -l < "$OUT/vla_grasp_v1_train.txt")" -ge 1 ] || { echo "no selected episodes: no pack"; return 1; }
  git archive --format=tar -o "$OUT/vla_grasp_v1_code.tar" HEAD || return 1
  cat "$OUT/vla_grasp_v1_train.txt" "$OUT/vla_grasp_v1_val.txt" | sed '/^$/d' > "$OUT/vla_grasp_v1_files.txt"
  tar -cf "$OUT/vla_grasp_v1_data.tar" -C "$(cat "$OUT/vla_grasp_v1_base.txt")" -T "$OUT/vla_grasp_v1_files.txt" || return 1
  (cd "$OUT" && sha256sum vla_grasp_v1_code.tar vla_grasp_v1_data.tar vla_grasp_v1_train.txt vla_grasp_v1_val.txt vla_grasp_v1_selection.json > vla_grasp_v1_MANIFEST.sha256 \
    && tar -cf vla_grasp_v1_upload.tar vla_grasp_v1_MANIFEST.sha256 vla_grasp_v1_code.tar vla_grasp_v1_data.tar vla_grasp_v1_train.txt vla_grasp_v1_val.txt vla_grasp_v1_selection.json \
    && rm -f vla_grasp_v1_code.tar vla_grasp_v1_data.tar && sha256sum vla_grasp_v1_upload.tar > vla_grasp_v1_upload.tar.sha256) || return 1
  log "pack: $OUT/vla_grasp_v1_upload.tar ($(du -h "$OUT/vla_grasp_v1_upload.tar" | cut -f1)), sha256 $(cut -d' ' -f1 "$OUT/vla_grasp_v1_upload.tar.sha256")"
  echo "box:  cd /workspace && pip install -q gdown && gdown FILE_ID -O vla_grasp_v1_upload.tar && echo \"$(cut -d' ' -f1 "$OUT/vla_grasp_v1_upload.tar.sha256")  vla_grasp_v1_upload.tar\" | sha256sum -c - && tar -xf vla_grasp_v1_upload.tar && sha256sum -c vla_grasp_v1_MANIFEST.sha256 && mkdir -p vla_grasp_v1 && tar -xf vla_grasp_v1_code.tar -C vla_grasp_v1 && cd vla_grasp_v1 && PRICE_PER_H=<PRICE_PER_H> bash scripts/vla_vast.sh box /workspace"
  ;;
box)
  local WORK=${2:?usage: box WORK_DIR}; local R=$PWD STEPS=${STEPS:-20000} BATCH=${BATCH:-64} PS=${PROBE_STEPS:-100}
  log "1) preflight"
  (cd "$WORK" && sha256sum -c vla_grasp_v1_MANIFEST.sha256) || { echo "PREFLIGHT FAIL: manifest"; return 1; }
  command -v nvidia-smi >/dev/null && nvidia-smi --query-gpu=name,memory.total,driver_version --format=csv,noheader || { echo "PREFLIGHT FAIL: no GPU / nvidia-smi"; return 1; }
  local drv mem; drv=$(nvidia-smi --query-gpu=driver_version --format=csv,noheader | head -1 | cut -d. -f1)
  mem=$(nvidia-smi --query-gpu=memory.total --format=csv,noheader,nounits | head -1)
  [ "${drv:-0}" -ge 550 ] || { echo "PREFLIGHT FAIL: NVIDIA driver $drv < 550: pick another box"; return 1; }
  [ "${mem:-0}" -ge ${MIN_VRAM_MIB:-20000} ] || { echo "PREFLIGHT FAIL: GPU memory ${mem} MiB < 20000 (SmolVLA batch $BATCH): pick a 24 GB+ box"; return 1; }
  df -h "$R" | tail -1
  [ -d data ] || { mkdir -p data && tar -xf "$WORK/vla_grasp_v1_data.tar" -C data || return 1; }
  command -v ffmpeg >/dev/null || { apt-get update -qq && apt-get install -y -qq ffmpeg >/dev/null; } || echo "WARN: no ffmpeg (video encoding may fail -> images)"
  python3 -c "import lerobot, sys; sys.exit(lerobot.__version__ != '${LEROBOT_VERSION:-0.4.2}')" 2>/dev/null || \
    pip install -q "lerobot[smolvla]==${LEROBOT_VERSION:-0.4.2}" || { echo "PREFLIGHT FAIL: lerobot install"; return 1; }
  python3 -c "import torch; assert torch.cuda.is_available(); print('torch', torch.__version__, 'cuda', torch.version.cuda, torch.cuda.get_device_name(0))" \
    | tee torch_version.txt || { echo "PREFLIGHT FAIL: torch.cuda"; return 1; }
  sed "s|^|$R/data/|" "$WORK/vla_grasp_v1_train.txt" > train_eps.txt; sed "s|^|$R/data/|" "$WORK/vla_grasp_v1_val.txt" > val_eps.txt
  log "2) convert (video smoke on 2 episodes first)"
  local VID=""
  rm -rf /tmp/vla_smoke_ds
  if ! PYTHONPATH=$R python3 scripts/vla_to_lerobot.py --episodes train_eps.txt --out /tmp/vla_smoke_ds --limit 2 > convert_smoke.log 2>&1; then
    tail -5 convert_smoke.log; log "video encoding failed: using images"; VID=--no-videos
  fi
  [ -f lerobot_ds/meta/info.json ] || { rm -rf lerobot_ds; PYTHONPATH=$R python3 scripts/vla_to_lerobot.py --episodes train_eps.txt --out lerobot_ds $VID > convert.log 2>&1 \
    || { tail -20 convert.log; echo "convert FAILED"; return 1; }; }
  tail -1 convert.log
  local RMAP=${RENAME_MAP:-$(PYTHONPATH=$R python3 -c "from gurdy4_core.vla_export import rename_map_json as r; print(r())")}
  local RM=(--rename_map="$RMAP"); echo "$RMAP" > rename_map.json            # Gurdy 3.0 INC-20261203-05: our camera key -> camera1 (belly)
  local TRAIN=(lerobot-train --policy.path="${POLICY:-lerobot/smolvla_base}" --dataset.repo_id=gurdy4/vla_grasp_v1 --dataset.root="$R/lerobot_ds"
               --batch_size="$BATCH" --num_workers="${WORKERS:-8}" --policy.device=cuda --policy.push_to_hub=false --wandb.enable=false "${RM[@]}")
  log "3) probe: $PS steps (thrown away)"
  local t0 t1; rm -rf runs/probe; t0=$(date +%s)
  "${TRAIN[@]}" --steps="$PS" --save_checkpoint=false --log_freq=10 --output_dir=runs/probe --job_name=probe > probe.log 2>&1 || { tail -30 probe.log; echo "PROBE FAILED (see probe.log; feature names -> RENAME_MAP)"; return 1; }
  t1=$(date +%s)
  python3 - "$(( t1 - t0 ))" "$PS" "$STEPS" "${PRICE_PER_H:-}" <<'PY'
import sys
dt, ps, steps, price = float(sys.argv[1]), int(sys.argv[2]), int(sys.argv[3]), sys.argv[4]
h = (dt * steps / ps) / 3600 + 0.3          # incl. model load / setup per probe; + checkpoints / results
print(f"probe {ps} steps in {dt:.0f} s (incl. model load) -> {steps} steps ~ {h:.1f} h (upper bound)"
      + (f" ~ ${h * float(price):.2f} at ${float(price):.3f}/h" if price else " (set PRICE_PER_H for the cost)"))
PY
  if [ "${YES:-0}" != 1 ]; then read -r -p "STOP: start the full $STEPS-step run? [y/N] " ok; [ "$ok" = y ] || { echo "stopped by user"; return 3; }; fi
  log "4) train $STEPS steps"
  "${TRAIN[@]}" --steps="$STEPS" --save_freq=$(( STEPS / 4 )) --log_freq=100 --output_dir=runs/$NAME --job_name=$NAME > train.log 2>&1 \
    || { tail -30 train.log; echo "TRAIN FAILED (partial checkpoints kept in runs/$NAME)"; }
  log "5) results tar"
  local CK; CK=$(ls -d runs/$NAME/checkpoints/last/pretrained_model 2>/dev/null || ls -d runs/$NAME/checkpoints/*/pretrained_model 2>/dev/null | tail -1)
  [ -n "$CK" ] || { echo "no checkpoint: nothing to return"; return 1; }
  tar -cf vla_grasp_v1_results.tar "$CK" rename_map.json train.log probe.log convert.log torch_version.txt lerobot_ds/meta || return 1
  sha256sum vla_grasp_v1_results.tar | tee vla_grasp_v1_results.tar.sha256
  log "DONE on the box. Download vla_grasp_v1_results.tar, then on the laptop: scripts/vla_vast.sh unpack vla_grasp_v1_results.tar <sha256>"
  ;;
unpack)
  local T=${2:?usage: unpack RESULTS.tar SHA256} SHA=${3:?sha256}
  [ "$(sha256sum "$T" | cut -d' ' -f1)" = "$SHA" ] || { echo "sha256 MISMATCH: not extracting"; return 1; }
  tar -tf "$T" | grep -v -E '^(runs/vla_grasp_v1/|rename_map\.json$|train\.log$|probe\.log$|convert\.log$|torch_version\.txt$|lerobot_ds/meta)' && { echo "unexpected paths: not extracting"; return 1; }
  mkdir -p models/vla/vla_grasp_v1 docs/results/data/vla_grasp_v1
  tar -xf "$T" -C models/vla/vla_grasp_v1 && cp models/vla/vla_grasp_v1/*.log models/vla/vla_grasp_v1/torch_version.txt docs/results/data/vla_grasp_v1/ && log "unpacked to models/vla/vla_grasp_v1"
  ;;
*) echo "usage: $0 pack [ROOTS...] | box WORK_DIR | unpack RESULTS.tar SHA256"; return 2 ;;
esac
}
[ "${BASH_SOURCE[0]}" = "$0" ] && { main "$@"; exit $?; }
