#!/usr/bin/env bash
# Grasp VLA eval, ONE command (docs/vla_plan.md: rule fixed before any run). ROUND 2 (default): held-out v2 + the
# end-to-end claw mission; knocked over measured BEFORE the close (INC-2026-12-04-03). Under the shared GPU lock for the WHOLE run:
#   0. checks: checkpoint present, held-out sha256 (v2 = 1872b042...), GPU free >= MIN_FREE_MIB, C: disk guard
#   1. the policy server (scripts/vla_server.py, bf16 on the GPU) in Gurdy 3.0's VLA image (read-only use), on the docker
#      network gurdy4_vla_net; health wait (10 min)
#   2. dev smoke: the 2 dev cases x both controllers x (1 grasp + 1 end-to-end) = 8 episodes (fresh Gazebo stack each).
#      Smoke rule (fixed here): 8 tries, 0 errors, every VLA try made >= 1 policy call. Otherwise STOP (held-out NOT RUN).
#   3. held-out (SET, default heldout_v2: 30 cases) x both controllers x 3 grasp runs + 1 end-to-end run = 240 episodes,
#      then the report + verdict.
#   Ends by DEADLINE (default 2026-12-05 08:30 IST): no episode starts unless it can end (an incomplete run = no verdict).
#   scripts/vla_eval_tonight.sh            |   DRY=1 scripts/vla_eval_tonight.sh   (offline dry run only, no lock)
set -uo pipefail
cd "$(dirname "$0")/.."
PY=${PY:-.venv/bin/python}
MODELS=${VLA_MODELS:-$HOME/projects/gurdy4-v8fix/models/vla}
CKPT=/models/vla_grasp_v1/runs/vla_grasp_v1/checkpoints/last/pretrained_model
IMG=${VLA_IMAGE:-gurdy3/vla:cuda}
NET=gurdy4_vla_net SRV=gurdy4_vla_server
SET=${SET:-heldout_v2}
case "$SET" in heldout_v2) export EXPECT_SHA=1872b04250f1d53920d9fab41a1bf3c20a787df00c10847311f1815a4a913b18; SUITE=vla_grasp_heldout_v2.yaml ;;
  *) echo "only SET=heldout_v2 (v1 is spent)"; exit 3 ;; esac
STAMP=$(date -u +%Y%m%d_%H%M%S); REP="results/vla_eval/tonight_$STAMP"; mkdir -p "$REP"
L() { echo "$(date -u +%H:%M:%S) vla_eval_tonight: $*" | tee -a "$REP/report.md"; }
export GURDY4_RUN_FLAGS="leg_step_sequence claw_coupled claw_recentre vla_grasp"
if [ "${DRY:-0}" = 1 ]; then
  "$PY" scripts/mission_test.py --mission vla_eval --offline --out "$REP/dry" > "$REP/dry.log" 2>&1; rc=$?
  L "DRY=1: offline dry run rc=$rc (scripted controller on the 2 dev cases; plumbing only)"; exit $rc
fi
[ -f "$MODELS/${CKPT#/models/}/model.safetensors" ] || { L "REFUSED: checkpoint missing under $MODELS"; exit 3; }
[ "$(sha256sum ros2_ws/src/gurdy4_modes/config/$SUITE | cut -d' ' -f1)" = "$EXPECT_SHA" ] \
  || { L "REFUSED: held-out sha256 mismatch"; exit 3; }
source scripts/lib_gpu_lock.sh
gurdy4_gpu_lock vla_eval
export VLA_DEADLINE=$(date -d "${DEADLINE:-2026-12-05T08:30:00+05:30}" +%s) VLA_EP_EST_S=${VLA_EP_EST_S:-240}
export VLA_DISK_FILE=results/vla_demos/c_free.txt; mkdir -p results/vla_demos
( while true; do echo "$(df -B1 --output=avail /mnt/c | tail -1 | tr -d ' ') $(date +%s)" > "$VLA_DISK_FILE.tmp" && mv "$VLA_DISK_FILE.tmp" "$VLA_DISK_FILE"; sleep 20; done ) &
WATCH=$!
cleanup() { kill "$WATCH" 2>/dev/null; docker logs "$SRV" > "$REP/server.log" 2>&1; docker rm -f "$SRV" > /dev/null 2>&1; true; }
trap cleanup EXIT
FREE=$(nvidia-smi --query-gpu=memory.free --format=csv,noheader,nounits | head -1)
[ "${FREE:-0}" -ge "${MIN_FREE_MIB:-3000}" ] || { L "NOT RUN: GPU free ${FREE} MiB < ${MIN_FREE_MIB:-3000}"; exit 3; }
docker network inspect "$NET" > /dev/null 2>&1 || docker network create "$NET" > /dev/null
docker rm -f "$SRV" > /dev/null 2>&1
docker run -d --rm --gpus all --name "$SRV" --network "$NET" --memory 4g -p 127.0.0.1:18777:18777 -e HF_HOME=/hf -e HF_HUB_OFFLINE=1 \
  -v "$PWD:/w:ro" -v "$MODELS:/models:ro" -v "$HOME/hf_cache:/hf:ro" "$IMG" \
  python3 /w/scripts/vla_server.py --checkpoint "$CKPT" --device cuda --dtype bf16 > /dev/null || { L "NOT RUN: server did not start"; exit 3; }
ok=0; for i in $(seq 1 120); do curl -sf -m 3 http://127.0.0.1:18777/health > "$REP/server_health.json" && { ok=1; break; }; sleep 5; done
[ $ok = 1 ] || { L "NOT RUN: policy server not healthy after 10 min"; exit 3; }
L "0. server healthy: $(cat "$REP/server_health.json" | cut -c1-160); GPU free before $FREE MiB"
export GZ_DOCKER_NET=$NET VLA_URL=http://$SRV:18777
run() { VLA_SET=$1 VLA_RUNS=$2 GZ_TIMEOUT_S=$(( VLA_DEADLINE - $(date +%s) - 300 )) bash -c 'source scripts/lib_gz_test.sh; gz_test_main vla_eval vla_eval'; }
run dev 1 > "$REP/dev.log" 2>&1
DEV=$(ls -td results/vla_eval/2*/ | head -1)
"$PY" - "$DEV/eval/tries.jsonl" <<'PY' >> "$REP/report.md" 2>&1; SMOKE=$?
import json, sys
rows = [json.loads(x) for x in open(sys.argv[1]) if x.strip()]
errs = [r for r in rows if r["outcome"] == "error"]
vla_calls = [r.get("vla_calls") or 0 for r in rows if r["controller"] == "vla"]
ok = len(rows) == 8 and not errs and len(vla_calls) == 4 and min(vla_calls) >= 1
print(f"1. dev smoke: {len(rows)} tries, {len(errs)} errors, VLA calls per try {vla_calls}, outcomes "
      f"{[(r['controller'], r['outcome']) for r in rows]} -> {'PASS' if ok else 'FAIL'}")
sys.exit(0 if ok else 1)
PY
[ "$SMOKE" = 0 ] || { L "STOP: the dev smoke did not pass; held-out NOT RUN ($DEV)"; exit 1; }
run "$SET" 3 > "$REP/heldout.log" 2>&1
HO=$(ls -td results/vla_eval/2*/ | head -1)
L "2. held-out $SET (30 cases x 2 controllers x (3 grasp runs + 1 end-to-end)): $HO"
cat "$HO/eval/report.md" >> "$REP/report.md" 2>/dev/null || L "no held-out report"
L "done; GPU lock released on exit"
