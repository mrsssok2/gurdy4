#!/usr/bin/env bash
# RL walking gait v7 on ONE rented Vast.ai box (same pattern as the humanoid project's cloud_run_stage2.sh). PPO with an
# MLP policy is CPU-bound (MuJoCo stepping): rent a CPU box with many cores; a GPU is not used. The box bills from
# the moment it starts.
#
# On the laptop:   scripts/make_rl_v7_bundle.sh            -> dist/gurdy4_rl_v7.tar.gz (code only, secret-scanned)
#                  scp dist/gurdy4_rl_v7.tar.gz <box>:~/
# On the box:      mkdir -p ~/gurdy4_rl && tar -xzf ~/gurdy4_rl_v7.tar.gz -C ~/gurdy4_rl
#                  bash ~/gurdy4_rl/scripts/cloud_run_rl_v7.sh --price-per-h 0.30 --currency USD \
#                       [--target-steps 60e6] [--name v7_<date>] [--reward v6] [--crawl gentle25] [--envs <nproc>]
#                       [--ckpt-min 30] [--speed-min 8] [--spent-inr 0] [--usd-inr 93]
# --reward: the v7 reward is NOT designed yet; until it exists this trains the newest reward (v6) at scale.
# Stages (RESUMABLE: re-run the same command after a disconnect; finished stages are skipped):
#  0. SETUP (once): an isolated venv under BASE with the Colab-proven pins (numpy 2.5.5, mujoco 3.3.0, gymnasium 1.4.0,
#     stable-baselines3 2.9.2) + CPU torch + onnx + imageio (those three UNPINNED: versions are written to setup/);
#     a LOUD failure unless MuJoCo, SB3 and torch import.
#  1. SMOKE: the trainer's own --smoke (env + short train + resume + numpy-free export, 2-3 min).
#     >>> STOP 1: asks y/N before the speed test <<<
#  2. SPEED TEST (--speed-min minutes at --envs) -> MEASURED steps/s -> projected hours + cost (rl/cloud_cost.py), in INR,
#     against the SHARED cap Rs 1000 minus --spent-inr (over the cap the script stops; no override).
#     >>> STOP 2: asks y/N before the full run <<<   (N: re-run later with another --target-steps; done stages skipped)
#  3. FULL RUN (resumable: the trainer continues from checkpoints/latest.zip).
#  4. DEV EVAL: rl/eval.py --pick --exports --gif over every exported checkpoint, then rl/v7_verdict.py against the
#     scripted gentle25 crawl. DEV only: any held-out evaluation waits for the user's review.
#  5. RESULTS: BASE/runs/gurdy4_rl_<name>.tar.gz (exports, latest checkpoint, progress, eval, verdict, logs) + sha256;
#     then DOWNLOAD IT AND DESTROY THE INSTANCE.
# --cpu-dry-run: no setup, toy sizes, PY from the environment (tests/test_cloud_rl_v7.py runs the flow on stubs).
set -uo pipefail
WORK=${WORK:-$(cd "$(dirname "$0")/.." && pwd)}
BASE=${BASE:-$HOME}
VENV=${VENV:-$BASE/gurdy4-rl-venv}
PRICE="" CURRENCY=USD USD_INR=93 TARGET=60e6 NAME="v7_$(date -u +%Y%m%d)" REWARD=v6 CRAWL=gentle25
NENV=$(nproc 2>/dev/null || echo 4) CK=30 SPEED_MIN=8 SPENT_INR=0 CAP_INR=1000 DRY=0
while [ $# -gt 0 ]; do
  case "$1" in
    --price-per-h) PRICE=$2; shift 2 ;;
    --currency) CURRENCY=$2; shift 2 ;;
    --usd-inr) USD_INR=$2; shift 2 ;;
    --target-steps) TARGET=$2; shift 2 ;;
    --name) NAME=$2; shift 2 ;;
    --reward) REWARD=$2; shift 2 ;;
    --crawl) CRAWL=$2; shift 2 ;;
    --envs) NENV=$2; shift 2 ;;
    --ckpt-min) CK=$2; shift 2 ;;
    --speed-min) SPEED_MIN=$2; shift 2 ;;
    --spent-inr) SPENT_INR=$2; shift 2 ;;
    --cpu-dry-run) DRY=1; shift ;;
    *) echo "unknown argument $1"; exit 2 ;;
  esac
done
[ -n "$PRICE" ] || { echo "give --price-per-h (this instance's current price) - needed to project the cost"; exit 2; }
case "$(echo "$CURRENCY" | tr a-z A-Z)" in INR|USD) ;; *) echo "--currency must be INR or USD"; exit 2 ;; esac
destroy() { echo ">>> $1 - if you are done: download what you need, then DESTROY THE INSTANCE (a stopped box still bills for disk) <<<"; }
RUN=$WORK/rl/runs/$NAME            # rl/eval.py reads runs from rl/runs/<name>
S=$WORK/rl/runs/${NAME}_cloud      # this script's stages: setup, smoke, speed test, cost
mkdir -p "$S" "$BASE/runs"
TARGET_INT=$(printf '%.0f' "$TARGET")
if [ "$DRY" = 1 ]; then
  PY=${PY:-python3}; TARGET_INT=200000; SPEED_MIN=0.2; CK=1
else
  PY=$VENV/bin/python
fi
cat "$WORK/REPO_COMMIT" > "$S/repo_commit.txt" 2>/dev/null || git -C "$WORK" rev-parse HEAD > "$S/repo_commit.txt" 2>/dev/null
train() { "$PY" "$WORK/rl/kaggle/train_kaggle.py" --reward "$REWARD" --crawl "$CRAWL" "$@"; }
steps_done() { "$PY" -c "import json,sys; print(json.load(open(sys.argv[1]))['num_timesteps'])" "$1/state.json" 2>/dev/null || echo 0; }

# 0. SETUP (once)
if [ "$DRY" != 1 ] && [ ! -f "$S/setup/OK" ]; then
  echo "== setup: venv $VENV =="
  mkdir -p "$S/setup"
  command -v python3 >/dev/null || { echo ">>> SETUP FAILED: no python3 on this image <<<"; exit 1; }
  [ -x "$PY" ] || python3 -m venv "$VENV" || { echo ">>> SETUP FAILED: python3 -m venv (install python3-venv or use a python image) <<<"; exit 1; }
  export PIP_USER=0 PYTHONNOUSERSITE=1
  "$PY" -m pip install -q --upgrade pip \
    && "$PY" -m pip install -q --index-url https://download.pytorch.org/whl/cpu torch \
    && "$PY" -m pip install -q numpy==2.5.5 mujoco==3.3.0 gymnasium==1.4.0 stable-baselines3==2.9.2 onnx imageio \
    || { echo ">>> SETUP FAILED: pip install (see above) <<<"; exit 1; }
  "$PY" -c "import mujoco, stable_baselines3, torch, gymnasium, numpy, onnx; print('versions', numpy.__version__, mujoco.__version__, gymnasium.__version__, stable_baselines3.__version__, torch.__version__, onnx.__version__)" \
    | tee "$S/setup/versions.txt" || { echo ">>> SETUP FAILED: imports <<<"; exit 1; }
  { nproc; free -g | head -2; } > "$S/setup/box.txt"
  touch "$S/setup/OK"
fi
echo "box: $(nproc 2>/dev/null) CPUs, envs $NENV, reward $REWARD over $CRAWL, target $TARGET_INT steps, run $RUN"

# 1. SMOKE
if [ ! -f "$S/smoke/DONE" ]; then
  echo "== smoke run =="
  mkdir -p "$S/smoke"
  train --smoke --out "$S/smoke/out" 2>&1 | tee "$S/smoke/smoke.log" | grep -E "smoke|Error|Traceback"
  grep -q "smoke: OK" "$S/smoke/smoke.log" || { echo ">>> smoke run FAILED: see $S/smoke/smoke.log <<<"; exit 1; }
  touch "$S/smoke/DONE"
fi
if [ ! -f "$S/speedtest/DONE" ]; then
  read -r -p "Smoke OK. Continue to the speed test? [y/N] " ans
  [ "$ans" = y ] || [ "$ans" = Y ] || { destroy "stopped after the smoke run"; exit 0; }
fi

# 2. SPEED TEST -> projected cost vs the shared cap
if [ ! -f "$S/speedtest/DONE" ]; then
  echo "== speed test: $SPEED_MIN min at $NENV envs =="
  rm -rf "$S/speedtest"; mkdir -p "$S/speedtest"
  train --envs "$NENV" --max-minutes "$SPEED_MIN" --print-min 1 --ckpt-min 9999 --total-steps 1000000000 \
    --out "$S/speedtest" > "$S/speedtest/train.log" 2>&1
  [ -f "$S/speedtest/progress.csv" ] || { echo ">>> speed test wrote no progress: see $S/speedtest/train.log <<<"; exit 1; }
  touch "$S/speedtest/DONE"
fi
"$PY" "$WORK/rl/cloud_cost.py" "$S/speedtest" --price-per-h "$PRICE" --currency "$CURRENCY" --target "$TARGET_INT" \
  --usd-inr "$USD_INR" --cap-inr "$CAP_INR" --spent-inr "$SPENT_INR" --ckpt-min "$CK" --cpus "$NENV" | tee "$S/speedtest/cost.txt"
RC=${PIPESTATUS[0]}
[ "$RC" = 0 ] || { destroy "projected cost over the cap or no measurement: not started"; exit 1; }
if [ ! -f "$RUN/state.json" ]; then
  read -r -p "Start the full run? [y/N] " ans
  [ "$ans" = y ] || [ "$ans" = Y ] || { destroy "full run not started (re-run with another --target-steps to re-project)"; exit 0; }
fi

# 3. FULL RUN (resumable)
mkdir -p "$RUN"
if [ "$(steps_done "$RUN")" -lt "$TARGET_INT" ]; then
  echo "== full run: $TARGET_INT steps (resumes at $(steps_done "$RUN")) =="
  train --envs "$NENV" --ckpt-min "$CK" --print-min 10 --total-steps "$TARGET_INT" --out "$RUN" 2>&1 \
    | tee -a "$RUN/train.log" | grep -E "PROJECTED|steps \(|checkpoint at|exported|saved|Error|Traceback" | cut -c1-200
  [ "$(steps_done "$RUN")" -ge "$TARGET_INT" ] || { echo ">>> full run not finished: re-run this script to resume <<<"; exit 1; }
fi

# 4. DEV EVAL (every exported checkpoint) + the verdict against gentle25
if [ ! -f "$RUN/verdict.json" ]; then
  echo "== DEV eval =="
  (cd "$WORK/rl" && "$PY" eval.py --run "$NAME" --pick --exports --gif) > "$RUN/eval.log" 2>&1 \
    || { echo ">>> DEV eval FAILED: see $RUN/eval.log <<<"; exit 1; }
  "$PY" "$WORK/rl/v7_verdict.py" --run "$NAME" | tee "$RUN/verdict.log" || { echo ">>> verdict FAILED <<<"; exit 1; }
fi
cat "$RUN/verdict.log" 2>/dev/null
echo ">>> DEV only: any held-out evaluation waits for the user's review of this DEV result <<<"

# 5. RESULTS tarball (no numbered SB3 checkpoints: the exports + latest checkpoint are enough to evaluate / resume)
TB=$BASE/runs/gurdy4_rl_$NAME.tar.gz
tar -czf "$TB" -C "$WORK/rl/runs" --exclude="$NAME/checkpoints/ckpt_*" --exclude="${NAME}_cloud/smoke/out" \
  "$NAME" "${NAME}_cloud"
ls -l "$TB"
echo "sha256 $(sha256sum "$TB" | cut -d' ' -f1)"
destroy "download $TB and check it opens locally"
