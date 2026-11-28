#!/usr/bin/env bash
# Build the derived image gurdy4/rl:np2 (docker/rl_np2/Dockerfile) on top of gurdy2/rl:cpu (the base is not rebuilt or
# duplicated). Under the shared GPU lock (a build is a heavy job on 8 GB WSL). If numpy 2.5.5 has no wheel for the image's
# Python 3.12, it retries with "numpy>=2,<3" (pickles are compatible inside numpy 2.x).
set -euo pipefail
cd "$(dirname "$0")/.."
source scripts/lib_gpu_lock.sh
gurdy4_gpu_lock build_rl_np2_image
B() { timeout --foreground "${BUILD_TIMEOUT_S:-900}" docker build --progress=plain "$@" -t gurdy4/rl:np2 docker/rl_np2; }
B || B --build-arg "NUMPY_SPEC=numpy>=2,<3"
