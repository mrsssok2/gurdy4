# gurdy4/rl:np2: gurdy2/rl:cpu (read-only base, not rebuilt) + the numpy-2 package set the Colab RL v5 run uses, so the
# laptop can RESUME and EXPORT Colab checkpoints (SB3 .zip / VecNormalize .pkl hold numpy-2 pickles; the base has 1.26).
# Keeps the base's mujoco 3.3.0 (same physics), torch -> the 2.8.0 CPU wheel (sb3 2.9 needs >= 2.8), onnx 1.17 / onnxruntime 1.20.1.
FROM gurdy2/rl:cpu
ARG NUMPY_SPEC=numpy==2.5.5
USER root
# sb3 2.9 needs torch >= 2.8: the CPU wheel (as in the base image), never the default CUDA build (several GB)
RUN pip install --no-cache-dir --timeout 120 --retries 10 torch==2.8.0 --index-url https://download.pytorch.org/whl/cpu \
 && pip install --no-cache-dir --timeout 120 --retries 10 "${NUMPY_SPEC}" gymnasium==1.4.0 stable-baselines3==2.9.2 \
 && python3 -c "import numpy, mujoco, gymnasium, stable_baselines3, torch, onnxruntime; print('np2 image:', numpy.__version__, mujoco.__version__, gymnasium.__version__, stable_baselines3.__version__, torch.__version__)"
USER ubuntu
