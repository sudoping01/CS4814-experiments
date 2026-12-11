#!/bin/bash
# Python of ASPIRE's LIBERO environment, with this project on the path: ./py.sh -m fp.episode ...
HERE="$(cd "$(dirname "$0")" && pwd)"
ASPIRE="${ASPIRE_ROOT:-$HOME/workspace/aspire}"
export PYTHONPATH="$HERE${PYTHONPATH:+:$PYTHONPATH}" LIBERO_CONFIG_PATH="$ASPIRE/.libero"
export MUJOCO_GL=egl PYOPENGL_PLATFORM=egl EGL_PLATFORM=device TORCH_FORCE_NO_WEIGHTS_ONLY_LOAD=1
export FP_CALLER_CWD="$PWD"
cd "$ASPIRE" && exec "$ASPIRE/.venv-libero/bin/python" "$@"
