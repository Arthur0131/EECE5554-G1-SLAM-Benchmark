#!/usr/bin/env bash
# Isolated Lab3 dependencies; reuse the existing standalone6.2 runtime (no duplicate Sim install).
set -euo pipefail
HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PROJECT="$(cd "$HERE/../../.." && pwd)"
LAB="${ISAACLAB_DIR_30:-$PROJECT/IsaacLab_3_0}"
[[ "$(cat "$LAB/VERSION")" == 3.0.0 ]]
python3.12 -m venv "$HERE/tools_env"
"$HERE/tools_env/bin/python" -m pip install --index-url https://pypi.org/simple uv
export UV_PROJECT_ENVIRONMENT="$HERE/venv"
export UV_NO_CACHE=1
# No --extra isaacsim: launch.sh supplies the already-installed standalone runtime.
"$HERE/tools_env/bin/python" -m uv sync --project "$LAB" --python /usr/bin/python3.12 --no-dev
"$HERE/venv/bin/python" -c 'import torch,gymnasium,tensordict,warp; print("Lab3 dependencies installed",torch.__version__)'
echo 'Environment ready. Launch with ../run_sim62.sh. GPU/API validation is still required.'
