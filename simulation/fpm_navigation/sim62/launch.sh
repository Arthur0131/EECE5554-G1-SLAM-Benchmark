#!/usr/bin/env bash
set -euo pipefail
HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
SIM62="${ISAAC_SIM_DIR_62:-$HOME/Downloads/isaac-sim-standalone-6.2.0-linux-x86_64}"
SIM_VERSION="$(cat "$SIM62/VERSION")"
[[ "$SIM_VERSION" == 6.2.* ]] || { echo 'Isaac Sim6.2 required; refusing fallback'; exit 1; }
[[ -x "$HERE/venv/bin/python" ]] || { echo 'Run sim62/setup_environment.sh first; the 5.1 environment will not be used.'; exit 1; }
mkdir -p "$HERE/../sim62_logs"
LOG="$HERE/../sim62_logs/launch_$(date -u +%Y%m%dT%H%M%S)_$$.log"
echo "Runtime: $SIM62 ($SIM_VERSION); Python: $HERE/venv/bin/python"
env -u PYTHONPATH -u PYTHONHOME -u CONDA_PREFIX -u CONDA_DEFAULT_ENV \
    PYTHONEXE="$HERE/venv/bin/python" FPM_SIM_VERSION="$SIM_VERSION" \
    "$SIM62/python.sh" --no-ros-env "$HERE/run.py" "$@" 2>&1 | tee "$LOG"
