#!/bin/sh
# make slam-run and slam-runs-lab against a lab session made in a temporary directory (tools/test_slam_run.py), with
# robo-control's Python: PY and ROBO_CONTROL_DIR from the environment (pi-test passes them), else ../robo-control's venv.
set -eu
cd "$(dirname "$0")/.."
rc=${ROBO_CONTROL_DIR:-../robo-control}
py=${PY:-$rc/.venv/bin/python}
[ -x "$py" ] || { echo "test_slam_run: no Python at $py (PY=, ROBO_CONTROL_DIR=)" >&2; exit 1; }
ROBO_CONTROL_DIR=$rc PY=$py PYTHONDONTWRITEBYTECODE=1 exec "$py" tools/test_slam_run.py
