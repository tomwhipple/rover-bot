#!/bin/sh
# make head-calibration's tool against pictures drawn through a known mount (tools/test_head_calibration.py), with robo-control's
# Python (numpy, OpenCV with aruco): PY and ROBO_CONTROL_DIR from the environment (pi-test passes them), else ../robo-control's venv.
set -eu
cd "$(dirname "$0")/.."
py=${PY:-${ROBO_CONTROL_DIR:-../robo-control}/.venv/bin/python}
[ -x "$py" ] || { echo "test_head_calibration: no Python at $py (PY=, ROBO_CONTROL_DIR=)" >&2; exit 1; }
OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 exec "$py" tools/test_head_calibration.py
