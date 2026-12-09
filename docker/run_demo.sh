#!/usr/bin/env bash
# Headless GMPC demo: runs docker/gmpc_demo.py and prints "[demo] RESULT: PASS|FAIL"
set -o pipefail
cd /workspace/GMPC-Tracking-Control
mkdir -p "${OUT_DIR:-/out}"
python -c "import casadi, manifpy, pybullet; print('[demo] casadi', casadi.__version__, '| pybullet API', pybullet.getAPIVersion())"
python docker/gmpc_demo.py
rc=$?
if [ $rc -ne 0 ]; then echo "[demo] RESULT: FAIL (exit code $rc)"; fi
exit $rc
