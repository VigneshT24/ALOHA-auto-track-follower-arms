#!/usr/bin/env bash
# Create the simulator environment and fetch the pinned ALOHA model (needs internet once).
set -euo pipefail
cd "$(dirname "$0")"
COMMIT=79a68d43c43bf2a2b281495be4c0fe7759506db2
if [ ! -f .venv/bin/activate ]; then "${PYTHON:-/usr/bin/python3}" -m venv .venv; fi
.venv/bin/python -m pip install -q -r requirements.txt
if [ ! -f third_party/mujoco_menagerie/.ready-$COMMIT ]; then
  rm -rf third_party/mujoco_menagerie
  git clone -q --filter=blob:none --no-checkout https://github.com/google-deepmind/mujoco_menagerie.git third_party/mujoco_menagerie
  git -C third_party/mujoco_menagerie sparse-checkout set aloha
  git -C third_party/mujoco_menagerie checkout -q "$COMMIT"
  touch "third_party/mujoco_menagerie/.ready-$COMMIT"
fi
.venv/bin/python -m pytest -q -p no:cacheprovider test_sim.py
