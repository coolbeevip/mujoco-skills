#!/bin/zsh
set -eu
cd -- "${0:A:h}"
exec "${MUJOCO_STUDIO_PYTHON:-python3}" ../../skills/mujoco/scripts/mujoco_viewer.py \
  "$PWD/scene.studio.xml" --backend studio --key ready --camera hero --paused
