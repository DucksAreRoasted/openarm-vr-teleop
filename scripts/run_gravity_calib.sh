#!/usr/bin/env bash
# Build and run automatic gravity calibration trajectory (logs only).
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
if [[ ( "${1:-}" == --joint-jog* || "${1:-}" == --j5-* || "${1:-}" == --friction* ) && -z "${ROS_DISTRO:-}" && -f /opt/ros/humble/setup.bash ]]; then
  set +u
  source /opt/ros/humble/setup.bash
  set -u
fi
if [[ ! -f build/openarm_gravity_calib ]]; then
  cmake -S . -B build
fi
cmake --build build --target openarm_gravity_calib -j"$(nproc)"
export OPENARM_ROOT="$ROOT"
export OPENARM_URDF="${OPENARM_URDF:-$ROOT/assets/v1.urdf}"
export OPENARM_GRAVITY_YAML="${OPENARM_GRAVITY_YAML:-$ROOT/config/gravity_comp.yaml}"
export OPENARM_ZERO_G_LOG_DIR="${OPENARM_ZERO_G_LOG_DIR:-$ROOT/recordings/gravity}"
export OPENARM_LEFT_FOLLOWER_CAN="${OPENARM_LEFT_FOLLOWER_CAN:-can1}"
export OPENARM_RIGHT_FOLLOWER_CAN="${OPENARM_RIGHT_FOLLOWER_CAN:-can0}"
if [[ "${1:-}" == --joint-jog* || "${1:-}" == --j5-* ]]; then
  exec "$ROOT/build/openarm_gravity_calib" "$@"
fi
mkdir -p "$OPENARM_ZERO_G_LOG_DIR"
echo "[calib] left=${OPENARM_LEFT_FOLLOWER_CAN} right=${OPENARM_RIGHT_FOLLOWER_CAN}"
exec "$ROOT/build/openarm_gravity_calib" "$@"
