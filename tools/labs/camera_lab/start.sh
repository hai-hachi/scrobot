#!/usr/bin/env bash
# Fresh Camera Lab. No dependency on the former Perception Labs.
set -euo pipefail
DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WS="${SCROBOT_WS:-$(cd -- "$DIR/../.." && pwd)}"
if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
  echo "Missing ROS 2 Jazzy: /opt/ros/jazzy/setup.bash" >&2
  exit 2
fi
set +u
source /opt/ros/jazzy/setup.bash
if [[ -f "$WS/install/setup.bash" ]]; then
  source "$WS/install/setup.bash"
fi
set -u
for command in gz ros2 python3; do
  if ! command -v "$command" >/dev/null 2>&1; then
    echo "Required command not found: $command" >&2
    exit 2
  fi
done
if ! python3 -c 'from gz.transport13 import Node; from gz.msgs10.pose_pb2 import Pose; from gz.msgs10.boolean_pb2 import Boolean; from gz.msgs10.pose_v_pb2 import Pose_V' >/dev/null 2>&1; then
  echo "NOTE: AprilTags pose placement/sweeps need Gazebo Transport and Messages Python bindings; install with: sudo apt install python3-gz-transport13 python3-gz-msgs10" >&2
fi
printf 'Starting standalone Camera & AprilTags Lab (new browser tab opens by default).\n'
printf 'Camera mode uses RGB/depth bridge; AprilTags mode also starts the detector.\n'
exec python3 "$DIR/server.py" "$@"
