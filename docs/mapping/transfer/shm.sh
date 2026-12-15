#!/bin/bash
set -eo pipefail
release_camera_rings() {
  local stream
  for stream in rgb depth rgb_info depth_info; do
    if [ -f "$ROBOCELL_CAMERA_MEMORY/$stream" ]; then
      unlink "$ROBOCELL_CAMERA_MEMORY/$stream"
    fi
  done
  rmdir "$ROBOCELL_CAMERA_MEMORY"
}
ROBOCELL_CAMERA_MEMORY=$(mktemp -d /dev/shm/robocell.XXXXXX)
export ROBOCELL_CAMERA_MEMORY
export ROBOCELL_CAMERA_RELAY=true
trap release_camera_rings EXIT
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  "$@"
fi
