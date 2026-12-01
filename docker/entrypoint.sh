#!/usr/bin/env bash
set -eo pipefail
groups=$(id -G ubuntu | tr ' ' ',')
for device in /dev/dri/renderD*; do
    if [[ -e "$device" ]]; then
        groups+=",$(stat -c '%g' "$device")"
    fi
done
exec setpriv --reuid=ubuntu --regid=ubuntu --groups="$groups" \
    env HOME=/home/ubuntu USER=ubuntu LOGNAME=ubuntu \
    /ros_entrypoint.sh "$@"
