#!/usr/bin/env bash
set -eo pipefail
mode=${ROBOCELL_MODE:-workshop}
case "$mode" in
    workshop|mapping|follow) ;;
    cube)
        mode=follow
        set -- fake_target:=true "$@"
        if [[ "${ROBOCELL_SCAN_SOURCE:-lidar}" == depth ]]; then
            set -- slam:=true "$@"
        fi
        ;;
    *)
        printf 'Invalid ROBOCELL_MODE "%s", expected workshop, mapping, follow or cube\n' "$mode" >&2
        exit 2
        ;;
esac
source_scan=${ROBOCELL_SCAN_SOURCE:-lidar}
case "$source_scan" in
    lidar|depth) ;;
    *)
        printf 'Invalid ROBOCELL_SCAN_SOURCE "%s", expected lidar or depth\n' "$source_scan" >&2
        exit 2
        ;;
esac
localize=${ROBOCELL_LOCALIZE:-false}
recover=${ROBOCELL_RECOVER:-false}
landmarks=${ROBOCELL_LANDMARKS:-false}
database=${ROBOCELL_RTABMAP_DATABASE:-}
case "$localize" in
    false)
        if [[ -z "$database" ]]; then
            mkdir -p /ws/log
            database=$(mktemp --suffix=.db /ws/log/rtabmap.XXXXXX)
            rm -- "$database"
        fi
        ;;
    true)
        if [[ "$source_scan" != depth || "$mode" == workshop ]]; then
            printf 'ROBOCELL_LOCALIZE=true requires depth scans and mapping, follow or cube mode\n' >&2
            exit 2
        fi
        if [[ -z "$database" ]]; then
            reference=/ws/src/robocell_sim/maps/workshop-depth.db
            if [[ ! -s "$reference" ]]; then
                printf 'Bundled RTAB-Map database %s is missing or empty\n' "$reference" >&2
                exit 2
            fi
            database=$(mktemp --suffix=.db /tmp/robocell-rtabmap.XXXXXX)
            cp -- "$reference" "$database"
        elif [[ ! -s "$database" ]]; then
            printf 'RTAB-Map database %s is missing or empty\n' "$database" >&2
            exit 2
        fi
        ;;
    *)
        printf 'Invalid ROBOCELL_LOCALIZE "%s", expected true or false\n' "$localize" >&2
        exit 2
        ;;
esac
case "$recover" in
    false) ;;
    true)
        if [[ "$source_scan" != depth || "$mode" == workshop || "$localize" == true ]]; then
            printf 'ROBOCELL_RECOVER=true requires depth mapping\n' >&2
            exit 2
        fi
        ;;
    *)
        printf 'Invalid ROBOCELL_RECOVER "%s", expected true or false\n' "$recover" >&2
        exit 2
        ;;
esac
case "$landmarks" in
    true|false) ;;
    *)
        printf 'Invalid ROBOCELL_LANDMARKS "%s", expected true or false\n' "$landmarks" >&2
        exit 2
        ;;
esac
set -- "landmarks:=$landmarks" "$@"
if [[ "$source_scan" == depth && "$mode" != workshop ]]; then
    mkdir -p -- "$(dirname -- "$database")"
    printf 'RTAB-Map database: %s\n' "$database"
    cloud=${ROBOCELL_DEPTH_CLOUD:-}
    case "$cloud" in
        '')
            cloud=false
            if [[ ! -s "$database" ]]; then
                cloud=true
            fi
            ;;
        true|false) ;;
        *)
            printf 'Invalid ROBOCELL_DEPTH_CLOUD "%s", expected true or false\n' "$cloud" >&2
            exit 2
            ;;
    esac
    set -- "depth_cloud:=$cloud" "recover:=$recover" "localize:=$localize" "rtabmap_database:=$database" "$@"
fi
cd /ws
source /opt/ros/jazzy/setup.bash
python -m colcon build --symlink-install --packages-up-to robocell_sim
source install/setup.bash
exec ros2 launch robocell_sim "$mode.launch.xml" "scan_source:=$source_scan" "$@"
