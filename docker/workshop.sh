#!/usr/bin/env bash
set -eo pipefail
mode=${ROBOCELL_MODE:-workshop}
source_scan=${ROBOCELL_SCAN_SOURCE:-depth}
case "$mode" in
    workshop|mapping|follow) ;;
    cube)
        mode=follow
        set -- fake_target:=true "$@"
        if [[ "$source_scan" == depth ]]; then
            set -- slam:=true "$@"
        fi
        ;;
    *)
        printf 'Invalid ROBOCELL_MODE "%s", expected workshop, mapping, follow or cube\n' "$mode" >&2
        exit 2
        ;;
esac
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
validate_boolean() {
    case "$2" in
        true|false) ;;
        *)
            printf 'Invalid %s "%s", expected true or false\n' "$1" "$2" >&2
            exit 2
            ;;
    esac
}
validate_boolean ROBOCELL_LOCALIZE "$localize"
validate_boolean ROBOCELL_RECOVER "$recover"
validate_boolean ROBOCELL_LANDMARKS "$landmarks"
if [[ "$localize" == true && "$recover" == true ]]; then
    printf 'Cannot enable ROBOCELL_LOCALIZE and ROBOCELL_RECOVER together\n' >&2
    exit 2
fi
set -- "landmarks:=$landmarks" "$@"
if [[ "$source_scan" == depth && "$mode" != workshop ]]; then
    if [[ "$localize" == true ]]; then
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
    elif [[ -z "$database" ]]; then
        mkdir -p /ws/log
        database=$(mktemp --suffix=.db /ws/log/rtabmap.XXXXXX)
        rm -- "$database"
    fi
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
elif [[ "$localize" == true || "$recover" == true ]]; then
    printf 'ROBOCELL_LOCALIZE and ROBOCELL_RECOVER require depth scans in mapping, follow or cube mode\n' >&2
    exit 2
fi
cd /ws
source /opt/ros/jazzy/setup.bash
python -m colcon build --symlink-install --packages-up-to robocell_sim
source install/setup.bash
exec ros2 launch robocell_sim "$mode.launch.xml" "scan_source:=$source_scan" "$@"
