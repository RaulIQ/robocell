#!/bin/bash
set -eo pipefail
if [ "$#" -lt 3 ]; then
  echo "Expected a mode, a fresh relative directory and workloads" >&2
  exit 1
fi
source install/setup.bash
bench=$PWD/docs/mapping/transfer
work=$(mktemp -d)
share=$work/share/robocell_sim
mkdir -p "$work/share/ament_index/resource_index/packages" "$share"
touch "$work/share/ament_index/resource_index/packages/robocell_sim"
cp -r src/robocell_sim/launch "$share/"
ln -s "$PWD"/src/robocell_sim/{config,models,maps,rviz,package.xml} "$share/"
ln -s "$PWD/install/robocell_sim/lib" "$work/lib"
cp -r src/robocell_sim/robocell_sim "$work/"
cp "$bench/filmed.py" "$work/robocell_sim/ros/implementations/camera/"
g++ -O2 -std=c++17 -shared -fPIC "$bench/trace.cpp" -o "$work/trace.so"
export AMENT_PREFIX_PATH=$work:$AMENT_PREFIX_PATH
export PYTHONPATH=$work:$PWD:$PYTHONPATH
export ROS_DOMAIN_ID=77
unset ROBOCELL_RGB_TRACE ROBOCELL_CAMERA_MEMORY
export ROBOCELL_CAMERA_RELAY=false
export TRANSFER_MODE=$1
case $TRANSFER_MODE in
  baseline|direct|shared|composed|relay|shm) ;;
  *) echo "Unknown camera transport $TRANSFER_MODE" >&2; exit 1 ;;
esac
if [ "$TRANSFER_MODE" = relay ]; then
  export ROBOCELL_CAMERA_RELAY=true
elif [ "$TRANSFER_MODE" = shared ] || [ "$TRANSFER_MODE" = composed ]; then
  export TRANSFER_MEMORY=$(mktemp -d /dev/shm/robocell.XXXXXX)
  trap 'unlink "$TRANSFER_MEMORY/rgb"; unlink "$TRANSFER_MEMORY/depth"; rmdir "$TRANSFER_MEMORY"' EXIT
  truncate -s 6220808 "$TRANSFER_MEMORY/rgb"
  truncate -s 1843208 "$TRANSFER_MEMORY/depth"
  cmake -S "$bench/bridge" -B "$work/build" -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$work/trial" > "$work/configure.log"
  cmake --build "$work/build" -j2 --target install | tail -6
  export AMENT_PREFIX_PATH=$work/trial:$AMENT_PREFIX_PATH
  export LD_LIBRARY_PATH=$work/trial/lib:$LD_LIBRARY_PATH
  sed -i 's@Image, path, 5@Image, "/transfer" + path, 5@' "$work/robocell_sim/ros/implementations/wiring/wired.py"
  if [ "$TRANSFER_MODE" = shared ]; then
    sed -i "/<node_container /i\  <node pkg=\"transfer_trial\" exec=\"transfer\" launch-prefix=\"env LD_PRELOAD=$work/trace.so TRANSFER_TRACE=\$(env TRANSFER_OUTPUT)/publisher.log\"/>" "$share/launch/rtabmap.launch.xml"
  else
    sed -i '/<node_container /a\    <composable_node pkg="transfer_trial" plugin="trial::Camera" name="transfer"><extra_arg name="use_intra_process_comms" value="true"/></composable_node>' "$share/launch/rtabmap.launch.xml"
  fi
fi
sed -i "s@<node_container pkg=@<node_container launch-prefix=\"env LD_PRELOAD=$work/trace.so TRANSFER_TRACE=\$(env TRANSFER_OUTPUT)/component.log\" pkg=@" "$share/launch/rtabmap.launch.xml"
sed -i "s@<node pkg=\"robocell_sim\" exec=\"main.py\"@<node launch-prefix=\"env LD_PRELOAD=$work/trace.so TRANSFER_TRACE=\$(env TRANSFER_OUTPUT)/sim.log\" pkg=\"robocell_sim\" exec=\"main.py\"@" "$share/launch/workshop.launch.xml"
shift
base=$PWD/$1
shift
run_workload() (
  trial=$1
  case $trial in
    stationary|moving|outage) ;;
    *) echo "Unknown workload $trial" >&2; exit 1 ;;
  esac
  export TRANSFER_OUTPUT=$base/$trial
  export TRANSFER_LOG=$TRANSFER_OUTPUT/render.log
  mkdir -p "$base"
  mkdir "$TRANSFER_OUTPUT"
  if [ "$TRANSFER_MODE" = shm ]; then
    touch "$TRANSFER_OUTPUT/shm"
    source "$bench/shm.sh"
  fi
  if [ "$TRANSFER_MODE" = composed ]; then
    export ROBOCELL_RGB_TRACE=$TRANSFER_OUTPUT/component.log
  fi
  echo "Starting $TRANSFER_MODE $trial"
  case $trial in
    stationary)
      env --default-signal=INT ros2 launch robocell_sim follow.launch.xml \
        fake_target:=true scan_source:=depth slam:=true depth_cloud:=true \
        interactive_rgbd:=true headless:=true rviz:=false teleop:=false \
        landmarks:=true seed:=205 duration:=160 rtabmap_database:="$work/rtabmap.db" \
        > "$TRANSFER_OUTPUT/launch.log" 2>&1 &
      pid=$!
      status=0
      python -m docs.mapping.transfer.stationary "$TRANSFER_OUTPUT" || status=$?
      kill -INT "$pid"
      wait "$pid" || true
      if [ "$status" -ne 0 ]; then exit "$status"; fi
      ;;
    moving)
      python -m docs.following.validate --scenario frame_pacing --seed 198 \
        --profile --interactive-rgbd --visual-fusion --output "$TRANSFER_OUTPUT/result"
      ;;
    outage)
      python -m docs.following.camera_outage --seed 175 --output "$TRANSFER_OUTPUT/result"
      ;;
  esac
  if [ "$trial" != outage ]; then
    python -m docs.mapping.transfer.measure "$TRANSFER_OUTPUT" > "$TRANSFER_OUTPUT/metrics.json"
  fi
)
for trial in "$@"; do
  run_workload "$trial"
done
