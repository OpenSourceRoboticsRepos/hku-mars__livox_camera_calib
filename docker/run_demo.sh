#!/bin/bash
# Headless livox_camera_calib demo: bags in /data/livox_ros1/*.bag (Koide livox dataset, ROS1), results in /out.
set -e
source /catkin_ws/devel/setup.bash
export OUT=${OUT:-/out}
mkdir -p "$OUT/scenes"
PORT=${ROS_PORT:-11696}
export ROS_MASTER_URI=http://localhost:$PORT
roscore -p $PORT > "$OUT/roscore.log" 2>&1 &
RC_PID=$!
trap 'kill $RC_PID 2>/dev/null || true' EXIT
BAGS=$(ls /data/livox_ros1/*.bag 2>/dev/null || ls /data/*.bag)
for b in $BAGS; do
  n=$(basename "$b" .bag)
  if [ -n "$SCENES" ] && ! echo " $SCENES " | grep -q " $n "; then continue; fi
  if [ ! -f "$OUT/scenes/$n/scene.pcd" ]; then
    python3 /catkin_ws/src/livox_camera_calib/docker/prepare_scene.py "$b" "$OUT/scenes/$n" "${ACCUM_SEC:-30}"
  fi
done
uptime | sed 's/^/[demo] host load: /'
python3 /catkin_ws/src/livox_camera_calib/docker/eval_trials.py
uptime | sed 's/^/[demo] host load: /'
