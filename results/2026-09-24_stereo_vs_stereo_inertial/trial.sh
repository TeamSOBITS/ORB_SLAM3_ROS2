#!/bin/bash
# usage: trial.sh <mode> <outdir>
MODE=$1; OUT=$2; mkdir -p $OUT
source /opt/ros/humble/setup.bash; source ~/colcon_ws/install/setup.bash
cd ~
setsid ros2 launch orbslam3 orbslam3.launch.py mode:=$MODE > $OUT/launch.log 2>&1 &
LPID=$!
timeout 120 bash -c "until grep -q 'New Map created' $OUT/launch.log; do sleep 1; done" || { echo "no map"; }
setsid ros2 run orbslam3 odom_eval.py --ros-args -p csv_path:=$OUT/odom_eval.csv > $OUT/eval.log 2>&1 &
EPID=$!
sleep 2
echo "start moves $(date +%T)"
for m in "-x 1.0" "-x -1.0" "-w 30.0" "-y 0.5" "-y -0.5" "-w -30.0" "-x 1.0" "-x -1.0"; do
  timeout 90 ros2 run intball2_programs move_relative $m 2>&1 | grep -q Completed && echo "  $m ok $(date +%T)" || echo "  $m FAILED"
done
sleep 5
kill -INT -$EPID; sleep 2; kill -INT -$LPID
timeout 30 bash -c "while kill -0 $LPID 2>/dev/null || kill -0 $EPID 2>/dev/null; do sleep 1; done"
ps -eo pid,args | grep -E "lib/orbslam3/|rviz2 -d|odom_eval" | grep -v grep && echo "LEFTOVER" || echo "stopped cleanly"
