#!/bin/bash
# Headless FUEL exploration demo: for each map, launch the CPU simulator + FUEL (exploration.launch
# without RViz), trigger exploration like the README's RViz "2D Nav Goal", run until the FSM reports
# FINISH (no frontier left), then print exploration time, distance, known volume and clearance.
#   MAPS="office office2 office3 pillar" TIMEOUT=400 /opt/demo/run_demo.sh
source /opt/ros/noetic/setup.bash
source /catkin_ws/devel/setup.bash
export ROS_MASTER_URI=${ROS_MASTER_URI:-http://localhost:11304}
PORT=${ROS_MASTER_URI##*:}
MAPS=${MAPS:-office}
TIMEOUT=${TIMEOUT:-400}
OUT=${OUT:-/tmp/fuel_demo}
CURVE=/home/boboyu/workspaces/plan_ws/src/fast_planner/exploration_manager/resource/curve1.txt
mkdir -p "$OUT"
roscore -p "$PORT" > "$OUT/roscore.log" 2>&1 &
CORE=$!
for i in $(seq 1 30); do rostopic list >/dev/null 2>&1 && break; sleep 1; done

pass=0; n=0
for map in $MAPS; do
  n=$((n+1))
  echo "[demo] ---- exploring $map.pcd ----"
  rm -f "$CURVE"; rosparam delete / >/dev/null 2>&1
  stdbuf -oL roslaunch /opt/demo/launch/explore.launch map:=$map > "$OUT/$map.launch.log" 2>&1 &
  LP=$!
  python3 /opt/demo/monitor.py _label:=$map _launch_log:=$OUT/$map.launch.log _timeout:=$TIMEOUT \
      _pcd:=/catkin_ws/src/FUEL/uav_simulator/map_generator/resource/$map.pcd _traj_csv:=$OUT/$map.traj.csv \
      2>&1 | grep -a '^\[trial\]\|^\[demo\]' | tee "$OUT/$map.result"
  grep -q PASS "$OUT/$map.result" && pass=$((pass+1))
  cp -f "$CURVE" "$OUT/$map.curve.txt" 2>/dev/null
  kill -INT $LP; wait $LP 2>/dev/null
  sleep 3
done
kill -INT $CORE; wait $CORE 2>/dev/null
if [ "$pass" -eq "$n" ]; then echo "[demo] RESULT: PASS ($pass/$n maps fully explored)"; exit 0
else echo "[demo] RESULT: FAIL ($pass/$n maps fully explored)"; exit 1; fi
