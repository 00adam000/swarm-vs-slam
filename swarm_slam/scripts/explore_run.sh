#!/bin/bash
# explore_run.sh - one unattended run for ONE SLAM robot on drifted odometry:
#   swarm_sim  ->  swarm_slam drift.launch.py  ->  swarm_slam slam_bringup.launch.py  ->  a driver:
#     explorer  pheromone_grid hybrid_swarm_coordination.launch.py (w_scent 0, launch_bringup false);
#               the run ends when it has had no frontier left for 40 s
#     route     swarm_slam scripts/drive_route.py: the fixed waypoint route for the maze (Task 2/3);
#               the run ends when the route is finished
# At the end (or at the time limit) it saves the map, runs map_report.py, counts Nav2 events,
# writes summary.txt and stops everything it started.
#
# Usage:  explore_run.sh MAZE [LIDAR] [MAX_MINUTES] [TAG] [DRIVER]
#   MAZE         maze_1 | maze_2 | maze_3
#   LIDAR        3.5 (cheap robot, default) or 12.0 (expensive robot)
#   MAX_MINUTES  wall-clock limit (default 25)
#   TAG          optional label for the output folder, e.g. baseline or tuned1 (- for none)
#   DRIVER       explorer (default) or route
# Output: ~/slam_runs/explore/<maze>_lidar<L>_drift_<driver>[_TAG]_<date>/
#   sim.log drift.log slam.log explorer.log|route.log  map.pgm map.yaml map_view.png
#   report.txt summary.txt
# Press Ctrl+C at any time: it stops everything it started.
set -u
MAZE=${1:?usage: explore_run.sh maze_1|maze_2|maze_3 [lidar 3.5|12.0] [max_minutes] [tag]}
LIDAR=${2:-3.5}
MAXMIN=${3:-25}
TAG=${4:-}
[ "$TAG" = "-" ] && TAG=
DRIVER=${5:-explorer}
case $DRIVER in explorer|route) ;; *) echo "driver must be explorer or route"; exit 1;; esac
case $MAZE in maze_1|maze_2|maze_3) ;; *) echo "maze must be maze_1, maze_2 or maze_3"; exit 1;; esac
if [ "$LIDAR" = "12.0" ] || [ "$LIDAR" = "12" ]; then SETUP=expensive; LIDAR=12.0; else SETUP=slam_swarm; LIDAR=3.5; fi
NAME=${MAZE}_lidar${LIDAR}_drift_${DRIVER}${TAG:+_$TAG}_$(date +%m%d_%H%M)
OUT=~/slam_runs/explore/$NAME
mkdir -p "$OUT"
set +u; source /opt/ros/jazzy/setup.bash; source ~/team_ws/install/setup.bash; set -u

if pgrep -f "ros2 launch|gz sim" > /dev/null; then
  echo "STOP: something is still running. Press Ctrl+C in the other tabs first:"
  pgrep -af "ros2 launch|gz sim" | head -5
  exit 1
fi

PIDS=()
start() {   # start NAME COMMAND...   (own process group, output to $OUT/NAME.log)
  local name=$1; shift
  setsid "$@" > "$OUT/$name.log" 2>&1 &
  PIDS+=($!)
  echo "  started $name"
}
stop_all() {
  local i p
  for (( i=${#PIDS[@]}-1; i>=0; i-- )); do kill -INT -- -${PIDS[i]} 2>/dev/null; done
  sleep 8
  for p in "${PIDS[@]}"; do kill -9 -- -$p 2>/dev/null; done
  pkill -9 -f "gz sim" 2>/dev/null
  pkill -9 -f "/opt/ros/jazzy/lib/|team_ws/install/|drive_route.py" 2>/dev/null   # stray nodes
  PIDS=()
  echo "  everything stopped"
}
trap 'echo; echo "Ctrl+C: stopping everything"; stop_all; exit 1' INT TERM
trap '[ ${#PIDS[@]} -gt 0 ] && { echo; echo "script stopped early: stopping everything"; stop_all; }' EXIT
sim_sec() { timeout 15 ros2 topic echo /clock --once --field clock.sec 2>/dev/null | grep -m1 -E '^[0-9]+$'; }
stamp() { sed -E 's/.*\[([0-9]+\.[0-9]+)\].*/\1/'; }

echo "== $NAME  (setup=$SETUP, lidar=$LIDAR m, drifted odometry, driver=$DRIVER, limit $MAXMIN min)"
echo "   output: $OUT"
ros2 daemon stop > /dev/null 2>&1; ros2 daemon start > /dev/null 2>&1

start sim env LIBGL_ALWAYS_SOFTWARE=1 nice -n 10 ros2 launch swarm_sim sim.launch.py \
  setup:=$SETUP num_robots:=1 world:=$MAZE headless:=true
sleep 25
start drift ros2 launch swarm_slam drift.launch.py num_robots:=1
sleep 10
grep -q "anchored" "$OUT/drift.log" && echo "  drifted odometry anchored" || echo "  WARNING: drift not anchored yet (continuing)"

for try in 1 2 3; do
  start slam ros2 launch swarm_slam slam_bringup.launch.py num_robots:=1 lidar_range:=$LIDAR \
    odom_frame:=odom_drift odom_topic:=odom_drift
  for s in $(seq 1 45); do
    sleep 2
    grep -q "Managed nodes are active" "$OUT/slam.log" && break
    grep -qiE "Failed to bring up|Aborting bringup|Failed to change state" "$OUT/slam.log" && break
  done
  if grep -q "Managed nodes are active" "$OUT/slam.log"; then echo "  SLAM + Nav2 active (try $try)"; break; fi
  echo "  SLAM + Nav2 bringup failed (try $try), restarting it"
  last=$(( ${#PIDS[@]} - 1 ))
  kill -INT -- -${PIDS[last]} 2>/dev/null; sleep 5; kill -9 -- -${PIDS[last]} 2>/dev/null
  unset 'PIDS[last]'; PIDS=("${PIDS[@]}")
  mv "$OUT/slam.log" "$OUT/slam_failed_try$try.log"
done
grep -q "Managed nodes are active" "$OUT/slam.log" 2>/dev/null || { echo "STOP: SLAM + Nav2 did not come up"; stop_all; exit 1; }

# SLAM-side metrics for the team table (Task 5): one CSV row per robot
start metrics ros2 run swarm_slam slam_metrics --ros-args -p run_id:=${RUN_ID:-$NAME} -p num_robots:=1 \
  -p maze:=$MAZE -p use_sim_time:=true -p output:=$OUT/slam_metrics.csv
if [ "$DRIVER" = route ]; then
  start route python3 -u ~/team_ws/src/swarm-vs-slam/swarm_slam/scripts/drive_route.py "$MAZE" \
    --odom odom_drift --timeout 300 --save "$OUT/map_live"
  LOG=$OUT/route.log
else
  start explorer ros2 launch pheromone_grid hybrid_swarm_coordination.launch.py num_robots:=1 \
    w_scent:=0.0 launch_bringup:=false
  LOG=$OUT/explorer.log
fi
T0=$(date +%s); S0=$(sim_sec)
END=running; streak=0; goals=0
echo "  driving (Ctrl+C stops everything)..."
while :; do
  sleep 10
  el=$(( $(date +%s) - T0 ))
  if [ "$DRIVER" = route ]; then
    goals=$(grep -c "=== waypoint" "$LOG")
    printf "\r  %5d s   waypoints done: %3d   " "$el" "$goals"
    grep -q "\[drive_route\] done\|not ready after" "$LOG" && { END=finished; break; }
    pgrep -f drive_route.py > /dev/null || { END=driver_stopped; break; }
  else
    goals=$(grep -c "goal #" "$LOG")
    lastline=$(grep -E "goal #|no reachable" "$LOG" | tail -1)
    if echo "$lastline" | grep -q "no reachable"; then streak=$((streak + 1)); else streak=0; fi
    printf "\r  %5d s   goals sent: %3d   %-25s" "$el" "$goals" "$([ $streak -gt 0 ] && echo 'no frontier left...')"
    [ $streak -ge 4 ] && { END=finished; break; }
  fi
  [ $el -ge $((MAXMIN * 60)) ] && { END=time_limit; break; }
  pgrep -f "gz sim" > /dev/null || { END=sim_stopped; break; }
done
echo
S1=$(sim_sec)

# driving time: explorer = first goal -> first "no reachable" after the last goal (log time
# stamps); route = sim time reported by drive_route
explore_s=unknown
if [ "$DRIVER" = route ]; then
  explore_s=$(grep "\[drive_route\] done" "$LOG" | sed -E 's/.*, ([0-9]+) s sim time.*/\1/')
  [ -n "$explore_s" ] || explore_s=unknown
else
  g1=$(grep -m1 "goal #" "$LOG" | stamp)
  lastn=$(grep -n "goal #" "$LOG" | tail -1 | cut -d: -f1)
  if [ "$END" = finished ] && [ -n "$g1" ] && [ -n "$lastn" ]; then
    e1=$(awk -v n="$lastn" 'NR > n && /no reachable/ {print; exit}' "$LOG" | stamp)
    [ -n "$e1" ] && explore_s=$(python3 -c "print(round($e1 - $g1))")
  fi
fi
simt=unknown; [ -n "$S0" ] && [ -n "$S1" ] && simt=$((S1 - S0))

echo "  saving the map"
if ros2 run nav2_map_server map_saver_cli -t /robot_1/map -f "$OUT/map" --ros-args \
  -p map_subscribe_transient_local:=true -p save_map_timeout:=20.0 > "$OUT/map_saver.log" 2>&1; then
  echo "  map saved"
elif [ -f "$OUT/map_live.pgm" ]; then
  cp "$OUT/map_live.pgm" "$OUT/map.pgm"; sed 's/map_live.pgm/map.pgm/' "$OUT/map_live.yaml" > "$OUT/map.yaml"
  echo "  map_saver failed: using the last map drive_route saved"
else
  echo "  WARNING: map not saved (see map_saver.log)"
fi
drift_err=$(grep "odometry error" "$OUT/drift.log" | tail -1 | sed 's/.*odometry error so far //')
stop_all

python3 ~/team_ws/src/swarm-vs-slam/swarm_slam/scripts/map_report.py "$OUT/map" "$MAZE" > "$OUT/report.txt" 2>&1
c() { grep -ciE "$1" "$2" 2>/dev/null; }
cat > "$OUT/summary.txt" << EOF
run                       : $NAME
maze / setup / lidar      : $MAZE / $SETUP / $LIDAR m, drifted odometry, driver $DRIVER
ended                     : $END
goals / waypoints         : $goals
driving time              : $explore_s s
sim time while exploring  : $simt s (includes the 40 s end check)
odometry error at the end : ${drift_err:-unknown}
Nav2 goals succeeded      : $(c "Goal succeeded" "$OUT/slam.log")
Nav2 goals failed         : $(c "Goal failed" "$OUT/slam.log")
Nav2 goals canceled       : $(c "Goal canceled" "$OUT/slam.log")
recoveries (spin/backup)  : $(c "Running spin|Running backup" "$OUT/slam.log")
failed to make progress   : $(c "Failed to make progress" "$OUT/slam.log")
collision ahead (RPP)     : $(c "collision ahead|detected collision" "$OUT/slam.log")
planner failures          : $(c "Failed to create plan|outside bounds|no valid path" "$OUT/slam.log")
explorer blacklisted      : $(c "blacklist" "$OUT/explorer.log")
$(grep -E "=== waypoint|\[drive_route\] done" "$OUT/route.log" 2>/dev/null)
$(grep -E "known area|coverage|outside maze" "$OUT/report.txt")
--- slam_metrics.csv (for the team table) ---
$(cat "$OUT/slam_metrics.csv" 2>/dev/null)
EOF
mkdir -p ~/slam_runs/metrics; cp "$OUT/slam_metrics.csv" ~/slam_runs/metrics/$NAME.csv 2>/dev/null || true
echo; echo "================ SUMMARY ================"; cat "$OUT/summary.txt"
echo "picture: $OUT/map_view.png"
