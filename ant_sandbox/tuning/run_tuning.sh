#!/usr/bin/env bash
#runs every tuning trial (each setting x robot count x seed) in its own container and saves one coverage CSV and one log per trial
#usage: run_tuning.sh SETTINGS_FILE OUT_DIR, run on the host from anywhere, with options as environment variables:
#  ROBOTS="3 5"  SEEDS="1 2 3"  JOBS=2  DURATION=400  WORLD=tuning_arena.sdf  TARGET_X=50  TARGET_Y=50
#SETTINGS_FILE has one line per setting: name evaporation_rate deposit_amount scent_gain (lines starting with # are skipped)
set -euo pipefail

settings=$(realpath "$1")
out=$(realpath -m "$2")
mkdir -p "$out"
export OUT="$out"
export ROBOTS="${ROBOTS:-3 5}" SEEDS="${SEEDS:-1 2 3}" JOBS="${JOBS:-2}" DURATION="${DURATION:-400}"
#never more than 2 trials at once, each capped at 2 CPUs and 4 GB, so the laptop stays usable
if [ "$JOBS" -gt 2 ]; then JOBS=2; fi
#a trial whose simulation ran slower than half real time is invalid and is run again, up to 3 tries
export MIN_RTF="${MIN_RTF:-0.5}" TRIES="${TRIES:-3}"
#target off the map by default, so tuning measures pure spreading and nobody stops to go home
export WORLD="${WORLD:-tuning_arena.sdf}" TARGET_X="${TARGET_X:-50}" TARGET_Y="${TARGET_Y:-50}"
export WS="$HOME/ros2_ws"
export RENDER_GID=$(stat -c %g /dev/dri/renderD128) CARD_GID=$(stat -c %g /dev/dri/card1)

#one trial: start the simulation, wait for the clock, then the ants and the coverage logger, and stop once the logger has finished
run_trial() {
    local id=$1 name=$2 evap=$3 amount=$4 gain=$5 robots=$6 seed=$7
    local tag="${name}_r${robots}_s${seed}"
    #skip trials that already finished with a valid real-time factor, so a stopped sweep can be started again
    if grep -q "^valid" "$OUT/$tag.rtf" 2>/dev/null; then echo "skip $tag"; return; fi
    local try
    for try in $(seq "$TRIES"); do
    echo "start $tag (try $try)"
    #--network none plus its own domain and partition, so trials running side by side can never hear each other
    docker run --rm --name "tuning_$tag" --user 1000:1000 --network none --cpus=2 --memory=4g \
        --device /dev/dri --group-add "$RENDER_GID" --group-add "$CARD_GID" \
        -e ROS_DOMAIN_ID=$((id % 100 + 1)) -e GZ_PARTITION="trial$id" -e GZ_IP=127.0.0.1 \
        -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
        -v "$WS:/home/ubuntu/ros2_ws" -v "$OUT:/out" -w /home/ubuntu/ros2_ws ros2_ws-dev:latest \
        nice -n 10 timeout $((DURATION * 5 + 600)) bash -c "
        source /opt/ros/jazzy/setup.bash && source install/setup.bash
        ros2 launch ant_sandbox sandbox.launch.py headless:=true world:=$WORLD num_robots:=$robots seed:=$seed \
            evaporation_rate:=$evap target_x:=$TARGET_X target_y:=$TARGET_Y > /out/$tag.sim.log 2>&1 &
        #wait until Gazebo publishes the clock and the last robot has a lidar scan
        until timeout 5 ros2 topic echo --once /robot_$robots/scan --field header > /dev/null 2>&1; do sleep 3; done
        ros2 launch ant_controller ants.launch.py num_robots:=$robots seed:=$seed \
            deposit_amount:=$amount scent_gain:=$gain > /out/$tag.ants.log 2>&1 &
        #coverage time starts only once every controller is running, so a slow start does not count against a setting
        until [ \$(grep -c 'scan and odom_drift received' /out/$tag.ants.log) -ge $robots ]; do sleep 0.5; done
        #real-time factor = simulated seconds logged / wall seconds it took, measured over the logging part only
        wall_start=\$(date +%s.%N)
        ros2 run ant_sandbox coverage_logger --ros-args -p use_sim_time:=true -p num_robots:=$robots \
            -p duration:=$(printf %.1f $DURATION) -p output:=/out/$tag.csv
        wall_end=\$(date +%s.%N)
        sim=\$(tail -1 /out/$tag.csv | cut -d, -f1)
        python3 -c \"print(f'rtf {float(\$sim) / (\$wall_end - \$wall_start):.2f}')\"
    " > "$OUT/$tag.log" 2>&1 || echo "FAILED $tag (see $OUT/$tag.log)"
    local rtf
    rtf=$(grep -oP '^rtf \K[0-9.]+' "$OUT/$tag.log" || echo 0)
    if awk -v r="$rtf" -v m="$MIN_RTF" 'BEGIN{exit !(r >= m)}'; then
        echo "valid rtf $rtf" > "$OUT/$tag.rtf"
        break
    fi
    echo "invalid rtf $rtf (try $try)" > "$OUT/$tag.rtf"
    echo "INVALID $tag: real-time factor $rtf below $MIN_RTF, try $try of $TRIES"
    done
    #stale scan stops after every controller is running mean the machine was too busy for this trial, so they are counted next to the result
    echo "done  $tag: $(cat "$OUT/$tag.rtf"), $(grep -o 'coverage 120s.*' "$OUT/$tag.log" || echo 'no summary'), stale stops $(awk -v n=$robots '/odom_drift received/{r++} /scan is stale/ && r>=n{c++} END{print c+0}' "$OUT/$tag.ants.log" 2>/dev/null)"
}
export -f run_trial

#builds the list of trials, then runs JOBS of them at a time
id=0
while read -r name evap amount gain; do
    [[ -z "$name" || "$name" == \#* ]] && continue
    for robots in $ROBOTS; do
        for seed in $SEEDS; do
            id=$((id + 1))
            echo "$id $name $evap $amount $gain $robots $seed"
        done
    done
done < "$settings" | xargs -P "$JOBS" -L 1 bash -c 'run_trial "$@"' _
