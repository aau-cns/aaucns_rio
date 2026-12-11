#!/bin/bash
# Headless demo: replay the AAU radar-inertial bags (awr_6, awr_7) through the
# EKF (aaucns_rio_replay_node) and the factor-graph backend from the IROS 2024
# paper (aaucns_rio_fg_replay_node), then score each trajectory against the
# Vicon ground truth contained in the bags (SE(3)-aligned ATE).
# Prints "[demo] RESULT: PASS|FAIL" and exits 0|1.
#
# Env: DEMO_BAGS="awr_6 awr_7"  DEMO_BACKENDS="ekf fg"  DEMO_ATE_MAX=1.0 (m)
#      DEMO_TIMEOUT=900 (s per run)  ROS_MASTER_PORT=11383
set -u
source /opt/ros/noetic/setup.bash
source "${CATKIN_WS:-/root/catkin_ws}/devel/setup.bash"

BAGS=${DEMO_BAGS:-"awr_6 awr_7"}
BACKENDS=${DEMO_BACKENDS:-"ekf fg"}
ATE_MAX=${DEMO_ATE_MAX:-1.0}
TIMEOUT=${DEMO_TIMEOUT:-900}
PORT=${ROS_MASTER_PORT:-11383}
BAG_DIR=${DEMO_BAG_DIR:-/data/bags}
OUT=${DEMO_OUT:-/data/out}
CFG_SRC=${CATKIN_WS:-/root/catkin_ws}/src/aaucns_rio/config/config.yaml
mkdir -p "$OUT" "$BAG_DIR"

export ROS_MASTER_URI=http://localhost:${PORT}
export ROS_HOSTNAME=localhost
roscore -p "$PORT" > "$OUT/roscore.log" 2>&1 &
ROSCORE_PID=$!
for i in $(seq 1 30); do rostopic list >/dev/null 2>&1 && break; sleep 1; done

fail=0
summary=()
for bag in $BAGS; do
    if [ ! -f "$BAG_DIR/$bag.bag" ]; then
        echo "[demo] downloading $bag.bag"
        curl -fsSL -o "$BAG_DIR/$bag.bag" "https://cns-data.aau.at/rio_dataset/$bag.bag" || { echo "[demo] download failed"; fail=1; continue; }
    fi
    # The config ships with the initial quaternion for awr_6; awr_7's is
    # given commented out in the same file.
    for be in $BACKENDS; do
        run="$OUT/${be}_${bag}"; mkdir -p "$run"; cd "$run"
        cp "$CFG_SRC" config.yaml
        if [ "$bag" = "awr_7" ]; then
            sed -i 's/^qw: 0.999824/qw: 0.999863/; s/^qx: -0.000124/qx: -0.001926/; s/^qy: -0.015638/qy: -0.014326/; s/^qz: -0.010378/qz: -0.008075/' config.yaml
        fi
        if [ "$be" = "ekf" ]; then
            cmd=(rosrun aaucns_rio aaucns_rio_replay_node "$BAG_DIR/$bag.bag")
            outbag="replayed_$bag.bag"
        else
            cmd=(rosrun aaucns_rio aaucns_rio_fg_replay_node "$BAG_DIR/$bag.bag" config.yaml)
            outbag="replayed_fg_$bag.bag"
        fi
        echo "[demo] === $be on $bag: ${cmd[*]}"
        t0=$(date +%s.%N)
        timeout "$TIMEOUT" "${cmd[@]}" > run.log 2>&1
        rc=$?
        t1=$(date +%s.%N)
        grep -v "No features found" run.log | tail -n 5
        echo "[demo] $be/$bag exit=$rc wall=$(awk -v a="$t0" -v b="$t1" 'BEGIN{printf "%.1f", b-a}') s ($(grep -c 'No features found' run.log) 'No features found' lines)"
        if [ $rc -ne 0 ] || [ ! -f "$outbag" ]; then
            echo "[demo] $be/$bag: run failed"; fail=1; summary+=("$be/$bag: FAILED (exit $rc)"); continue
        fi
        python3 /opt/demo/eval_traj.py "$outbag" "${be}_${bag}" "$run" | tee eval.log
        ate=$(awk '/ATE_RMSE/{print $NF}' eval.log)
        if [ -z "$ate" ] || [ "$ate" = "nan" ] || ! awk -v a="$ate" -v m="$ATE_MAX" 'BEGIN{exit !(a<m)}'; then
            fail=1; summary+=("$be/$bag: ATE RMSE ${ate:-n/a} m (FAIL, limit $ATE_MAX)")
        else
            summary+=("$be/$bag: ATE RMSE $ate m")
        fi
    done
done

kill $ROSCORE_PID 2>/dev/null; wait $ROSCORE_PID 2>/dev/null
echo "[demo] ---- summary ----"
for s in "${summary[@]}"; do echo "[demo] $s"; done
if [ $fail -eq 0 ]; then echo "[demo] RESULT: PASS"; exit 0; else echo "[demo] RESULT: FAIL"; exit 1; fi
