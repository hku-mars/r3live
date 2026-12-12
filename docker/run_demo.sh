#!/bin/bash
# Headless R3LIVE demo: fetch + convert one R3LIVE-dataset sequence, replay it through R3LIVE (and the
# FAST-LIO2 LiDAR-inertial baseline), evaluate the closed-loop end-to-start drift, save the RGB map and
# reconstruct a textured mesh. Prints "[demo] RESULT: PASS|FAIL".
set -u
SEQ=${SEQ:-degenerate_seq_02}
ALGOS=${ALGOS:-"r3live fastlio"}
RATE=${RATE:-0.5}
MESH=${MESH:-1}
DATA=${DATA:-/data}
HF=https://huggingface.co/datasets/DapengFeng/MCAP/resolve/main/R3LIVE
D=/catkin_ws/src/r3live/docker
OUT=$DATA/out/$SEQ
mkdir -p "$OUT"
BAG=$DATA/$SEQ.bag

# ---------- data ----------
if [ ! -f "$BAG" ]; then
    mkdir -p "$DATA/$SEQ"
    for f in metadata.yaml ${SEQ}_0.mcap; do
        if [ ! -f "$DATA/$SEQ/$f.done" ]; then
            echo "[demo] downloading $HF/$SEQ/$f"
            curl -fL -C - --retry 5 -o "$DATA/$SEQ/$f" "$HF/$SEQ/$f" && touch "$DATA/$SEQ/$f.done" \
                || { echo "[demo] download failed"; echo "[demo] RESULT: FAIL"; exit 1; }
        fi
    done
    echo "[demo] converting MCAP (ROS 2) -> ROS 1 bag"
    python3 $D/mcap_to_bag.py "$DATA/$SEQ" "$BAG" || { echo "[demo] RESULT: FAIL"; exit 1; }
fi
DUR=$(rosbag info -y -k duration "$BAG")
echo "[demo] bag $BAG duration ${DUR}s, play rate $RATE"

# ---------- infrastructure ----------
roscore -p "$ROS_PORT" > "$OUT/roscore.log" 2>&1 &
Xvfb :99 -screen 0 1280x1024x24 > /dev/null 2>&1 &
export DISPLAY=:99
for i in $(seq 30); do rostopic list > /dev/null 2>&1 && break; sleep 1; done

wait_quiet() {   # wait until file $1 stops growing for $2 s (max $3 s)
    local last=-1 same=0 t=0
    while [ $t -lt "$3" ]; do
        local s; s=$(stat -c %s "$1" 2>/dev/null || echo 0)
        if [ "$s" = "$last" ]; then same=$((same + 1)); else same=0; last=$s; fi
        [ $same -ge "$2" ] && return 0
        sleep 1; t=$((t + 1))
    done
}

run_algo() {   # name launchfile odom_topic
    local name=$1 launch=$2 topic=$3
    echo "[demo] ===== $name ====="
    rm -f "$OUT/$name.tum"
    python3 $D/record_odom.py "$topic" "$OUT/$name.tum" &
    local rec=$!
    roslaunch "$launch" out_dir:="$OUT" > "$OUT/$name.log" 2>&1 &
    local node=$!
    sleep 8
    local t0; t0=$(date +%s)
    rosbag play -q -r "$RATE" "$BAG" > /dev/null 2>&1
    wait_quiet "$OUT/$name.tum" 15 900
    local t1; t1=$(date +%s)
    echo "[demo] $name: replay+processing wall time $((t1 - t0)) s (bag ${DUR}s at rate $RATE); load: $(cut -d' ' -f1-3 /proc/loadavg)"
    if [ "$name" = r3live ] && [ "$MESH" = 1 ]; then
        # The map is saved by pressing 's' in the OpenCV "Control panel" window: send it via xdotool (Xvfb).
        local ws; ws=$(xdotool search --name "Control panel")
        if [ -n "$ws" ]; then
            # No window manager in Xvfb (focus follows pointer): move the pointer onto the panel, click,
            # and send a real (XTEST) key press; retry over the GTK window ids until R3LIVE reports it.
            for k in 1 2 3; do
                for w in $ws; do
                    grep -aq "capture the keyboard" "$OUT/$name.log" && break 2
                    xdotool mousemove --window "$w" 5 5 click 1 key s 2>/dev/null
                    sleep 3
                done
            done
            for i in $(seq 300); do grep -q "Open pcl_viewer" "$OUT/$name.log" && break; sleep 1; done
            sleep 3
        else
            echo "[demo] control panel window not found, map not saved"
        fi
    fi
    kill -INT $node 2>/dev/null; sleep 5; kill -9 $node 2>/dev/null
    kill -INT $rec 2>/dev/null; wait $rec 2>/dev/null
    rosnode cleanup <<< y > /dev/null 2>&1
    python3 $D/eval_drift.py "$name" "$OUT/$name.tum" "$DUR"
}

status=0
for a in $ALGOS; do
    case $a in
        r3live)  run_algo r3live  $D/r3live_demo.launch  /aft_mapped_to_init || status=1 ;;
        fastlio) run_algo fastlio $D/fastlio_demo.launch /Odometry || status=1 ;;
    esac
done

if [[ " $ALGOS " == *" r3live "* ]] && [ "$MESH" = 1 ]; then
    if [ -f "$OUT/rgb_pt.pcd" ]; then
        echo "[demo] RGB map: $OUT/rgb_pt.pcd, $(grep -a -m1 '^POINTS' "$OUT/rgb_pt.pcd")"
        if [ -f "$OUT/test.r3live" ]; then
            t0=$(date +%s)
            sed "s#\$(env HOME)/r3live_output#$OUT#" $(rospack find r3live)/launch/r3live_reconstruct_mesh.launch > /tmp/mesh.launch
            timeout 1800 roslaunch /tmp/mesh.launch > "$OUT/mesh.log" 2>&1
            echo "[demo] meshing took $(( $(date +%s) - t0 )) s"
            ls -la "$OUT"/*.ply "$OUT"/*.obj 2>/dev/null
        fi
    else
        echo "[demo] RGB map was not saved"; status=1
    fi
fi

kill %1 %2 2>/dev/null
if [ $status = 0 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
exit $status
