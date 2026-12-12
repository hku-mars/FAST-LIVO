#!/bin/bash
# Headless FAST-LIVO demo on an NTU-VIRAL sequence (LIO + VIO, config/NTU_VIRAL.yaml).
# roscore (private port) -> fastlivo_mapping -> trajectory recorder -> rosbag play -> ATE vs Leica GT.
# Env: SEQ (eee_03), DATA (/data), OUT (/data/out_<SEQ>), PLAY_RATE (0.5), MAX_SEC (0 = whole bag),
#      ATE_THRESH (0.5 m), ROS_MASTER_URI (http://localhost:11354)
set -u
SEQ=${SEQ:-eee_03}; DATA=${DATA:-/data}; OUT=${OUT:-$DATA/out_$SEQ}
PLAY_RATE=${PLAY_RATE:-0.5}; MAX_SEC=${MAX_SEC:-0}; ATE_THRESH=${ATE_THRESH:-0.5}
export ROS_MASTER_URI=${ROS_MASTER_URI:-http://localhost:11354}
PORT=${ROS_MASTER_URI##*:}
source /catkin_ws/devel/setup.bash
D=/catkin_ws/src/fast_livo/docker

BAG=$(find "$DATA" -name "${SEQ}*.bag" 2>/dev/null | head -1)
if [ -z "$BAG" ]; then
  "$D/fetch_ntu_viral.sh" "$DATA" "$SEQ" || { echo "[demo] RESULT: FAIL (download)"; exit 1; }
  BAG=$(find "$DATA" -name "${SEQ}*.bag" | head -1)
fi
echo "[demo] bag: $BAG"
mkdir -p "$OUT"

# ground truth: Leica prism position
python3 - "$BAG" "$OUT/gt.txt" <<'PY'
import sys, rosbag
n = 0
with open(sys.argv[2], 'w') as f:
    for topic, m, t in rosbag.Bag(sys.argv[1]).read_messages(topics=['/leica/pose/relative']):
        p = m.pose.position if hasattr(m, 'pose') else m.point
        f.write(f"{m.header.stamp.to_sec():.6f} {p.x:.6f} {p.y:.6f} {p.z:.6f}\n"); n += 1
print(f"[demo] ground truth poses: {n}")
PY

roscore -p "$PORT" > "$OUT/roscore.log" 2>&1 &
for i in $(seq 30); do rostopic list >/dev/null 2>&1 && break; sleep 1; done
rosparam set use_sim_time true

roslaunch --wait "$D/mapping_ntu_headless.launch" > "$OUT/fastlivo.log" 2>&1 &
LPID=$!
python3 "$D/traj_recorder.py" "$OUT/traj_tum.txt" > "$OUT/recorder.log" 2>&1 &
RPID=$!
sleep 5

DUR=""; [ "$MAX_SEC" != "0" ] && DUR="-u $MAX_SEC"
echo "[demo] rosbag play -r $PLAY_RATE $DUR"
T0=$(date +%s)
rosbag play --clock -q -r "$PLAY_RATE" $DUR "$BAG" \
  --topics /os1_cloud_node1/points /os1_cloud_node1/imu /left/image_raw
sleep 5
echo "[demo] playback finished in $(( $(date +%s) - T0 )) s"

kill -INT $RPID $LPID 2>/dev/null; wait $RPID $LPID 2>/dev/null
cat "$OUT/recorder.log"
kill -INT %1 2>/dev/null; sleep 1

echo "[demo] fastlivo log excerpt:"
grep -E "\[ VIO \]|\[ LIO \]: Raw|Initiallizing|Degeneration|error|Error" "$OUT/fastlivo.log" | tail -n 6
NLIO=$(grep -c "\[ LIO \]: Raw feature num" "$OUT/fastlivo.log")
NVIO=$(grep -c "\[ VIO \]: Raw feature num" "$OUT/fastlivo.log")
echo "[demo] LIO updates: $NLIO, VIO updates: $NVIO"
tail -n 1 "$OUT/traj_tum.txt" | awk '{printf "[demo] final position: %.3f %.3f %.3f\n", $2, $3, $4}'

python3 "$D/eval_ate.py" "$OUT/traj_tum.txt" "$OUT/gt.txt" | tee "$OUT/ate.txt"
ATE=$(awk '/ATE_RMSE_LEVER/{print $2}' "$OUT/ate.txt")
if [ -n "$ATE" ] && [ "$NVIO" -gt 0 ] && python3 -c "import sys; sys.exit(0 if float('$ATE') < $ATE_THRESH else 1)"; then
  echo "[demo] RESULT: PASS ($SEQ, ATE RMSE ${ATE} m < ${ATE_THRESH} m, $NLIO LIO / $NVIO VIO updates)"
else
  echo "[demo] RESULT: FAIL ($SEQ, ATE RMSE ${ATE:-nan} m, threshold ${ATE_THRESH} m, $NVIO VIO updates)"; exit 1
fi
