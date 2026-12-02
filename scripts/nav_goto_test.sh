#!/bin/bash
# Live Nav2 check: explore a little, /mission/goto a known point, then return to base. Judged by Gazebo ground truth.
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash; source install/setup.bash
LOG=/tmp/aqua_nav; rm -rf "$LOG"; mkdir -p "$LOG"
export GZ_PARTITION="aqua_nav_$$"; export ROS_DOMAIN_ID=$(( ($$ % 100) + 100 ))
setsid ros2 launch aqua_autonomy mission.launch.py duration:=${1:-100} >"$LOG/run.log" 2>&1 &
SIM=$!
trap 'kill -INT -$SIM 2>/dev/null; sleep 3; kill -9 -$SIM 2>/dev/null; pkill -9 -f "gz sim.*drain_basic" 2>/dev/null' EXIT
state() { curl -s localhost:8080/api/state | python3 -c "import json,sys; print(json.load(sys.stdin).get('$1'))" 2>/dev/null; }
truth() { timeout 20 ros2 topic echo --once /model/aqua_sentinel/ground_truth --field pose.pose.position 2>/dev/null | tr '\n' ' '; }
near() { echo "$1" | python3 -c "
import re,sys,math
m=re.findall(r'[xy]: (-?[\d.e-]+)',sys.stdin.read()); d=math.hypot(float(m[0])-($2),float(m[1])-($3)) if len(m)>1 else 999
ok=d<1.0; print(f\"  [{'OK' if ok else 'FAIL'}]   $4: {d:.2f} m from target (ground truth)\"); sys.exit(0 if ok else 1)"; }
RC=0
for i in $(seq 120); do e=$(state elapsed_s); python3 -c "exit(0 if float('${e:-0}')>35 else 1)" 2>/dev/null && break; sleep 2; done
ros2 topic pub --once -w 1 /mission/goto geometry_msgs/msg/PoseStamped "{header: {frame_id: map}, pose: {position: {x: 5.0, y: 0.0}, orientation: {w: 1.0}}}" >/dev/null
for i in $(seq 300); do grep -qE "GOTO (SUCCEEDED|FAILED)|MISSION COMPLETE" "$LOG/run.log" && break; sleep 1; done
P=$(truth); near "$P" 5.0 0.0 "goto (5, 0)" || RC=1
grep -q "GOTO SUCCEEDED" "$LOG/run.log" && echo "  [OK]   goto reported success" || { echo "  [FAIL] goto did not succeed"; RC=1; }
for i in $(seq 900); do grep -q "MISSION COMPLETE" "$LOG/run.log" && break; sleep 1; done
sleep 2; P=$(truth); near "$P" 0 0 "return to base" || RC=1
[ "$(state returned)" = "True" ] && echo "  [OK]   return reported success" || { echo "  [FAIL] return did not succeed"; RC=1; }
echo "--- navigation log"; grep -E "navigating|navigation|GOTO|RETURNING|returning|MISSION" "$LOG/run.log" | tail -20
echo "--- errors"; grep -iE "error|Traceback|fatal|Failed to make|No valid" "$LOG/run.log" | grep -v "navigation attempt" | sort | uniq -c | sort -rn | head -12
[ $RC -eq 0 ] && echo "NAV TEST: PASS" || echo "NAV TEST: FAIL"
exit $RC
