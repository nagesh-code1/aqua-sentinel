#!/bin/bash
# Milestone 3 live test: every sensor in sensor_lab vs known geometry and the hazard file.
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
source install/setup.bash
LOG=/tmp/aqua_m3; mkdir -p "$LOG"
export GZ_PARTITION="aqua_m3_$$"
export ROS_DOMAIN_ID=$(( ($$ % 100) + 100 ))

setsid ros2 launch aqua_gazebo sim.launch.py world:=sensor_lab gui:=false >"$LOG/sim.log" 2>&1 &
SIM=$!
cleanup() { kill -INT -$SIM 2>/dev/null; sleep 3; kill -9 -$SIM 2>/dev/null; pkill -9 -f "gz sim.*sensor_lab" 2>/dev/null; }
trap cleanup EXIT

# wait for diff_drive_controller to become active
for i in $(seq 1 90); do
  grep -q "Configured and activated.*diff_drive_controller" "$LOG/sim.log" && break
  sleep 1
done
if ! grep -q "Configured and activated.*diff_drive_controller" "$LOG/sim.log"; then
  echo "controllers never came up; last log lines:"; grep -iE "error|fail|warn" "$LOG/sim.log" | tail -20
  exit 1
fi
echo "  sim up after ${i}s, controllers active"
ros2 run aqua_gazebo sensor_check.py
RC=$?
echo "--- sim errors (if any)"; grep -iE "\[error\]|exception" "$LOG/sim.log" | head -10
exit $RC
