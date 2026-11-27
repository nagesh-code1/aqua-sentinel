#!/bin/bash
# Milestone 1 smoke test: headless Gazebo + GPU lidar/RGB-D/IMU + ros_gz bridge.
# PASS = every topic delivers at least one message, lidar sees the wall at ~2.9 m.
source /opt/ros/jazzy/setup.bash
set -u
HERE="$(cd "$(dirname "$0")" && pwd)"
LOG=/tmp/aqua_m1_smoke; mkdir -p "$LOG"
export GZ_PARTITION="aqua_m1_$$"

cleanup() { kill $GZ_PID $BR_PID 2>/dev/null; sleep 1; kill -9 $GZ_PID $BR_PID 2>/dev/null; }
trap cleanup EXIT

gz sim -s -r --headless-rendering "$HERE/m1_sensor_smoke.sdf" >"$LOG/gz.log" 2>&1 &
GZ_PID=$!
ros2 run ros_gz_bridge parameter_bridge \
  /m1/scan/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked \
  /m1/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan \
  /m1/rgbd/image@sensor_msgs/msg/Image[gz.msgs.Image \
  /m1/rgbd/depth_image@sensor_msgs/msg/Image[gz.msgs.Image \
  /m1/imu@sensor_msgs/msg/Imu[gz.msgs.IMU >"$LOG/bridge.log" 2>&1 &
BR_PID=$!
sleep 12

FAIL=0
for t in /m1/scan /m1/scan/points /m1/rgbd/image /m1/rgbd/depth_image /m1/imu; do
  if timeout 20 ros2 topic echo --once --no-arr "$t" >/dev/null 2>&1; then echo "  [OK]   $t"; else echo "  [FAIL] $t"; FAIL=1; fi
done

# Range check: the wall is 3 m ahead, 0.1 m thick -> front face at 2.9 m.
python3 - <<'EOF' || FAIL=1
import rclpy, math
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
rclpy.init(); n = Node('m1_check'); got = {}
n.create_subscription(LaserScan, '/m1/scan', lambda m: got.setdefault('m', m), 10)
end = n.get_clock().now().nanoseconds + 15e9
while 'm' not in got and n.get_clock().now().nanoseconds < end: rclpy.spin_once(n, timeout_sec=0.5)
m = got.get('m')
if m is None: print("  [FAIL] no scan for range check"); raise SystemExit(1)
# A 3D lidar arrives as rows of `cols` samples; take the forward column of every row.
cols = int(round((m.angle_max - m.angle_min) / m.angle_increment)) + 1
rows = max(1, len(m.ranges) // cols)
i = int(round((0.0 - m.angle_min) / m.angle_increment))
fwd = [m.ranges[k * cols + i] for k in range(rows) if k * cols + i < len(m.ranges)]
print(f"  info: {len(m.ranges)} ranges = {rows} rows x {cols} cols; forward column: "
      + ", ".join(f"{v:.2f}" for v in fwd))
finite = [v for v in fwd if math.isfinite(v)]
r = min(finite) if finite else float('inf')
ok = abs(r - 2.9) < 0.1
print(f"  [{'OK' if ok else 'FAIL'}]   lidar nearest forward range {r:.3f} m (expected 2.9)")
raise SystemExit(0 if ok else 1)
EOF

grep -iE "error|fail" "$LOG/gz.log" | grep -v "^$" | head -5
echo
[ $FAIL -eq 0 ] && echo "SENSOR SMOKE: PASS" || echo "SENSOR SMOKE: FAIL (logs in $LOG)"
exit $FAIL
