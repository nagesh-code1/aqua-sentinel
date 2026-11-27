#!/bin/bash
source /opt/ros/jazzy/setup.bash
HERE="$(cd "$(dirname "$0")" && pwd)"
export GZ_PARTITION="aqua_dbg_$$"
gz sim -s -r --headless-rendering "$HERE/m1_sensor_smoke.sdf" >/tmp/aqua_dbg_gz.log 2>&1 &
GZ=$!
ros2 run ros_gz_bridge parameter_bridge /m1/scan/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked \
  /m1/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan /m1/rgbd/depth_image@sensor_msgs/msg/Image[gz.msgs.Image >/dev/null 2>&1 &
BR=$!
sleep 12
python3 - <<'EOF'
import rclpy, numpy as np
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, PointCloud2, Image
from sensor_msgs_py import point_cloud2
rclpy.init(); n = Node('dbg'); g = {}
n.create_subscription(LaserScan, '/m1/scan', lambda m: g.setdefault('s', m), 10)
n.create_subscription(PointCloud2, '/m1/scan/points', lambda m: g.setdefault('p', m), 10)
n.create_subscription(Image, '/m1/rgbd/depth_image', lambda m: g.setdefault('d', m), 10)
for _ in range(60):
    rclpy.spin_once(n, timeout_sec=0.5)
    if len(g) == 3: break
s = g.get('s')
if s:
    r = np.array(s.ranges); f = np.isfinite(r)
    print("scan: n=%d finite=%d min=%.2f amin=%.3f amax=%.3f inc=%.4f" % (len(r), f.sum(), r[f].min() if f.any() else -1, s.angle_min, s.angle_max, s.angle_increment))
    if f.any(): print("  finite idx sample:", np.where(f)[0][:10], r[f][:10])
p = g.get('p')
if p:
    pts = np.array([[a, b, c] for a, b, c in point_cloud2.read_points(p, field_names=('x','y','z'))])
    f = np.isfinite(pts).all(axis=1)
    print("cloud: h=%d w=%d finite=%d" % (p.height, p.width, f.sum()))
    if f.any(): q = pts[f]; print("  x range %.2f..%.2f  z range %.2f..%.2f" % (q[:,0].min(), q[:,0].max(), q[:,2].min(), q[:,2].max()))
d = g.get('d')
if d:
    a = np.frombuffer(bytes(d.data), dtype=np.float32); f = np.isfinite(a)
    print("depth: enc=%s finite=%d/%d min=%.2f" % (d.encoding, f.sum(), a.size, a[f].min() if f.any() else -1))
EOF
kill $GZ $BR; sleep 1; kill -9 $GZ $BR 2>/dev/null
echo "--- gz log"; grep -iE "error|warn|ogre|render" /tmp/aqua_dbg_gz.log | head -15
