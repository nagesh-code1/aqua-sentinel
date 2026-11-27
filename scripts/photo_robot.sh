#!/bin/bash
# Render the rover headless from the photo_studio cameras and save PNGs to docs/images/.
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash; source install/setup.bash
export GZ_PARTITION="aqua_photo_$$"; export ROS_DOMAIN_ID=$(( ($$ % 100) + 100 ))
mkdir -p /tmp/aqua_photo docs/images
setsid ros2 launch aqua_gazebo sim.launch.py world:=photo_studio >/tmp/aqua_photo/sim.log 2>&1 &
SIM=$!
setsid ros2 run ros_gz_bridge parameter_bridge \
  /photo/three_quarter@sensor_msgs/msg/Image[gz.msgs.Image /photo/side@sensor_msgs/msg/Image[gz.msgs.Image \
  >/tmp/aqua_photo/bridge.log 2>&1 &
BR=$!
trap 'kill -INT -$SIM -$BR 2>/dev/null; sleep 3; kill -9 -$SIM -$BR 2>/dev/null' EXIT
sleep 15   # let the rover drop and the suspension settle
python3 - <<'EOF'
import time, cv2, numpy as np, rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
rclpy.init(); n = Node('photo_saver'); want = {'three_quarter', 'side'}; got = {}
def cb(view):
    def f(m):
        img = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, -1)
        got[view] = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    return f
for v in want: n.create_subscription(Image, f'/photo/{v}', cb(v), 2)
end = time.time() + 40
while time.time() < end and set(got) != want: rclpy.spin_once(n, timeout_sec=0.5)
for v, img in got.items():
    cv2.imwrite(f'docs/images/rover_{v}.png', img); print(f'saved docs/images/rover_{v}.png', img.shape)
print('missing:', sorted(want - set(got)) or 'none')
EOF
