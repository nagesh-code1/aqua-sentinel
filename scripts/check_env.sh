#!/bin/bash
# AQUA-SENTINEL environment check (Milestone 1).
# Exits non-zero if any required dependency is missing.
source /opt/ros/jazzy/setup.bash
set -u

FAIL=0
ok()   { printf "  [OK]   %s\n" "$1"; }
bad()  { printf "  [MISS] %s\n" "$1"; FAIL=1; }

echo "== System"
echo "  $(lsb_release -ds), kernel $(uname -r), $(nproc) cpus, $(free -h | awk '/Mem/{print $2}') RAM"
[ "$(lsb_release -rs)" = "24.04" ] && ok "Ubuntu 24.04" || bad "Ubuntu 24.04"
[ "${ROS_DISTRO:-}" = "jazzy" ] && ok "ROS 2 Jazzy" || bad "ROS 2 Jazzy"

echo "== Gazebo"
GZV=$(gz sim --version 2>/dev/null | grep -oE 'version [0-9]+' | awk '{print $2}')
[ "${GZV:-0}" = "8" ] && ok "Gazebo Harmonic (gz-sim $GZV)" || bad "Gazebo Harmonic (found: ${GZV:-none})"

echo "== ROS packages"
for p in ros_gz_sim ros_gz_bridge ros_gz_image gz_ros2_control xacro robot_state_publisher \
         joint_state_publisher controller_manager diff_drive_controller joint_state_broadcaster \
         nav2_bringup nav2_bt_navigator slam_toolbox tf2_ros pcl_ros cv_bridge rviz2 \
         rosbridge_server teleop_twist_keyboard; do
  ros2 pkg prefix "$p" >/dev/null 2>&1 && ok "$p" || bad "$p"
done

echo "== Build tools"
for c in colcon cmake g++ python3; do command -v "$c" >/dev/null && ok "$c" || bad "$c"; done

echo "== Python modules"
for m in numpy scipy cv2 yaml pytest matplotlib; do
  python3 -c "import $m" 2>/dev/null && ok "python3 $m" || bad "python3 $m"
done

echo
[ $FAIL -eq 0 ] && echo "ENV CHECK: PASS" || echo "ENV CHECK: FAIL"
exit $FAIL
