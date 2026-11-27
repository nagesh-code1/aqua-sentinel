# AQUA-SENTINEL — Dependencies

Verified 2026-11-22 by `scripts/check_env.sh` (PASS).

## Platform
| Item | Version | Source |
|---|---|---|
| Host | Windows 11, i5-11th gen, 8 GB RAM, Intel + NVIDIA GPU | — |
| Linux | Ubuntu 24.04.5 LTS under WSL2 (kernel 6.18), WSLg display `:0` | `wsl -d Ubuntu-24.04` |
| WSL resources | 8 CPUs, **3.7 GB RAM** (WSL default = half of host) | no `.wslconfig` |
| ROS 2 | Jazzy (`ros-jazzy-desktop`) | packages.ros.org |
| Gazebo | Harmonic, gz-sim 8.15.0 (ROS vendor packages `gz_*_vendor`) | via `ros-jazzy-ros-gz` |
| Rendering | ogre2, Mesa 25.2.8; headless EGL works (`--headless-rendering`) | — |
| Python | 3.12.3 | system |

## ROS packages
Already present: desktop, ros_gz (sim/bridge/image), xacro, robot_state_publisher,
joint_state_publisher, ros2_control, ros2_controllers (diff_drive, joint_state_broadcaster),
navigation2, nav2_bringup, slam_toolbox, tf2, cv_bridge, rviz2, teleop_twist_keyboard,
colcon, numpy, scipy, opencv, yaml, pytest, matplotlib.

Installed in Milestone 1 (2026-11-22, 13 debs, 2 MB):
```
sudo apt install ros-jazzy-gz-ros2-control ros-jazzy-pcl-ros ros-jazzy-rosbridge-server
```

## Not available / replaced
- `explore_lite` (m-explore) has no Jazzy binary → AQUA-SENTINEL ships its own frontier
  explorer in `aqua_exploration`.
- Separate `gz-harmonic` apt package is **not** needed: Jazzy's vendor packages provide it.
  Do not install both (version conflicts).

## Known constraints
- 3.7 GB RAM inside WSL is tight for Gazebo + SLAM + Nav2 + RViz at once. Raising it needs
  `%USERPROFILE%\.wslconfig` (`[wsl2] memory=6GB`) — a host setting, change only with owner's OK.
