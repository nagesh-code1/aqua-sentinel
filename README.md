# AQUA-SENTINEL

Autonomous underground drainage inspection rover — ROS 2 Jazzy + Gazebo Harmonic, simulation only.

## 🎬 Demo

![AQUA-SENTINEL autonomous mission: overview, front camera, live SLAM map with hazards, gas telemetry and risk decisions](docs/images/demo_preview.gif)

**▶ [Full demo video (62 s, 1080p)](docs/demo_video.mp4)**: the rover explores the drain on its own, maps it with SLAM,
finds an H2S gas pocket and switches from CONTINUE to INVESTIGATE, while the dashboard shows live gas, water,
temperature and risk.

![rover](docs/images/rover_three_quarter.png)

## Status (2026-11-22)
| # | Milestone | Status |
|---|---|---|
| 1 | Environment verification (ROS 2 Jazzy, Gazebo Harmonic, Nav2, SLAM Toolbox) | **Done, tested** |
| 2 | Six-wheel sprung rocker-bogie rover (URDF/Xacro), ros2_control skid-steer, Gazebo spawn | **Done, tested**: 12 model tests + 13 live drive checks |
| 3 | Sensors: 3D + 2D lidar, RGB-D, thermal, IMU, 4 ultrasonics, gas, water level, temperature, humidity, battery | **Done, tested**: 13 unit + 36 live checks, 3 runs in a row |
| 4 | Underground world | **Basic, tested**: `drain_basic` (entry chamber, tunnels, junction, loop, dead end, debris, puddle, H2S + methane pockets, hot pipe). Advanced textured generator in `tools/worldgen/` is written but not used yet |
| 5 | SLAM + autonomous navigation | **Basic, tested**: SLAM Toolbox mapping + reactive explorer (follow-the-gap, 3D-lidar low-obstacle memory, stuck recovery). Nav2 go-to-point and return-to-base added 2026-12-02 (each live test passed once; more runs needed) |
| 6 | Hazard detection | **Basic, tested**: gas (H2S, CH4, CO, O2), flooding, heat; hazards located on the SLAM map |
| 7 | AI risk assessment + decisions | **Basic, tested (rule-based)**: severity levels, 0-100 risk score, decisions CONTINUE / INVESTIGATE / AVOID_AREA / REPORT_EMERGENCY / RETURN_TO_BASE |
| 8 | Autonomous inspection mission | **Basic, tested**: timed mission, automatic Markdown report with map + hazard table |
| 9 | Dashboard | **Basic, tested**: web dashboard at http://localhost:8080 (live map, path, hazards, camera, telemetry, risk) |
| 10 | Multi-robot | Not started (the robot model already supports name prefixes) |
| 11 | Integration test | **Done**: `scripts/e2e_mission_test.sh` passes; all detections correct, but only 3 of 4 planted hazards found on 2026-11-22 and 2 of 4 on 2026-12-02 |

![autonomous SLAM map](docs/images/slam_map_mission.png)

*Map built autonomously in a 180 s mission: blue = path, orange = detected hazards. Full report: `docs/sample_report/report.md`.*

## Packages
| Package | Role |
|---|---|
| `aqua_description` | Rover model, sensors, headlights, ros2_control config |
| `aqua_gazebo` | Worlds, `sim.launch.py`, sensor bridge, live tests |
| `aqua_sensors` | Simulated gas / water / environment / battery / sonar + hazard-field model |
| `aqua_interfaces` | `GasReading`, `WaterLevel` messages |
| `aqua_autonomy` | Explorer, mission control (risk + decisions + report), web dashboard, SLAM config |

- Progress log with every test result: `docs/DEV_LOG.md`
- Dependencies: `docs/DEPENDENCIES.md`

## Commands (run inside WSL: `wsl -d Ubuntu-24.04`)
```bash
cd ~/aqua_sentinel_ws
bash scripts/check_env.sh          # M1: verify every dependency
bash scripts/m1_sensor_smoke.sh    # M1: headless Gazebo + lidar/RGB-D/IMU through ros_gz
```
```bash
bash scripts/build.sh --test       # build all packages + unit tests
source install/setup.bash

# M2: rover in Gazebo (headless default; add gui:=true for the Gazebo window)
ros2 launch aqua_gazebo sim.launch.py
ros2 launch aqua_gazebo sim.launch.py gui:=true
ros2 launch aqua_description display.launch.py     # model + joint sliders in RViz
bash scripts/m2_drive_test.sh      # M2 live test: spawn, drive, bump, turn (13 checks)
bash scripts/photo_robot.sh        # headless renders -> docs/images/

# M3: all sensors in the sensor lab
ros2 launch aqua_gazebo sim.launch.py world:=sensor_lab
bash scripts/m3_sensor_test.sh     # M3 live test: 36 checks vs known geometry + hazard file
ros2 topic echo /gas               # also /water_level /environment/temperature /battery /sonar/front

# FULL DEMO: autonomous inspection mission (then open http://localhost:8080 in your browser)
ros2 launch aqua_autonomy mission.launch.py                    # headless, 240 s
ros2 launch aqua_autonomy mission.launch.py gui:=true duration:=300
bash scripts/e2e_mission_test.sh 180   # end-to-end test: dashboard, SLAM, hazards vs ground truth, report
# reports are written to ~/aqua_reports/<timestamp>/report.md

# drive it by hand (TwistStamped)
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true
```
