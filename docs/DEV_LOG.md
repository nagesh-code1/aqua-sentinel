# AQUA-SENTINEL — Development Log

Status legend: DONE = built and tested · PARTIAL = built, some tests open · TODO = not started.

| # | Milestone | Status |
|---|---|---|
| 1 | Environment verification and dependency setup | DONE (2026-11-22) |
| 2 | Robot URDF/Xacro design and Gazebo spawning | DONE (2026-11-22) |
| 3 | Sensor integration and ROS 2 communication | DONE (2026-11-22) |
| 4 | Underground environment construction | BASIC (2026-11-22) |
| 5 | SLAM and autonomous navigation | BASIC (2026-11-22) |
| 6 | Hazard detection and environmental monitoring | BASIC (2026-11-22) |
| 7 | AI risk assessment and autonomous decisions | BASIC, rule-based (2026-11-22) |
| 8 | Autonomous inspection missions | BASIC (2026-11-22) |
| 9 | Dashboard and digital twin | BASIC dashboard (2026-11-22) |
| 10 | Multi-robot coordination | TODO |
| 11 | Integration testing and final demonstration | DONE for the basic system (2026-11-22) |

---

## 2026-11-22 — Milestone 1: environment

**Machine inspected.** VirtualBox VM from 2026-11-17 is uninstalled; WSL2 now hosts
Ubuntu 24.04 with ROS 2 Jazzy desktop, ros_gz, Nav2, SLAM Toolbox, ros2_control already
present. Gazebo Harmonic (gz-sim 8.15) comes from the ROS vendor packages. Details in
`DEPENDENCIES.md`.

**Installed:** `ros-jazzy-gz-ros2-control`, `ros-jazzy-pcl-ros`, `ros-jazzy-rosbridge-server`.
`explore_lite` doesn't exist for Jazzy → own frontier explorer planned (M5).

**Workspace:** `/home/nagesh/aqua_sentinel_ws` (WSL native disk; builds on `/mnt/c` are slow).
Windows path: `\\wsl.localhost\Ubuntu-24.04\home\nagesh\aqua_sentinel_ws`.

**Tests run**
1. `scripts/check_env.sh` — 34 checks → **PASS**.
2. `scripts/m1_sensor_smoke.sh` — headless Gazebo, GPU lidar 16×360, RGB-D 320×240, IMU,
   ros_gz bridge → all 5 ROS topics deliver; lidar measures 2.901 m to a wall at 2.9 m;
   depth image 76800/76800 finite → **PASS**.

**Bug hit and fixed:** first smoke run read `inf` everywhere. Cause was the test world, not
rendering: the sensor probe was dynamic with no ground, so it fell for 12 s before
sampling. Fixed with a ground plane + static probe. Lesson for M2/M3: any robot spawned
without a floor will fall out of sensor range silently.

**Risk carried forward:** WSL RAM 3.7 GB. Plan: headless gz server by default, GUI and
RViz optional, keep sensor rates/resolutions modest.

---

## 2026-11-22 — Milestone 2: rover model, spawning, driving

**Host change (owner approved):** `%USERPROFILE%\.wslconfig` → `memory=6GB, swap=4GB`; WSL now 5.8 GB.

**Robot (`aqua_description`)** — six-wheel rocker-bogie, 35 kg, 0.88 × 0.90 m footprint.
- Each side: rocker (revolute ±0.35 rad, spring 150 N·m/rad, damping 8) carrying the front
  wheel and a bogie (±0.5 rad, spring 40, damping 3) carrying middle + rear wheels.
  Springs use SDF `spring_stiffness` (confirmed supported by gz-physics dartsim).
- Hull centre of mass sits 5 cm below the rocker pivots so the hull hangs level.
- 6 continuous wheel joints, each a separate `ros2_control` velocity interface
  (`gz_ros2_control`); 4 suspension joints exported state-only → full TF tree.
- `diff_drive_controller` skid-steer: `/cmd_vel` (TwistStamped) in, `/odom` + `odom→base_link` out.
- Sensor frames: imu, lidar (mast, 0.52 m up), camera, thermal, gas, env, water-level,
  4 sonars. Sensor plugins come in M3.
- Ground truth: `gz-sim-odometry-publisher` → `/model/aqua_sentinel/ground_truth`
  (for evaluating odometry/SLAM only, never used for control).
- `prefix` xacro arg namespaces every link/joint (ready for multi-robot, M10).

**Gazebo (`aqua_gazebo`)** — `sim.launch.py` (headless by default, `gui:=true` for window),
`test_yard.sdf` (floor, 8 cm pipe bump, 10° ramp), `photo_studio.sdf` (headless renders).

**Tests run**
1. `colcon test aqua_description` — 9/9 PASS: check_urdf, 6 driven wheels, sprung/limited
   suspension, positive mass + physical inertia on every link, total mass 30–45 kg, all 11
   sensor frames, all wheels touch one ground plane (FK at -0.32 m), ros2_control lists
   all joints, prefix namespaces everything.
2. `scripts/m2_drive_test.sh` — 13/13 PASS (real Gazebo, real-time factor 1.00):
   spawn + controllers up in 7 s; settles upright (pitch -2.2°); 2.000 m straight with
   0.00° yaw drift; odom = ground truth (0.0 %); climbs the 8 cm pipe; suspension
   articulates 16°; hull pitch ≤ 8.2° on the bump; in-place turn odom/truth = 1.01.
3. `scripts/photo_robot.sh` — renders `docs/images/rover_three_quarter.png`, `rover_side.png`.

**Found and fixed**
- Skid-steer scrub: at `wheel_separation_multiplier` 1.0, odom over-reported turns ×1.44
  (183° vs 127°). Calibrated to 1.44 → ratio 1.01. Matters for SLAM in M5.
- Gazebo camera `<save>` wrote nothing headless → capture via ros_gz bridge + OpenCV instead.
- Files edited from Windows lose +x → `scripts/build.sh` restores it.

**Known, accepted**
- Hull rests 2.2° nose-up (rocker spring preload). Harmless; revisit if camera framing needs it.
- KDL warns that root `base_link` has inertia; cosmetic, physics unaffected.
- Visual style is primitive shapes; detailed meshes are a later polish item.

---

## 2026-11-22 — Milestone 3: sensors and ROS 2 communication

**Gazebo sensors (`aqua_description/urdf/sensors.xacro`)**
| Sensor | Gazebo type | ROS topic | Rate | Notes |
|---|---|---|---|---|
| 3D lidar | gpu_lidar 16 × 512, ±15°, 30 m | `/lidar/points` | 10 Hz | σ 1 cm |
| 2D lidar | gpu_lidar 720, 360° | `/scan` | 10 Hz | for SLAM / costmaps |
| RGB-D | rgbd_camera 424 × 240, 86° | `/camera/image`, `/camera/depth_image`, `/camera/camera_info` | 10 Hz | optical frame (REP-103) |
| Thermal | thermal_camera 160 × 120, mono16 | `/thermal/image`, `/thermal/camera_info` | 5 Hz | 0.01 K/count; objects get heat via `gz-sim-thermal-system` |
| IMU | imu + MEMS noise/bias | `/imu` | 100 Hz | |
| 4 ultrasonics | gpu_lidar 5 × 3 cone, 4 m | `/sonar/{front,rear,left,right}` (Range) | 10 Hz | `sonar_node` converts; vertical ±3° (wider cone echoes off floor at ~2 m) |

**Simulated non-optical sensors (`aqua_sensors`, new package)** — sample the world's hazard
field (`worlds/<world>.hazards.yaml`) at the sensor's true pose, plus lag and noise:
- `/gas` (`aqua_interfaces/GasReading`: CH4 %LEL, H2S, CO, O2), 2 Hz, first-order lag τ 3 s
- `/water_level` (`aqua_interfaces/WaterLevel`: depth, rise rate, wheel submersion), 5 Hz
- `/environment/temperature`, `/environment/humidity`, 1 Hz
- `/battery` (BatteryState): 480 Wh pack, 35 W idle + up to 140 W drive; `battery_time_scale` speeds drain for demos
- Hazard field model: Gaussian gas pockets (optional pulsing), water boxes with edge taper,
  rising floods with cap, heat sources raising air temperature, humidity near water.
  It is the single source of truth that M6 hazard detection will be scored against.

**New package `aqua_interfaces`:** `GasReading.msg`, `WaterLevel.msg`.

**Test world `sensor_lab.sdf`:** walls at known distances, 70 °C pipe, H2S pocket and a rising
puddle under the spawn point.

**Tests run**
1. Unit: 26/26 PASS (12 model incl. sensor declarations, frame ids, REP-103 optical frames;
   13 sensor-math: gas Gaussian, water taper/rise/cap, heat, humidity, lag, sonar echo,
   battery curve, least-squares rate).
2. `scripts/m3_sensor_test.sh` — 36/36 PASS, 3 consecutive runs:
   all 16 topics live at or above rate; frame ids correct; TF odom → 13 sensor/wheel frames;
   2D lidar 4 directions within 2 cm of geometry; 3D cloud 8192/8192 points, wall at 3.136 vs
   3.120; 4 sonars within 2.4 cm; depth centre 2.586 vs 2.580; camera fx exact; IMU |g| 9.80,
   gyro 0.005 rad/s; thermal pipe 344.4 K vs 343.15 in the predicted image column, background
   289.2 K; H2S 25.0/25, CH4 7.95/8, O2 20.10/20.1; water depth and rise rate match the file;
   after driving out: H2S 25 → 8 ppm, water dry, sonar range shrinks, battery drains.
3. Regression: M2 drive test still 13/13 with all sensors on; real-time factor 1.00.

**Found and fixed**
- RGB-D point cloud (~1.6 MB/msg) reached only 4.5 Hz → no longer bridged (nothing consumes
  it; rebuild from depth + camera_info if ever needed). Bridge load reduced.
- Water rise rate flaky (0.013–0.044 for truth 0.030): endpoint difference over 10 s vs 3 mm
  noise. Now least-squares slope over 30 s → 0.033 on 3/3 runs.
- Sonar cone hit the floor at ~2 m → vertical beam ±3°.

---

## 2026-11-22: Milestones 4-9 + 11, basic versions (owner asked for a basic, fast finish)

**World `drain_basic`** (generated by `tools/build_basic_world.py` from a room/tunnel layout):
entry chamber, 11.5 m main tunnel, junction chamber, north dead end, south loop (1 loop,
1 dead end), 3 debris blocks, puddle, H2S pocket at the junction, methane pocket in the loop,
85 C steam pipe. Open-top walls for easy viewing. Ground truth: `drain_basic.hazards.yaml`.

**`aqua_autonomy`** (new package)
- `explorer`: follow-the-gap steering (the heading with the longest robot-wide free corridor),
  short-term memory of low obstacles from the 3D lidar (debris under the 2D scan plane),
  stuck detection (< 5 cm in 3 s) followed by reverse + turn recovery, and obeys mission commands.
- `mission_control`: classifies readings into OK / CAUTION / WARNING / DANGER (gas-monitor alarm
  levels), computes a 0-100 risk score, decides CONTINUE / INVESTIGATE / AVOID_AREA /
  REPORT_EMERGENCY / RETURN_TO_BASE, logs hazards at the SLAM (map-frame) pose, merging repeats
  within 2 m, and writes `report.md` + `map.png` + `hazards.json`.
- `dashboard`: HTTP server on :8080 with live SLAM map + path + hazard overlay, front camera,
  telemetry, risk bar and mission progress.
- `mission.launch.py`: sim + SLAM Toolbox + explorer + mission control + dashboard.

**Tests**
- Unit: 33/33 (7 new: thresholds, decisions, risk scoring, explorer straight / avoid / boxed-in).
- `scripts/e2e_mission_test.sh 180`: **PASS**. Dashboard page, state, map and camera served;
  mission completed; 58 m driven; SLAM map 156 m², matching the layout; 4 hazards detected and
  4/4 match ground truth in type and location (flooding at the puddle, H2S x2 at the junction,
  methane at (10.7, -9.0) vs true (11, -9)); report written with map + table.

**Bugs found on the way (all fixed)**
1. Launch passed `duration:=150` as an integer, so mission_control crashed: forced to float.
2. SLAM Toolbox is a lifecycle node in Jazzy, so it never activated: now started via its own launch file.
3. First explorer oscillated at debris: replaced with follow-the-gap.
4. Rover wedged on a tunnel corner and tilted; the lidar then hit the floor and the map filled
   with garbage: added stuck recovery.
5. Rover circled at debris the 2D scan could not see (0.5 m tall vs 0.84 m scan plane): added
   3D-lidar low-obstacle memory.
6. Hazard locations drifted up to 2.5 m (wheel odometry): now use the SLAM map-frame pose.

**Not done:** multi-robot (M10), Nav2 path planning, return-to-base navigation, textured worlds,
learned (ML) anomaly detection, 3D point-cloud reconstruction, mission replay.

---

## 2026-12-02: Nav2 (go to a point + return to base)

**Added:** `config/nav2.yaml`, `launch/nav.launch.py`, `navigator.py` (retrying NavigateToPose client), `/mission/goto`
(PoseStamped, map frame), RETURNING state, explorer NAV mode (silent while Nav2 drives), `scripts/nav_goto_test.sh`.
NavFn planner + MPPI controller; voxel layers (2D scan + 3D lidar) so low debris is not erased.

**Problems found**
1. ROS parameter files do not accept YAML aliases: Nav2 crashed at startup. Expanded them.
2. SLAM "configure" reply lost under startup load, node stayed inactive: added a retry guard.
3. Home saved 0.9 m late (rover already moving): home is now the odom origin.
4. Rotation shim + pure pursuit wedged the rover sideways against a wall: switched to MPPI (can reverse), and the
   explorer drives for 8 s between failed attempts.

**Tests (one live run each with the final version)**
- Unit, aqua_autonomy: 14/14.
- `nav_goto_test.sh`: PASS. goto 0.53 m, return 0.12 m from target (ground truth).
- `e2e_mission_test.sh 180`: PASS. 76.2 m, 139 m2, returned to 0.10 m; 3/3 detections correct.

**Correction:** earlier "4/4 hazards" counted detections, not planted hazards. The 2026-11-22 run found 3 of 4
(steam pipe missed, H2S pocket counted twice). The 2026-12-02 run found 2 of 4 (methane and steam pipe missed).
The e2e test now prints recall; it is not pass/fail.

**Limits:** return path does not avoid hazard zones; INVESTIGATE is only a label; multi-robot still not built.
