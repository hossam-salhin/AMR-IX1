# AMR-IX1 Naming Conventions & Mapping

**Status:** Frozen v1 (Phase 0 Close-Out)  
**Robot ID:** `ix1` (MQTT namespace `amr_ix1/ix1/`)

---

## 1. Joint Names: URDF / `ros2_control` vs. MQTT (`telemetry/joints`)

### 1.1 4-DOF Inspection Arm Joints
| URDF / `ros2_control` Joint | Link Driven | Axis (URDF) | MQTT Key (`amr_ix1/ix1/telemetry/joints`) | Notes |
| :--- | :--- | :---: | :--- | :--- |
| `shoulder_joint` | `shoulder_Link` | `0 -1 0` | `arm.shoulder` | Pitch (up/down) |
| `elbow_joint` | `elbow_Link` | `0 -1 0` | `arm.elbow` | Pitch (up/down) |
| `cam_stand_joint` | `wrist_Link` | `0 -1 0` | `arm.wrist` | Wrist pitch (up/down); URDF name kept for compatibility |
| `cam_box_joint` | `cam_box_Link` | `0.031338 0 0.99951` | `arm.cam_box_angle` | Camera box pan (left/right) |

### 1.2 Wheel Joints (Skid-Steer Base)
MQTT keys under `wheels` match the URDF joint names verbatim.

| URDF / `ros2_control` Joint | Wheel Link | Position | MQTT Key (`amr_ix1/ix1/telemetry/joints`) |
| :--- | :--- | :--- | :--- |
| `F_R_W_joint` | `F_R_W_Link` | Front Right | `wheels.F_R_W_joint` (`pos`, `vel`) |
| `F_L_W_joint` | `F_L_W_Link` | Front Left | `wheels.F_L_W_joint` (`pos`, `vel`) |
| `B_R_W_joint` | `B_R_W_Link` | Rear Right | `wheels.B_R_W_joint` (`pos`, `vel`) |
| `B_L_W_joint` | `B_L_W_Link` | Rear Left | `wheels.B_L_W_joint` (`pos`, `vel`) |

### 1.3 Active `ros2_control` Controllers
- `joint_state_broadcaster` (`JointStateBroadcaster`)
- `diff_drive_controller` (`DiffDriveController`)
- `cam_stand_controller` (`JointTrajectoryController` — commands all 4 arm joints; topic `/cam_stand_controller/joint_trajectory`)

---

## 2. TF Frame Names
| Frame | Role | Notes |
| :--- | :--- | :--- |
| `map` | Global fixed map frame | Published by AMCL / SLAM Toolbox |
| `odom` | Local continuous odometry frame | Published by `diff_drive_controller` |
| `base_footprint` | Ground projection root link | Nav2 / mission reference (`map -> base_footprint`) |
| `base_link` | Chassis origin | Offset `+0.118129 m` in Z from `base_footprint` |
| `imu_Link` | IMU sensor frame | Fixed on `base_link` |
| `laser_Link` | LiDAR sensor frame | Fixed on `base_link` (`box_frame` for filter is `base_link`) |
| `arm_base_Link` | Arm pedestal frame | Fixed on `base_link` |
| `shoulder_Link` | Arm shoulder link | Revolute child of `arm_base_Link` |
| `elbow_Link` | Arm elbow link | Revolute child of `shoulder_Link` |
| `wrist_Link` | Arm wrist link | Revolute child of `elbow_Link` |
| `cam_box_Link` | Camera box pan link | Revolute child of `wrist_Link` |
| `cam_Link` | CAD camera housing frame | Fixed on `cam_box_Link` |
| `camera_Link` | RGB camera sensor frame | Fixed on `cam_Link` |
| `thermal_link` | Thermal camera sensor frame | Fixed on `cam_Link` (simulation only, `use_thermal:=true`) |

---

## 3. ROS 2 & MQTT Topic Names

### 3.1 Core ROS 2 Topics
| Topic | Purpose |
| :--- | :--- |
| `/scan` | Raw 360° LiDAR scan |
| `/lidar_filtered` | Box-filtered LiDAR scan (used by Nav2 costmaps & AMCL) |
| `/joint_states` | Positions/velocities of all 4 wheels and 4 arm joints |
| `/diff_drive_controller/odom` | Wheel odometry |
| `/cmd_vel` / `/cmd_vel_safe` | Raw velocity command / E-stop-gated velocity command |
| `/plan` | Nav2 global path |
| `/gas/ch4` | Methane gas concentration (ppm) |
| `/battery_state` | Battery voltage and percentage |
| `/mission/status` / `/mission/waypoints` / `/mission/cmd` | Mission state, stations YAML mirror, and commands |
| `/events/alerts` / `/alerts/ack` | Alert events and operator acknowledgments |
| `/estop/state` / `/estop/trigger` / `/estop/reset` | Latching software E-stop state and controls |
| `/camera/image` | Raw RGB camera feed (`640x480` in sim; `1280x720` target on real `v4l2_camera`) |
| `/camera/image/compressed` | Compressed JPEG RGB feed (`camera_compressed_topic` arg/remap in `real_bringup.launch.py`, `compressed_jpeg_quality: 90`). Note: sim `rgb_camera` is `640x480`; `compressed_image_transport` is not installed on the laptop, so sim relies on `vision_gateway` relay (`enable_compressed_relay: true`) unless installed. |
| `/thermal/image` / `/thermal/image_color` | Raw and false-color thermal feeds (simulation only) |
| `/bridge/mqtt_connected` | Bridge MQTT connection status |
| `/dashboard/cmd_raw` | Raw incoming MQTT command relay |

### 3.2 MQTT Namespace (`amr_ix1/<robot_id>/`, default `robot_id=ix1`)
- `status`, `telemetry/pose`, `telemetry/joints`, `telemetry/sensors`
- `mission/status`, `mission/waypoints`, `mission/path`
- `events/alerts`
- `cmd/mission`, `cmd/nav/goal`, `cmd/estop`, `cmd/alerts/ack`

---

## 4. Planned Real-Hardware Device Names
*These are placeholders to be finalized with persistent `udev` rules during Phase 7 (physical bring-up).*

| Device | Planned Path | Status |
| :--- | :--- | :--- |
| ESP32 motor/sensor bridge | `/dev/esp32` (configured in `amr_ix1_ros2_control.xacro`) | Placeholder — finalize `udev` serial in `deploy/udev/99-amr-ix1.rules` |
| RPLIDAR C1 | `/dev/ttyUSB*` | TBD — assign persistent `udev` symlink (e.g. `/dev/rplidar`) |
| RGB Camera | `/dev/video0` | TBD — confirm on Raspberry Pi 5 |

## AI & Phase 4–5 Runtime Entries

| Component / Topic | Current Name / Path | Notes |
| :--- | :--- | :--- |
| Vision gateway package / node | `amr_ix1_vision` / `vision_gateway` | HTTP client to AI server + single-pass JPEG relay |
| AI health status | `/ai/status` | `std_msgs/String` (JSON, `TRANSIENT_LOCAL`) -> MQTT `ai/status` (QoS 1, retained) |
| AI patrol & gauge results | `/ai/result` | `std_msgs/String` (JSON) -> MQTT `ai/result` (QoS 1, not retained) |
| Station inspection handshake | `/ai/inspect_cmd`, `/ai/inspect_ack` | `inspection_mission` <-> `vision_gateway` |
| Gauge inspection readings | `/inspection/readings` | `std_msgs/String` (JSON) -> MQTT `inspection/readings` (QoS 1, not retained) |
| Hardware E-stop active flag | `/estop/hw_active` | Latched hardware E-stop input from ESP32 / safety relay |
| Robot-side violation evidence | `~/inspection_runs/alert_evidence/` | Saved on PPE/leak violations (`patrol_<req_id>.jpg`) when server omits `evidence.saved` |

## Phase 6 Autonomy Runtime Entries

| Component / Topic | Current Name / Path | Notes |
| :--- | :--- | :--- |
| Schedule command | `/mission/schedule_cmd` | `std_msgs/String` (JSON) from MQTT `cmd/schedule` -> `MissionScheduler` |
| Mission heartbeat | `/mission/heartbeat` | `std_msgs/Bool` at 2 Hz from `inspection_mission` -> `estop_gate_node` watchdog |
| Schedule config | `config/mission_schedule.yaml` | Validated and atomically persisted schedule rules |
| Status fields | `next_run`, `charging` | Added to `/mission/status` and MQTT `mission/status` |
