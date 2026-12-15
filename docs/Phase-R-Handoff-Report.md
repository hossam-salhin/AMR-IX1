# Phase R Handoff Report: AMR-IX1 Robot Revision & 4-DOF Articulated Inspection Arm

## 1. Executive Summary

**Phase R (Robot Revision)** of the **AMR-IX1 Autonomous Mobile Robot (AMR) Inspection System** has been completed, cleaned, and verified end-to-end on Git branch `robot-rev` (branched from backup tag `pre-robot-rev`).

The revision integrates the updated CAD mechanical assembly—featuring revised chassis dimensions, four new skid-steer wheel meshes, and a **4-DOF articulated inspection arm** (`shoulder_joint`, `elbow_joint`, `cam_stand_joint`, `cam_box_joint`)—across the URDF/Xacro description, Ignition Gazebo simulation, `ros2_control`, LiDAR self-occlusion filtering, Schema v2 mission waypoints, state-machine patrol/stow interlocks, MQTT Contract v1 telemetry, and the Three.js **3D Digital Twin**.

---

## 2. What Was Built & Modified (File Paths)

### 2.1 Robot Description & Kinematics (`src/amr_ix1_description/`)
- `urdf/amr_ix1_dimensions.xacro` *(new)*: Single source of truth for chassis bounds, wheel radius (`0.09725 m`), skid-steer wheel separation (`wheel_separation_multiplier: 0.9840`), sensor mounts, and arm origins.
- `urdf/amr_ix1_base.xacro`: Updated `base_link`, 4 wheel links (`FLW_Link`, `FRW_Link`, `RLW_Link`, `RRW_Link`), `lidar_Link`, `imu_Link`, and the 4-DOF arm kinematic chain (`arm_base_Link` $\rightarrow$ `shoulder_Link` $\rightarrow$ `elbow_Link` $\rightarrow$ `wrist_Link` $\rightarrow$ `cam_box_Link` $\rightarrow$ `cam_Link`), calibrating joint `0.0 rad` origins to fold completely beneath the LiDAR scan plane.
- `urdf/amr_ix1_gazebo.xacro`: Configured Gazebo Ignition Fortress plugins for RGB camera, gated thermal camera (`use_thermal`), IMU, and LiDAR.
- `urdf/amr_ix1_ros2_control.xacro`: Defined `ros2_control` command/state interfaces for the 4 arm joints with `initial_value = 0.0`.
- `meshes/visual/*.STL`: Replaced legacy `.STL` files with the 13 revised visual meshes (`base_link`, 4 wheels, `lidar_Link`, `imu_Link`, and 6 arm/camera links).

### 2.2 Simulation, Bringup & Controllers (`src/amr_ix1_gazebo/`, `src/amr_ix1_bringup/`)
- `src/amr_ix1_gazebo/config/controllers.yaml` & `src/amr_ix1_bringup/config/controllers_real.yaml`: Configured `arm_controller` (`joint_trajectory_controller`) managing `shoulder_joint`, `elbow_joint`, `cam_stand_joint`, and `cam_box_joint`.
- `src/amr_ix1_gazebo/launch/gazebo.launch.py` & `src/amr_ix1_bringup/launch/real_bringup.launch.py`: Chained controller spawners (`joint_state_broadcaster` $\rightarrow$ `diff_drive_controller` $\rightarrow$ `arm_controller`) via `OnProcessExit` to avoid startup race conditions.

### 2.3 Navigation & LiDAR Self-Occlusion Filter (`src/amr_ix1_navigation/`)
- `config/laser_filter.yaml` *(new)* & `config/nav2_params.yaml`: Configured `LaserScanBoxFilter` to filter arm/chassis self-returns onto `/lidar_filtered`, preventing phantom obstacles in the local costmap while the arm is in `PATROL` or `DEPLOY` poses.

### 2.4 Waypoints & Mission State Machine (`src/amr_ix1_mission/`)
- `config/inspection_waypoints_cell_centers.yaml` & `amr_ix1_mission/waypoint_recorder.py`: Migrated all inspection stations to **Schema v2** (`x`, `y`, `yaw`, `arm`, `cam_box_angle`, `dwell`).
- `amr_ix1_mission/inspection_mission.py`: Implemented the 4-DOF mission state machine (`IDLE`, `NAVIGATE` with `PATROL_ARM_POSE`, `ARRIVED`, `DEPLOY`, `AIM`, `CAPTURE` + AI server ack handshake, `PATROL`/`STOW`, `NEXT`), hard `0.0 rad` stow interlock (`DEFAULT_ARM_TIMEOUT_SEC = 15.0`) prior to docking/pause/cancel, and `arm_state` reporting.

### 2.5 Telemetry Bridge & 3D STL Digital Twin (`src/amr_dashboard_bridge/`, `dashboard/`, `docs/`)
- `src/amr_dashboard_bridge/amr_dashboard_bridge/telemetry_node.py` & `docs/mqtt_contract.md`: Extended `telemetry/joints` with 4-DOF arm angles and `mission/status` with `arm_state`.
- `src/amr_dashboard_bridge/amr_dashboard_bridge/estop_gate_node.py`: Added immediate arm trajectory freeze when E-STOP latches.
- `dashboard/node-red/flows.json`, `settings.js`, `docker-compose.yml`, `public/`: Mounted `.STL` meshes and factory floorplan into FlowFuse Dashboard 2.0 for real-time 4-DOF Digital Twin articulation.

---

## 3. Final URDF Joint Names, Limits & `.STL` Mesh Paths

### 3.1 4-DOF Arm Joints (Stowed Reference = `0.0 rad` on All Joints)

| Joint Name | Parent $\rightarrow$ Child Link | Rotation Axis (`xyz`) | Lower Limit (`rad`) | Upper Limit (`rad`) | Role |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `shoulder_joint` | `arm_base_Link` $\rightarrow$ `shoulder_Link` | `0.0 -1.0 0.0` | `-1.640000` | `0.030000` | Primary arm pitch |
| `elbow_joint` | `shoulder_Link` $\rightarrow$ `elbow_Link` | `0.0 -1.0 0.0` | `-0.107500` | `2.954000` | Secondary forearm pitch |
| `cam_stand_joint` | `elbow_Link` $\rightarrow$ `wrist_Link` | `0.0 -1.0 0.0` | `-0.523800` | `1.204080` | Wrist pitch tilt |
| `cam_box_joint` | `wrist_Link` $\rightarrow$ `cam_box_Link` | `0.031338 0.0 0.99951` | `-1.650800` | `1.490800` | Camera housing pan (yaw) |

### 3.2 Final `.STL` Visual Mesh Paths
All active visual meshes reside in `src/amr_ix1_description/meshes/visual/` (and are mirrored in `dashboard/node-red/public/meshes/visual/` for the Three.js Digital Twin):
- **Chassis & Mobility:** `base_link.STL`, `FLW_Link.STL`, `FRW_Link.STL`, `RLW_Link.STL`, `RRW_Link.STL`
- **Navigation Sensors:** `lidar_Link.STL`, `imu_Link.STL`
- **4-DOF Arm & Payload:** `arm_base_Link.STL`, `shoulder_Link.STL`, `elbow_Link.STL`, `wrist_Link.STL`, `cam_box_Link.STL`, `cam_Link.STL`

---

## 4. Final Interfaces (ROS 2 & MQTT Contract v1)

### 4.1 Key ROS 2 Topics & Controllers
- `/joint_states` (`sensor_msgs/msg/JointState`): Publishes `shoulder_joint`, `elbow_joint`, `cam_stand_joint`, `cam_box_joint`, and the 4 wheel joints.
- `/arm_controller/joint_trajectory` (`trajectory_msgs/msg/JointTrajectory`): Position trajectory command interface for the 4-DOF arm.
- `/lidar_filtered` (`sensor_msgs/msg/LaserScan`): Box-filtered scan consumed by Nav2 costmaps, SLAM Toolbox, and AMCL.
- `/mission/status` (`std_msgs/msg/String`, JSON): Includes `"arm_state": "stowed" | "moving" | "deployed" | "unknown"` and current mission phase.

### 4.2 Updated MQTT Payloads (`amr_ix1/ix1/...`)
- **`amr_ix1/ix1/telemetry/joints` (QoS 0, 10 Hz):**
  ```json
  {
    "v": 1,
    "ts": 1797353144.95,
    "arm": {
      "shoulder": -0.25,
      "elbow": 0.654,
      "wrist": 1.047,
      "cam_box_angle": 0.0
    },
    "shoulder": -0.25,
    "elbow": 0.654,
    "wrist": 1.047,
    "cam_box_angle": 0.0,
    "cam_stand": { "pitch": 1.047 },
    "wheels": {
      "fl": { "pos": 1.24, "vel": 0.0 },
      "fr": { "pos": 1.24, "vel": 0.0 },
      "rl": { "pos": 1.24, "vel": 0.0 },
      "rr": { "pos": 1.24, "vel": 0.0 }
    }
  }



- **`amr_ix1/ix1/mission/status` (QoS 1, retained):**
```json
{
  "v": 1,
  "ts": 1797353144.96,
  "state": "navigating",
  "phase": "NAVIGATE",
  "arm_state": "deployed",
  "station": "electric_1",
  "index": 0,
  "total": 10,
  "progress": 0.0
}

```



---

## 5. Exact Commands to Build, Run & Verify

```bash
# 1. Build workspace
cd ~/ROS2_Master_Journey/AMR_inspection
colcon build --symlink-install
source install/setup.bash

# 2. Start Dashboard containers (Mosquitto + Node-RED)
docker compose -f dashboard/docker-compose.yml up -d

# 3. Launch Simulation, Navigation, Bridge & Mission Daemon (in separate terminals)
ros2 launch amr_ix1_gazebo gazebo.launch.py
ros2 launch amr_ix1_navigation navigation.launch.py
ros2 launch amr_dashboard_bridge bridge.launch.py use_sim_time:=true
ros2 run amr_ix1_mission inspection_mission --ros-args -p use_sim_time:=true

```

---

## 6. Known Issues & Notes for Next Phases

* **Known Behavior on E-STOP Unlatch $\rightarrow$ Immediate Dock:** When E-STOP latches while the arm is at maximum elevation and is later unlatched, stowing all 4 joints back to `0.0 rad` takes ~10–11 s; `DEFAULT_ARM_TIMEOUT_SEC` was increased to `15.0 s` in `inspection_mission.py` so the first `dock` command completes without a premature stow timeout.
* **Collision Geometry:** Legacy collision `.STL` files were removed from `amr_ix1_description/meshes/collision/`; `amr_ix1_base.xacro` uses lightweight primitive collision shapes for fast Gazebo physics stepping.
* **Hardware Bringup Notes:** On the physical robot (Raspberry Pi 5 + ESP32), `use_thermal` defaults to `false` (camera box carries RGB camera + physical gas sensor), and `real_bringup.launch.py` exposes the exact same `/joint_states`, `/arm_controller/joint_trajectory`, and `/lidar_filtered` interfaces without requiring changes to `inspection_mission` or the dashboard.
