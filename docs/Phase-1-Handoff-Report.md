# AMR-IX1 Phase 1 Handoff Report: Telemetry Bridge, Sensor Simulators, Broker Security & Dashboard v1

## 1. What Was Built (with File Paths)

* **ROS 2 Dashboard Bridge Package (`src/amr_dashboard_bridge/`)**
* `src/amr_dashboard_bridge/amr_dashboard_bridge/telemetry_node.py`: Rewritten hardware-agnostic ROS 2 → MQTT v1 bridge supporting `paho-mqtt` 1.x and 2.x, non-blocking `connect_async` with automatic reconnection, Last Will & Testament (`status` offline/online), TF `map -> base_footprint` pose lookup with `/diff_drive_controller/odom` fallback, joint telemetry, spatial sensor forwarding, downsampled Nav2 `/plan` polyline publishing, and mission status/waypoint bridging.
* `src/amr_dashboard_bridge/amr_dashboard_bridge/gas_sim_node.py`: Spatial 2D Gaussian methane (`ch4_ppm`) leak-field simulator in the `map` frame publishing `/gas/ch4` (`std_msgs/msg/Float32`) at 2 Hz.
* `src/amr_dashboard_bridge/amr_dashboard_bridge/battery_sim_node.py`: Speed- and idle-current-dependent battery discharge simulator publishing `/battery_state` (`sensor_msgs/msg/BatteryState`) at 2 Hz.
* `src/amr_dashboard_bridge/config/bridge_params.yaml`: Configurable parameters for `amr_telemetry_bridge` (robot ID, MQTT host/port/credentials, ROS topics, TF frames, and publish rates).
* `src/amr_dashboard_bridge/config/sim_sensors.yaml`: Parameters for `gas_sim_node` (leak coordinates near `valve_1` and `pump_2`, peak ppm, sigma, baseline, noise) and `battery_sim_node` (10S Li-ion 33V–42V curve, capacity, current gains).
* `src/amr_dashboard_bridge/launch/bridge.launch.py`: Unified launch file starting `telemetry_node` and conditionally launching `gas_sim_node` + `battery_sim_node` via `use_sim_sensors:=true|false`.
* `src/amr_dashboard_bridge/package.xml` & `src/amr_dashboard_bridge/setup.py`: Added `python3-paho-mqtt`, `python3-yaml`, `tf2_ros`, `ament_index_python`, console entry points, and installation rules for `launch/` and `config/`.


* **Mission Node Integration (`src/amr_ix1_mission/`)**
* `src/amr_ix1_mission/amr_ix1_mission/inspection_mission.py`: Patched to publish `/mission/waypoints` (`std_msgs/msg/String` JSON) at startup and `/mission/status` (`std_msgs/msg/String` JSON) across `idle`, `navigating`, `inspecting`, and `completed` transitions.


* **Mosquitto Security & Broker Configuration (`dashboard/mosquitto/`)**
* `dashboard/mosquitto/amr_ix1.conf` (installed to `/etc/mosquitto/conf.d/amr_ix1.conf`): Disables anonymous access (`allow_anonymous false`), enables `/etc/mosquitto/passwd` + `/etc/mosquitto/acl`, and opens an optional WebSockets listener on port `9001` alongside TCP `1883`.
* `dashboard/mosquitto/acl` (installed to `/etc/mosquitto/acl`): Enforces role-based ACLs for `bridge_user` (read/write `amr_ix1/#`) and `dashboard_user` (read `amr_ix1/#`, write `amr_ix1/+/cmd/#`).


* **Node-RED FlowFuse Dashboard 2.0 & Three.js Digital Twin (`dashboard/node-red/`)**
* `dashboard/node-red/flows.json`: Subscribes to all Phase 1 MQTT Contract v1 topics as `dashboard_user`, displays online/offline bridge status, CH4 ppm gauge, battery % gauge, live pose readout, mission progress, an interactive Three.js 3D digital twin (animated wheels, camera stand pitch, waypoint beacons, Nav2 path polyline), and a dynamic-hostname (`window.location.hostname:8080`) RGB camera stream (`web_video_server`) compatible with remote LAN devices.


* **Documentation (`docs/`)**
* `docs/mqtt_contract.md`: Full specification of MQTT Contract v1, ACL policies, topic QoS/retention rates, JSON schemas, and CLI verification commands.



---

## 2. Final Interfaces

### 2.1 Hardware-Agnostic ROS 2 Topics (Consumed by `amr_dashboard_bridge`)

| ROS Topic | Message Type | Publisher (Sim / Bag) | Publisher (Real Hardware Later) |
| --- | --- | --- | --- |
| `/tf` & `/tf_static` | `tf2_msgs/msg/TFMessage` | AMCL / SLAM Toolbox / Robot State Publisher | AMCL / SLAM Toolbox / Robot State Publisher |
| `/diff_drive_controller/odom` | `nav_msgs/msg/Odometry` | `diff_drive_controller` (Gazebo / Bag) | `diff_drive_controller` (ros2_control on Pi 5) |
| `/joint_states` | `sensor_msgs/msg/JointState` | `joint_state_broadcaster` | `joint_state_broadcaster` |
| `/gas/ch4` | `std_msgs/msg/Float32` | `gas_sim_node` (`use_sim_sensors:=true`) | ESP32 MQ-4 bridge (`use_sim_sensors:=false`) |
| `/battery_state` | `sensor_msgs/msg/BatteryState` | `battery_sim_node` (`use_sim_sensors:=true`) | ESP32 battery monitor (`use_sim_sensors:=false`) |
| `/plan` | `nav_msgs/msg/Path` | Nav2 planner server | Nav2 planner server |
| `/mission/status` | `std_msgs/msg/String` (JSON) | `inspection_mission.py` (or bridge fallback) | `inspection_mission.py` |
| `/mission/waypoints` | `std_msgs/msg/String` (JSON) | `inspection_mission.py` (or YAML fallback) | `inspection_mission.py` |
| `/camera/image` | `sensor_msgs/msg/Image` (`rgb8`) | Gazebo RGB camera / Bag | USB/CSI RGB camera on Pi 5 |

### 2.2 MQTT Contract v1 (`base: amr_ix1/<robot_id>/`, default `ix1`)

* **`amr_ix1/ix1/status`** (`QoS 1, retain=true`, on connect / LWT):
```json
{"v": 1, "ts": 1795751293.022, "state": "online"}

```


* **`amr_ix1/ix1/telemetry/pose`** (`QoS 0`, 10 Hz):
```json
{"v": 1, "ts": 1795751545.865, "frame": "map", "x": 18.429, "y": 26.743, "yaw": 0.951, "vx": 0.3, "wz": 0.206, "source": "tf"}

```


* **`amr_ix1/ix1/telemetry/joints`** (`QoS 0`, 10 Hz):
```json
{"v": 1, "ts": 1795751545.865, "cam_stand": {"pitch": 0.0}, "wheels": {"F_R_W_joint": {"pos": 751.1049, "vel": 2.5822}, "F_L_W_joint": {"pos": 742.9937, "vel": 1.2887}, "B_R_W_joint": {"pos": 751.1049, "vel": 2.5822}, "B_L_W_joint": {"pos": 742.9937, "vel": 1.2887}}}

```


* **`amr_ix1/ix1/telemetry/sensors`** (`QoS 0`, 2 Hz):
```json
{"v": 1, "ts": 1795742105.224, "ch4_ppm": 17.6, "battery_pct": 97.8, "battery_v": 41.8}

```


* **`amr_ix1/ix1/mission/status`** (`QoS 1, retain=true`, on change):
```json
{"v": 1, "ts": 1795751504.07, "state": "navigating", "station": "valve_1", "index": 6, "total": 8, "progress": 75.0}

```


* **`amr_ix1/ix1/mission/waypoints`** (`QoS 1, retain=true`, on start/update):
```json
{"v": 1, "ts": 1795751293.022, "frame": "map", "total": 8, "stations": [{"index": 0, "name": "electric_1", "x": 22.97, "y": -11.306, "yaw": -1.54, "camera_pitch": 0.0}]}

```


* **`amr_ix1/ix1/mission/path`** (`QoS 0`, on change, <= 120 points):
```json
{"v": 1, "ts": 1795743032.45, "frame": "map", "points": [{"x": 19.243, "y": -10.792}, {"x": 19.41, "y": -10.95}]}

```


* **Reserved for Phase 3:** `amr_ix1/ix1/events/alerts` (`QoS 1`), `amr_ix1/ix1/cmd/#` (`QoS 1`).

### 2.3 Key Parameters & Credentials

* **Launch Arguments (`bridge.launch.py`):** `use_sim_time` (default `false`), `use_sim_sensors` (default `true`).
* **Mosquitto Accounts:**
* Bridge: `bridge_user` / `ix1_bridge_password` (configured in `src/amr_dashboard_bridge/config/bridge_params.yaml`).
* Dashboard/CLI: `dashboard_user` / `ix1_dashboard_password` (configured in Node-RED `Local Mosquitto` node).



---

## 3. Exact Commands to Run and Test

### Build Packages

```bash
cd ~/ROS2_Master_Journey/AMR_inspection
colcon build --packages-select amr_dashboard_bridge amr_ix1_mission --symlink-install
source install/setup.bash

```

### Run Full Dashboard Stack (Using Phase 0 Rosbag, No Gazebo Required)

1. **Terminal 1 — Bag Playback:**
```bash
ros2 bag play /path/to/your/bag_folder --clock

```


2. **Terminal 2 — Telemetry Bridge + Simulated Sensors:**
```bash
source ~/ROS2_Master_Journey/AMR_inspection/install/setup.bash
ros2 launch amr_dashboard_bridge bridge.launch.py use_sim_time:=true use_sim_sensors:=true

```


3. **Terminal 3 — RGB Video Stream Server (`:8080`):**
```bash
ros2 run web_video_server web_video_server --ros-args -p use_sim_time:=true

```


4. **Terminal 4 — Node-RED Dashboard (`:1880`):**
```bash
cp ~/ROS2_Master_Journey/AMR_inspection/dashboard/node-red/flows.json ~/.node-red/flows.json
node-red

```


Open `http://localhost:1880/dashboard/page1` (or `http://<UBUNTU_LAN_IP>:1880/dashboard/page1` from another device on the same network).

### Verify MQTT Contract & Broker Security

```bash
# Authenticated read test (returns live JSON payloads):
mosquitto_sub -h localhost -u dashboard_user -P ix1_dashboard_password -t "amr_ix1/ix1/#" -C 5 -v

# Anonymous rejection test (must fail with 'not authorised'):
mosquitto_sub -h localhost -t "amr_ix1/#" -C 1 -W 2

```

---

## 4. Known Issues and What Was Not Done

* **Reserved Phase 3 Topics Not Implemented Yet:** `amr_ix1/<robot_id>/events/alerts` (threshold alerts for high CH4 ppm, low battery, navigation failures) and `amr_ix1/<robot_id>/cmd/#` (teleop/mission start-stop-pause controls from the dashboard) were intentionally left out of Phase 1 scope.
* **Three.js 3D Model Geometry:** The Three.js digital twin currently uses procedural primitive meshes (chassis, 4 rotating wheels with spoke indicators, LiDAR cylinder, articulated camera head) rather than loading the binary `.STL` meshes from `amr_ix1_description/meshes/visual/`, and does not yet render the occupancy grid (`/map`) as a floor texture.
* **Duplicate `inspection_mission.py`:** As noted in Phase 1 requirements, the legacy copy at `src/amr_ix1_navigation/amr_ix1_navigation/inspection_mission.py` was left untouched; only `src/amr_ix1_mission/amr_ix1_mission/inspection_mission.py` was patched.
* **Node-RED Credentials Storage:** Node-RED stores broker passwords separately in `~/.node-red/flows_cred.json` (excluded from `flows.json`), so deploying `flows.json` on a fresh machine requires entering `ix1_dashboard_password` once in the `Local Mosquitto` node UI.

---

## 5. Decisions Made and Why

* **Strict Separation of Sensor Simulation from Telemetry Bridge:** `gas_sim_node` and `battery_sim_node` publish standard ROS 2 topics (`/gas/ch4`, `/battery_state`), while `telemetry_node` only subscribes to ROS topics. Setting `use_sim_sensors:=false` cleanly swaps in real ESP32 hardware without modifying bridge code.
* **TF Primary + Odom Fallback for Pose:** `telemetry_node` queries `tf2_ros` (`map -> base_footprint`) first (`"source": "tf"`) to prevent odometry drift on the dashboard, falling back to `/diff_drive_controller/odom` (`"source": "odom"`) if localization TF is temporarily unavailable.
* **Bag-Playback Mission Progress Fallback:** Because the Phase 0 rosbag predates `/mission/status`, `telemetry_node` infers station progress from `/plan` goal proximity and robot velocity whenever no external `/mission/status` publisher is active, automatically yielding when `inspection_mission.py` runs.
* **Non-Blocking MQTT Connection (`connect_async`):** Ensures `telemetry_node` starts cleanly even if Mosquitto is down or restarting, automatically reconnecting and republishing retained `status` and `mission/waypoints`.
* **Dynamic Hostname for Camera Stream:** Using `window.location.hostname` in the Node-RED camera template allows phones/tablets on the local network to load the `:8080` MJPEG stream without editing `flows.json`.

---

## 6. What the Next Phase Must Know or Change

* **Real Hardware Transition (`amr_ix1_bringup`):** When bringing up the Raspberry Pi 5 + ESP32 + RPLIDAR C1, launch the bridge with `use_sim_time:=false use_sim_sensors:=false` and ensure the ESP32 micro-ROS/serial node publishes `/gas/ch4` (`std_msgs/msg/Float32`) and `/battery_state` (`sensor_msgs/msg/BatteryState`), while the Pi 5 camera node publishes `/camera/image` (`rgb8`).
* **Phase 2 / Phase 3 Extensions:**
* **Alerts & Events (`events/alerts`):** Implement threshold monitoring (e.g., CH4 > 40 ppm warning / > 75 ppm critical, battery < 20%, Nav2 goal failure) in `telemetry_node` or a dedicated alert node publishing to `amr_ix1/ix1/events/alerts` (`QoS 1`).
* **Bidirectional Commands (`cmd/#`):** `bridge_user` already has ACL `read` permission on `amr_ix1/+/cmd/#` and `dashboard_user` already has `write` permission on `amr_ix1/+/cmd/#`—subscribe to `amr_ix1/<robot_id>/cmd/#` in `telemetry_node` to translate dashboard commands (mission start/abort, camera pitch, e-stop) into ROS 2 actions/topics.
* **Firewall Ports for LAN Access:** If `ufw` is active on the host, ports `1880/tcp` (Node-RED) and `8080/tcp` (`web_video_server`) must remain open for external dashboard clients.