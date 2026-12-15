# AMR-IX1 Dashboard & Replay Stack (Phase 2)

## 1. Quick Start (One-Command Launch)

### A. Start Infrastructure (Mosquitto Broker + Secured Node-RED)
Ensure `dashboard/.env` is configured (see `.env` template below; never commit `.env` to git):
```env
NODERED_ADMIN_USER=admin
NODERED_ADMIN_PASS_HASH=<bcrypt_hash_from_node-red_admin_hash-pw>
MQTT_DASHBOARD_USER=dashboard_user
MQTT_DASHBOARD_PASS=<your_mqtt_password>

```

Launch both containers with one command:

```bash
cd AMR_inspection/dashboard
docker compose up -d

```

*(Note: If host `mosquitto.service` is running on port 1883, stop it first via `sudo systemctl stop mosquitto` so the Docker container can bind ports `1883` and `9001`.)*

### B. Start Full ROS 2 Replay & Video Stream (No Gazebo Required)

Run the telemetry bridge, simulated CH4/battery sensors, `web_video_server`, and `ros2 bag play --clock` with a single launch command:

```bash
source ~/ROS2_Master_Journey/AMR_inspection/install/setup.bash
ros2 launch amr_dashboard_bridge replay.launch.py bag_path:=/path/to/mission_bag_0 loop:=true

```

Open the dashboard at:

* **Local:** `http://localhost:1880/dashboard/page1`
* **LAN / Mobile:** `http://<HOST_IP>:1880/dashboard/page1`
* **Node-RED Editor (Protected via `adminAuth`):** `http://localhost:1880`

---

## 2. Dashboard Pages & Features

1. **Overview (`/page1`):**
* **Telemetry & Sensors:** Live `ONLINE`/`OFFLINE` badge (via MQTT LWT), CH4 ppm and Battery % gauges with color thresholds, and `map -> base_footprint` pose readout.
* **Stale-Data Watchdog:** Automatically greys out dashboard cards if no telemetry arrives for **2.0 seconds**.
* **Mission Progress:** Real-time station index, target station name, state (`idle`, `navigating`, `inspecting`, `completed`), and completion percentage.
* **3D Digital Twin:** Interactive Three.js view displaying the factory map, robot pose, rotating wheels, camera mast pitch, inspection stations, and planned Nav2 path.
* **Inspection Camera Feed:** Live MJPEG stream with RGB / Thermal topic toggle.


2. **Map:** 2D factory floorplan (`Main_AMR_IX1_map`) scaled via `resolution` and `origin`, plotting waypoints, live robot pose, and trajectory trail.
3. **Alerts:** Placeholder view reserved for Phase 3 threshold alarms (`events/alerts`).

---

## 3. Video Stream Optimization & Bandwidth Analysis

`web_video_server` is configured in `replay.launch.py` to transcode `/camera/image` (`sensor_msgs/msg/Image`) into MJPEG (`640x480`, `quality=70`, `~10 fps`):

| Transport Mode | Resolution & Rate | Frame Size | Bandwidth Consumption |
| --- | --- | --- | --- |
| **Uncompressed ROS 2 (`rgb8`)** | `640x480` @ `30 fps` | `921.6 KB` | `~27.6 MB/s` (`~221 Mbps`) |
| **Optimized MJPEG (`quality=70`)** | `640x480` @ `10 fps` | `25 – 40 KB` | `250 – 400 KB/s` (`2.0 – 3.2 Mbps`) |

* **Result:** **>98% bandwidth reduction**, enabling smooth multi-device streaming over factory Wi-Fi without saturating telemetry links.

## 4. Complete System Overview & Beginner's Operations Guide

This section is written as a self-contained reference for anyone operating, testing, or deploying the **AMR-IX1 Dashboard & Telemetry Stack** for the first time.

### 4.1 How the System Works (Architecture at a Glance)

```text
[ Gazebo Sim / Real Robot / Rosbag ]
               │  (ROS 2 Topics: /tf, /odom, /joint_states, /lidar, /plan, /camera/image, /gas/ch4, /battery_state)
               ▼
[ amr_dashboard_bridge (ROS 2 Nodes) ]
  ├── telemetry_node   ──► Publishes pose, joints, sensors, path & waypoints to MQTT
  ├── command_node     ──► Receives UI commands (Start/Pause/GoTo/NavGoal) from MQTT -> ROS 2
  ├── estop_gate_node  ──► Enforces Emergency Stop safety gate on velocity commands
  ├── alert_node       ──► Evaluates CH4, battery, thermal & health thresholds -> MQTT alerts
  └── gas/battery_sim  ──► Simulated sensor publishers (disabled on real hardware)
               │
               ├──► [ Mosquitto MQTT Broker (Docker :1883 / :9001) ] ──► [ Node-RED Dashboard (:1880) ]
               └──► [ web_video_server (ROS 2 :8080) ] ──────────────────► [ Live MJPEG Camera Feed ]

```

* **Single Source of Truth for Waypoints:** Both `inspection_mission` (`amr_ix1_mission`) and `telemetry_node` (`amr_dashboard_bridge`) read the same waypoints YAML file (default: `inspection_waypoints_cell_centers.yaml`). When `telemetry_node` connects to MQTT, it publishes the station list (`retained`) to `amr_ix1/ix1/mission/waypoints`, which dynamically populates the **Go To Station** dropdown and map markers in Node-RED.
* **Single Source of Truth for the Active Map:** The 2D Occupancy Map and 3D Digital Twin in Node-RED dynamically load `active_map.json` (metadata: `resolution`, `origin`, `width_px`, `height_px`) and `active_map.png` from Node-RED's static directory (`http://<HOST_IP>:1880/active_map.json`).

---

### 4.2 Switching Maps & Environments (Gazebo ↔ Campus / Bringup)

Whenever you create a new map (`.yaml` + `.pgm`) or move the robot to a new site (e.g., the university campus), follow these exact steps:

#### Step A: Place Your Map & Waypoints Files

1. **Map files (`.yaml` and `.pgm`):** Place them in `src/amr_ix1_navigation/maps/campus/` (or `src/amr_ix1_navigation/maps/`).
* *Note:* Open the `.yaml` file and verify that the `image:` field points to the exact `.pgm` filename in the same folder.


2. **Waypoints file (`.yaml`):** Place your new station coordinates file in `src/amr_ix1_mission/config/` (or keep its full path handy).

#### Step B: Update the Active Map for the Dashboard (2D & 3D Views)

Run the map preparation helper script **once** whenever you switch to a different map:

```bash
cd ~/ROS2_Master_Journey/AMR_inspection
python3 src/amr_ix1_navigation/scripts/prepare_dashboard_map.py \
  --map-yaml src/amr_ix1_navigation/maps/campus/<YOUR_MAP_NAME>.yaml \
  --assets-dir dashboard/node-red/assets \
  --public-dir ~/.node-red/public

```

If Node-RED is running inside the `amr_ix1_nodered` Docker container serving `/data`, sync the generated files into the container and restart it:

```bash
docker cp dashboard/node-red/assets/active_map.png amr_ix1_nodered:/data/active_map.png
docker cp dashboard/node-red/assets/active_map.json amr_ix1_nodered:/data/active_map.json
docker restart amr_ix1_nodered

```

*(Note: Launching `gazebo.launch.py` automatically runs `prepare_dashboard_map.py` with the default simulation map `Main_AMR_IX1_map.yaml`.)*

#### Step C: Launch the Stack for Your Target Environment

| Environment | Commands to Run (in separate terminals after `source install/setup.bash`) |
| --- | --- |
| **1. Gazebo Simulation** *(Default)* | **Terminal 1 (Sim):** `ros2 launch amr_ix1_gazebo gazebo.launch.py`<br>

<br>**Terminal 2 (Nav2):** `ros2 launch amr_ix1_navigation navigation.launch.py use_sim_time:=true`<br>

<br>**Terminal 3 (Bridge + Video):** `ros2 launch amr_dashboard_bridge bridge.launch.py use_sim_time:=true` + `ros2 run web_video_server web_video_server --ros-args -p use_sim_time:=true`<br>

<br>**Terminal 4 (Mission):** `ros2 run amr_ix1_mission inspection_mission` |
| **2. Bringup / Campus** *(Mock or Real Robot)* | **Terminal 1 (Bringup):** `ros2 launch amr_ix1_bringup real_bringup.launch.py hardware:=real` *(or `mock`)*<br>

<br>**Terminal 2 (Nav2):** Launch Nav2 with `use_sim_time:=false` and your campus map YAML<br>

<br>**Terminal 3 (Bridge):** `ros2 launch amr_dashboard_bridge bridge.launch.py use_sim_time:=false use_sim_sensors:=false use_thermal:=false waypoints_file:=<CAMPUS_WAYPOINTS>.yaml`<br>

<br>**Terminal 4 (Mission):** `ros2 run amr_ix1_mission inspection_mission --ros-args -p use_sim_time:=false -p waypoints_file:=<CAMPUS_WAYPOINTS>.yaml` |
| **3. Offline Replay** *(No Robot/Gazebo)* | **Single Command:** `ros2 launch amr_dashboard_bridge replay.launch.py bag_path:=/full/path/to/bag_folder loop:=true` |

#### Step D: Refresh the Browser

Open `http://localhost:1880/dashboard/page1` and press **`Ctrl + Shift + R`** (Hard Refresh) so the browser reloads the updated `active_map.png`, `active_map.json`, and station dropdown list.

---

### 4.3 Quick Troubleshooting Checklist for New Users

* **Dashboard shows "OFFLINE" or greyed-out widgets (`[STALE >2s]`):**
* Verify Docker containers are running: `docker ps` (`amr_ix1_mosquitto` and `amr_ix1_nodered` must be `Up`).
* Ensure `bridge.launch.py` is running and `use_sim_time` matches your environment (`true` for Gazebo/Rosbag, `false` for Real/Mock Bringup).


* **Port `1883` already in use when starting Docker Compose:**
* Stop the host system Mosquitto service so Docker can bind the port: `sudo systemctl stop mosquitto`.


* **New stations in YAML do not appear in the "Go To Station" dropdown:**
* Confirm `telemetry_node` loaded the intended `waypoints_file` (check terminal logs on startup) and hard-refresh the browser (`Ctrl + Shift + R`).


* **Map image or scale looks wrong after switching maps:**
* Re-run `prepare_dashboard_map.py` pointing to the active `.yaml` map, copy `active_map.png` and `active_map.json` to `amr_ix1_nodered:/data/`, restart `amr_ix1_nodered`, and hard-refresh the browser.
