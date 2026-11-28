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
