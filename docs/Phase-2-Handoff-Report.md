# AMR-IX1 Phase 2 Handoff Report: Multi-Page Dashboard, Replay Stack, Stale Watchdog, Stream Optimization & Docker Compose

## 1. What Was Built (with File Paths)
* **ROS 2 Replay & Telemetry Stack (`src/amr_dashboard_bridge/` & `src/amr_ix1_mission/`):**
  * `src/amr_dashboard_bridge/launch/replay.launch.py`: Unified launch file orchestrating `amr_telemetry_bridge`, `gas_sim_node`, `battery_sim_node`, `web_video_server` (`640x480`, MJPEG, configurable quality), and `ros2 bag play --clock` with `loop:=true|false`.
  * `src/amr_dashboard_bridge/amr_dashboard_bridge/telemetry_node.py` & `gas_sim_node.py`: Added 1.5s TF startup settling guard, automatic TF2 buffer reset + `/tf_static` cache restoration upon `ros2 bag play --loop` clock rollbacks (preventing `TF_OLD_DATA` stalls), refined inferred mission status settling (`0.25s` stop dwell before marking `inspecting`), and increased sensor publish rate to `5.0 Hz`.
  * `src/amr_ix1_mission/amr_ix1_mission/inspection_mission.py`: Updated progress calculation to advance only upon confirmed station arrival/completion and emit `failed` state on navigation failure.
* **Node-RED FlowFuse Dashboard 2.0 (`dashboard/node-red/`):**
  * `dashboard/node-red/flows.json`:
    * **Overview (`/page1`):** Live `ONLINE`/`OFFLINE` status badge (MQTT LWT), CH4 ppm and Battery % gauges with threshold colors, `map -> base_footprint` pose readout, Mission Progress panel, interactive Three.js 3D Digital Twin (factory map texture, robot pose, 4-wheel rotation, camera mast pitch, station beacons, Nav2 path), and RGB/Thermal MJPEG camera stream toggle (`window.location.hostname:8080`).
    * **Map:** 2D `Main_AMR_IX1_map` floorplan scaled via YAML `resolution` and `origin`, plotting live robot pose, trajectory trail, waypoints, and planned path.
    * **Alerts:** Empty placeholder page reserved for Phase 3 threshold alarms (`events/alerts`).
    * **Stale-Data Watchdog:** 2.0-second `trigger` node + Vue 3 `ui-template` handler that automatically greys out dashboard cards (`grayscale(100%)`, `opacity: 0.45`) if no telemetry arrives for 2.0 seconds.
  * `dashboard/node-red/settings.js`: Configures `flowFile: 'flows.json'`, `httpStatic: '/data/'` (serving static map assets), and environment-driven `adminAuth` credentials (`NODERED_ADMIN_USER`, `NODERED_ADMIN_PASS_HASH`).
  * `dashboard/node-red/Main_AMR_IX1_map.png`: Factory occupancy floorplan served statically by Node-RED for both the 2D Map page and the 3D Digital Twin floor texture.
* **Containerized Infrastructure & Documentation (`dashboard/` & `docs/`):**
  * `dashboard/docker-compose.yml`: Runs `eclipse-mosquitto:2` (`1883`, `9001`) and `nodered/node-red:latest` (`1880`) on an internal bridge network with mounted configs/secrets kept out of git (`.env`, `mosquitto/passwd`).
  * `dashboard/README.md`: Documents one-command startup (`docker compose up -d` + `replay.launch.py`) and MJPEG vs. raw `rgb8` video bandwidth analysis (>98% reduction).
  * `docs/engineering_log.md`: Added **Session 23** documenting all Phase 2 changes, build/runtime verification, and remaining Phase 3 scope.

---

## 2. Final Interfaces
### 2.1 Container & Service Endpoints
* **Mosquitto Broker (`amr_ix1_mosquitto`):**
  * Internal Docker DNS: `mosquitto:1883` (used by Node-RED `Local Mosquitto` config)
  * Host TCP / WebSockets: `localhost:1883` / `localhost:9001`
  * Credentials: `bridge_user` / `ix1_bridge_password` (ROS bridge), `dashboard_user` / `ix1_dashboard_password` (Node-RED & CLI)
* **Node-RED & Dashboard 2.0 (`amr_ix1_nodered`):**
  * Dashboard UI: `http://<HOST_IP>:1880/dashboard/page1`
  * Protected Flow Editor (`adminAuth`): `http://<HOST_IP>:1880` (credentials in `dashboard/.env`)
  * Static Map Texture URL: `http://<HOST_IP>:1880/Main_AMR_IX1_map.png`
* **Video Stream Server (`web_video_server`):**
  * MJPEG Stream: `http://<HOST_IP>:8080/stream?topic=/camera/image&type=mjpeg&width=640&height=480&quality=70`
  * Bandwidth: `250 – 400 KB/s` (`2.0 – 3.2 Mbps`) at `640x480` @ `~10 fps` (down from `~221 Mbps` raw `rgb8`).

### 2.2 MQTT Contract v1 Topics (`amr_ix1/<robot_id>/`, default `ix1`)
* **Active in Phase 1 & 2:** `status` (QoS 1 retain), `telemetry/pose` (10 Hz), `telemetry/joints` (10 Hz), `telemetry/sensors` (5 Hz), `mission/status` (QoS 1 retain), `mission/waypoints` (QoS 1 retain), `mission/path` (on change).
* **Reserved & Ready for Phase 3:**
  * `amr_ix1/ix1/events/alerts` (QoS 1) — `bridge_user` already has ACL `readwrite` on `amr_ix1/#`; `dashboard_user` has `read` on `amr_ix1/#`.
  * `amr_ix1/ix1/cmd/#` (QoS 1) — `dashboard_user` already has ACL `write` on `amr_ix1/+/cmd/#`; `bridge_user` has `read` on `amr_ix1/+/cmd/#`.

---

## 3. Exact Commands to Run and Test
### Start Containerized Infrastructure (One Command)
```bash
# Ensure host mosquitto is stopped so Docker can bind :1883 and :9001
sudo systemctl stop mosquitto

cd ~/ROS2_Master_Journey/AMR_inspection/dashboard
docker compose up -d

```

### Start Full ROS 2 Replay & Video Stream (No Gazebo Required)

```bash
source ~/ROS2_Master_Journey/AMR_inspection/install/setup.bash
ros2 launch amr_dashboard_bridge replay.launch.py bag_path:=/path/to/mission_bag_0 loop:=true

```

### Verify End-to-End Behavior

1. Open `http://localhost:1880/dashboard/page1` — confirm `ONLINE` badge, live CH4/battery gauges, 3D Digital Twin with factory map floor, and live RGB/Thermal camera toggle.
2. Open the **Map** page — confirm 2D floorplan with waypoints and live robot trajectory trail.
3. Stop `replay.launch.py` (`Ctrl + C`) — confirm dashboard cards grey out after **2.0 seconds** (stale-data watchdog) and recover immediately on restart.
4. Open `http://localhost:1880` — confirm `adminAuth` login prompt blocks unauthenticated flow edits.

---

## 4. Known Issues and What Was Not Done

* **Phase 3 Scope (Not Implemented Yet):**
* `amr_ix1/ix1/events/alerts` publishing and populating the **Alerts** dashboard page.
* Bidirectional dashboard-to-robot control commands on `amr_ix1/ix1/cmd/#` (e.g., mission start/pause/abort, emergency stop, camera mast pitch).


* **Phase 4 Scope (Deferred):**
* Replacing procedural Three.js primitive robot geometry with final `.STL` CAD meshes from `amr_ix1_description/meshes/visual/`.


* **Docker Bind-Mount Note:** `flows.json` is stored inside the `dashboard_nodered_data` Docker volume (`/data/flows.json`) rather than bind-mounted directly as a single file (which caused `EBUSY` on atomic `rename`). After editing flows in the UI, sync back to git via:
```bash
docker cp amr_ix1_nodered:/data/flows.json ~/ROS2_Master_Journey/AMR_inspection/dashboard/node-red/flows.json

```



---

## 5. Decisions Made and Why

* **Containerizing Mosquitto + Node-RED (`docker-compose.yml`):** Guarantees identical broker/UI behavior across the development laptop and the target Raspberry Pi 5 without host dependency drift.
* **Single-Quoted Bcrypt Hash in `.env`:** Prevents Docker Compose from interpolating `$2b$08$...` segments as empty shell variables.
* **Named Docker Volume for `/data` + `httpStatic: '/data/'`:** Eliminates Linux single-file bind-mount `EBUSY` rename errors during Node-RED `Deploy` while serving `Main_AMR_IX1_map.png` over HTTP `:1880`.
* **TF Buffer Reset + `/tf_static` Restoration on Bag Loop:** Prevents `TF_OLD_DATA` frame drops and pose freezes when `ros2 bag play --loop` jumps simulation time backward.

---

## 6. What Phase 3 Must Know or Change

* **Mosquitto ACLs Are Already Pre-Configured for Phase 3:** No broker ACL changes are needed to publish `amr_ix1/ix1/events/alerts` from `amr_dashboard_bridge` or publish `amr_ix1/ix1/cmd/#` from Node-RED.
* **Alerts Page Ready:** Use the existing empty **Alerts** page in `dashboard/node-red/flows.json` to display active/acknowledged threshold warnings (e.g., `ch4_ppm` leak threshold, low `battery_pct`, Nav2 failure) with timestamps and severity badges.
* **Safety on `cmd/#`:** Ensure any teleop or mission control commands added in Phase 3 respect Nav2/E-stop priority and validate JSON schema (`"v": 1`, `"ts"`) before forwarding to ROS 2 topics/actions.
