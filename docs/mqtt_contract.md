# AMR-IX1 MQTT Contract v1

## 1. Overview & Architecture
The AMR-IX1 telemetry bridge (`amr_dashboard_bridge`) decouples the ROS 2 robot stack from the web dashboard (Node-RED + FlowFuse Dashboard 2.0 + Three.js Digital Twin) via an authenticated Mosquitto MQTT broker.

* **Hardware-Agnostic Design:** The bridge subscribes strictly to standard ROS 2 topics (`/tf`, `/diff_drive_controller/odom`, `/joint_states`, `/gas/ch4`, `/battery_state`, `/plan`, `/mission/status`, `/mission/waypoints`). Simulated sensor nodes (`gas_sim_node`, `battery_sim_node`) can be disabled via `use_sim_sensors:=false` when real ESP32 / Raspberry Pi 5 hardware publishes those same ROS topics.
* **Broker Endpoints:**
  * MQTT TCP: `localhost:1883`
  * MQTT over WebSockets: `localhost:9001`
* **Base Topic:** `amr_ix1/<robot_id>/` (default `robot_id = ix1`)
* **Envelope Standard:** Every message is a UTF-8 JSON object containing `"v": 1` (contract version) and `"ts"` (Unix epoch timestamp in seconds, float).

---

## 2. Authentication & ACL Policy
Anonymous connections are disabled (`allow_anonymous false`). Credentials are stored in `/etc/mosquitto/passwd` and access rules in `/etc/mosquitto/acl`:

| Username | Role | Permitted Topics |
| :--- | :--- | :--- |
| `bridge_user` | ROS 2 Telemetry Bridge | **Write:** `amr_ix1/+/telemetry/#`, `amr_ix1/+/mission/#`, `amr_ix1/+/events/#`, `amr_ix1/+/status`<br>**Read:** `amr_ix1/+/cmd/#` |
| `dashboard_user` | Node-RED / Web UI | **Read:** `amr_ix1/#`<br>**Write:** `amr_ix1/+/cmd/#` |

---

## 3. Topic Specification

| Subtopic (under `amr_ix1/<robot_id>/`) | QoS | Retain | Rate / Trigger | ROS 2 Source Topic(s) |
| :--- | :---: | :---: | :--- | :--- |
| `status` | 1 | Yes | On connect / LWT | Bridge lifecycle (LWT offline) |
| `telemetry/pose` | 0 | No | 10 Hz | `/tf` (`map -> base_footprint`), fallback `/diff_drive_controller/odom` |
| `telemetry/joints` | 0 | No | 10 Hz | `/joint_states` |
| `telemetry/sensors` | 0 | No | 2 Hz | `/gas/ch4` (`Float32`), `/battery_state` (`BatteryState`) |
| `mission/status` | 1 | Yes | On change | `/mission/status` (`String` JSON) or pose/plan fallback |
| `mission/waypoints` | 1 | Yes | On start / update | `/mission/waypoints` (`String` JSON) or `amr_ix1_mission` YAML |
| `mission/path` | 0 | No | On change | `/plan` (`nav_msgs/Path`, downsampled <= 120 pts) |
| `events/alerts` | 1 | No | On event | *(Reserved for Phase 3)* |
| `cmd/#` | 1 | No | On command | *(Reserved for Phase 3)* |

---

## 4. JSON Payload Schemas & Examples

### 4.1 `amr_ix1/ix1/status` (QoS 1, Retained)
Published as `"online"` upon bridge connection; broker automatically publishes `"offline"` via Last Will and Testament (LWT) on unexpected disconnect.
```json
{
  "v": 1,
  "ts": 1795749193.865,
  "state": "online"
}

```

### 4.2 `amr_ix1/ix1/telemetry/pose` (QoS 0, 10 Hz)

Uses TF `map -> base_footprint` (`"source": "tf"`, `"frame": "map"`). Falls back to `/diff_drive_controller/odom` (`"source": "odom"`, `"frame": "odom"`) when TF is unavailable.

```json
{
  "v": 1,
  "ts": 1795742105.224,
  "frame": "map",
  "x": 19.243,
  "y": -10.792,
  "yaw": -0.709,
  "vx": 0.3,
  "wz": 0.111,
  "source": "tf"
}

```

### 4.3 `amr_ix1/ix1/telemetry/joints` (QoS 0, 10 Hz)

Maps `cam_stand_joint` pitch (radians) and the 4 skid-steer wheel positions (rad) and velocities (rad/s).

```json
{
  "v": 1,
  "ts": 1795742105.224,
  "cam_stand": {
    "pitch": 0.0
  },
  "wheels": {
    "F_R_W_joint": { "pos": 178.8278, "vel": 2.178 },
    "F_L_W_joint": { "pos": 182.9212, "vel": 1.6929 },
    "B_R_W_joint": { "pos": 178.8278, "vel": 2.178 },
    "B_L_W_joint": { "pos": 182.9212, "vel": 1.6929 }
  }
}

```

### 4.4 `amr_ix1/ix1/telemetry/sensors` (QoS 0, 2 Hz)

Aggregates `/gas/ch4` (ppm) and `/battery_state` (voltage in V, percentage `0.0–100.0`).

```json
{
  "v": 1,
  "ts": 1795742105.224,
  "ch4_ppm": 17.6,
  "battery_pct": 97.8,
  "battery_v": 41.8
}

```

### 4.5 `amr_ix1/ix1/mission/status` (QoS 1, Retained)

`state` is one of `"idle"`, `"navigating"`, `"inspecting"`, `"completed"`, or `"failed"`.

```json
{
  "v": 1,
  "ts": 1795743031.102,
  "state": "navigating",
  "station": "store_1",
  "index": 5,
  "total": 8,
  "progress": 62.5
}

```

### 4.6 `amr_ix1/ix1/mission/waypoints` (QoS 1, Retained)

Ordered list of inspection stations in the `map` frame.

```json
{
  "v": 1,
  "ts": 1795743030.345,
  "frame": "map",
  "total": 8,
  "stations": [
    {
      "index": 0,
      "name": "electric_1",
      "x": 22.97,
      "y": -11.306,
      "yaw": -1.54,
      "camera_pitch": 0.0
    }
  ]
}

```

### 4.7 `amr_ix1/ix1/mission/path` (QoS 0, On Change)

Downsampled Nav2 global path polyline (`points` spaced >= 0.15 m, capped at 120 points).

```json
{
  "v": 1,
  "ts": 1795743032.450,
  "frame": "map",
  "points": [
    { "x": 19.243, "y": -10.792 },
    { "x": 19.410, "y": -10.950 }
  ]
}

```

---

## 5. Verification Commands

```bash
# Subscribe to all contract v1 topics as dashboard_user:
mosquitto_sub -h localhost -u dashboard_user -P ix1_dashboard_password -t "amr_ix1/ix1/#" -v

# Verify anonymous access is blocked:
mosquitto_sub -h localhost -t "amr_ix1/#" -C 1 -W 2

```

