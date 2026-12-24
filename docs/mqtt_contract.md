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
| `bridge_user` | ROS 2 Telemetry Bridge | **Read/Write:** `amr_ix1/#` *(actual `dashboard/mosquitto/acl`)* |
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
| `events/alerts` | 1 | No | On event | `/events/alerts` (CH4, battery, thermal, AI PPE/leak/gauge, comms) |
| `ai/status` | 1 | Yes | On change | `/ai/status` |
| `ai/result` | 1 | No | On event | `/ai/result` |
| `inspection/readings` | 1 | No | On event | `/inspection/readings` |
| `cmd/mission` | 1 | No | On command | `/mission/cmd` (`start`, `pause`, `resume`, `cancel`, `goto:<station>`, `dock`) |
| `cmd/nav/goal` | 1 | No | On command | Nav2 `/navigate_to_pose` |
| `cmd/estop` | 1 | No | On command | `/estop/trigger`, `/estop/reset` (`trigger` / `reset`) |
| `cmd/alerts/ack` | 1 | No | On command | `/alerts/ack` |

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

Maps the 4-DOF arm joints (`shoulder`, `elbow`, `wrist`, `cam_box_angle` in radians) and the 4 skid-steer wheel positions (rad) and velocities (rad/s).

```json
{
  "v": 1,
  "ts": 1795742105.224,
  "arm": {
    "shoulder": 0.0,
    "elbow": 0.0,
    "wrist": 0.0,
    "cam_box_angle": 0.0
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

- `state`: one of `"idle"`, `"navigating"`, `"inspecting"`, `"paused"`, `"docking"`, `"docked"`, `"completed"`, or `"failed"`.
- `phase`: fine-grained mission state machine step (`IDLE`, `NAVIGATE`, `ARRIVED`, `DEPLOY`, `AIM`, `CAPTURE`, `STOW`, `NEXT`, `PAUSED`, `DOCKING`, `DOCKED`, `COMPLETED`, `FAILED`).
- `arm_state`: current 4-DOF arm posture (`"stowed"`, `"moving"`, `"deployed"`, or `"unknown"`).

```json
{
  "v": 1,
  "ts": 1795743031.102,
  "state": "navigating",
  "phase": "NAVIGATE",
  "arm_state": "stowed",
  "station": "store_1",
  "index": 5,
  "total": 10,
  "progress": 50.0
}

```

### 4.6 `amr_ix1/ix1/mission/waypoints` (QoS 1, Retained)

Ordered list of inspection stations in the `map` frame.

```json
{
  "v": 1,
  "ts": 1795743030.345,
  "frame": "map",
  "total": 10,
  "stations": [
    {
      "index": 0,
      "name": "electric_1",
      "x": 22.855,
      "y": -11.275,
      "yaw": -1.547,
      "arm": {
        "shoulder": -0.25,
        "elbow": 0.654,
        "wrist": 1.047
      },
      "cam_box_angle": -0.08,
      "dwell": 2.0,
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

### 4.8 `amr_ix1/ix1/ai/status` (QoS 1, Retained)

AI gateway health and connectivity status.

```json
{
  "v": 1,
  "ts": 1795743035.120,
  "server_reachable": true,
  "server_status": "ok"
}
```

### 4.9 `amr_ix1/ix1/ai/result` (QoS 1, On Event)

Unified AI inference result published by `vision_gateway` for both `patrol` (PPE/leak) and `gauge` jobs, including optional `gauge_id` and `sanity` metadata for registered stations (`pump_1`, `pump_2`).

```json
{
  "v": 1,
  "ts": 1795743036.400,
  "kind": "gauge",
  "station": "pump_1",
  "gauge_id": "PG-PUMP-1",
  "request_id": "g-a1b2c3d4e5f6",
  "ok": true,
  "ai_status": "ok",
  "sanity": {
    "sane": true,
    "reason": "ok",
    "alarm": false,
    "alarm_low": 1.5,
    "alarm_high": 8.5
  }
}
```

### 4.10 `amr_ix1/ix1/inspection/readings` (QoS 1, On Event)

Per-station gauge reading published by `inspection_mission` after AI ack (and any retry / `gauge_bbox` nudge attempts).

```json
{
  "v": 1,
  "ts": 1795743037.100,
  "station": "pump_1",
  "gauge_id": "PG-PUMP-1",
  "value": 5.2,
  "unit": "bar",
  "confidence": 0.94,
  "status": "ok"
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

## Phase 6 Autonomy Additions

* **`cmd/schedule` (QoS 1, not retained):** Routed by `command_node` to `/mission/schedule_cmd` (`std_msgs/String` JSON) to update/reload `mission_schedule.yaml` with schema validation and atomic persistence.
* **`mission/status` additions:** Added `next_run` (next scheduled round metadata) and `charging` (boolean dock charging flag).
* **`/mission/heartbeat` (`std_msgs/Bool`):** Internal 2 Hz ROS topic from `inspection_mission` to `estop_gate_node` (trips and latches E-stop after `mission_watchdog_timeout_sec`, default `3.0 s`, once armed).
* **Resiliency:** `telemetry_node` buffers offline `/events/alerts` and `/inspection/readings` (`deque(maxlen=200)`) and flushes QoS 1 in order on reconnect. `command_node` drops stale commands older than `cmd_max_age_sec` (default `15.0 s`), exempting `cmd/estop`.
