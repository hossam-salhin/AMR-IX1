# AMR-IX1 Interfaces Specification (v1)

**Status:** Frozen v1 (Phase 0 Close-Out)  
**Robot ID:** `ix1`  
**Stack:** ROS 2 Humble, Ignition Gazebo Fortress, Nav2, SLAM Toolbox, AMCL, Mosquitto, Node-RED / FlowFuse Dashboard 2.0  

---

## 1. AI Services HTTP API (v1 Proposal)

*Source: AI Services Brief — Section 4. Freeze as v1 and change only by adding fields.*

### 1.1 General Rules
- **Base URL:** `http://<host>:8000` (all paths start with `/v1/`, except `/health`).
- **Authentication:** Header `X-API-Key: <key>` on every call except `/health`.
- **Request Format:** `multipart/form-data` containing image file(s) plus a `meta` field holding a JSON string.
- **Response Format:** JSON, echoing `request_id` sent by the robot, and including `model_versions` and `inference_ms`.
- **Timeouts:**
  - Patrol analysis: **3 seconds** max.
  - Gauge reading: **8 seconds** max.
  - On timeout, the robot treats the call as failed and retries or raises a `"cannot read"` alert.
- **Error Format:** Standard HTTP status code with body:
```json
{"error": {"code": "MODEL_NOT_LOADED", "message": "..."}}

```

### 1.2 `GET /health`

No `X-API-Key` required.

```json
{
  "status": "ok",
  "uptime_s": 3600,
  "models": {
    "ppe":   {"loaded": true, "version": "1.0.0"},
    "leak":  {"loaded": true, "version": "0.3.1"},
    "gauge": {"loaded": true, "version": "0.2.0"}
  }
}

```

### 1.3 `POST /v1/analyze/patrol`

Single image frame; runs PPE and leak detection.

**`meta` JSON field example:**

```json
{"request_id": "c1f2...", "robot_id": "ix1", "ts": 1797353144.9, "mission_id": "m-0042", "station": null, "mode": "patrol"}

```

**Response example** (bounding boxes are pixel coordinates `[x1, y1, x2, y2]`):

```json
{
  "v": 1,
  "request_id": "c1f2...",
  "model_versions": {"ppe": "1.0.0", "leak": "0.3.1"},
  "inference_ms": 142,
  "image_size": [640, 480],
  "ppe": {
    "people": [{"bbox": [120, 80, 260, 470], "conf": 0.91, "helmet": true, "vest": false, "compliant": false}],
    "violation": true
  },
  "leak": {
    "detected": false,
    "regions": []
  },
  "evidence": {"saved": true, "path": "evidence/2026-12-20/c1f2.jpg"}
}

```

* **Leak `regions` items:** `{"bbox": [...], "conf": 0.8, "type": "oil"}` where `type` is `oil`, `water`, or `unknown`.
* **Unknown PPE attributes:** Use `null` for `helmet` or `vest` when occluded or too far, and do **not** mark such a person as non-compliant.

### 1.4 `POST /v1/read/gauge`

Accepts 1 to 5 images of the same gauge. The robot sends the gauge scale with every request (no server-side gauge database). Angles are measured clockwise from 12 o'clock.

**`meta` JSON field example:**

```json
{
  "request_id": "a77b...",
  "robot_id": "ix1",
  "ts": 1797353190.2,
  "mission_id": "m-0042",
  "station": "pressure_3",
  "mode": "station",
  "gauge": {
    "gauge_id": "PG-03",
    "type": "analog_dial",
    "min_angle_deg": -135,
    "max_angle_deg": 135,
    "min_value": 0,
    "max_value": 10,
    "unit": "bar"
  }
}

```

**Response example:**

```json
{
  "v": 1,
  "request_id": "a77b...",
  "status": "ok",
  "value": 6.2,
  "unit": "bar",
  "confidence": 0.93,
  "needle_angle_deg": 97.4,
  "gauge_bbox": [410, 210, 790, 590],
  "image_size": [1280, 720],
  "per_image": [{"value": 6.2, "conf": 0.95}, {"value": 6.1, "conf": 0.91}],
  "image_quality": "ok",
  "model_versions": {"gauge": "0.2.0"},
  "inference_ms": 610
}

```

* **`status`:** `ok` | `low_confidence` | `not_found` | `bad_image`
* **`image_quality` (optional):** `ok` | `blurry` | `glare` | `dark`

* **Current camera note (Phase 6 Part 0):** Simulated RGB camera is `640x480` (`compressed_jpeg_quality: 90`); `1280x720+` is configured for the real robot's `v4l2_camera` driver.

---

## 2. Low-Level Serial Protocol (Pi <-> ESP32) — v0 PROPOSAL

> **Status: v0 PROPOSAL** (full spec in `hardware/protocol_v0.md`; not yet confirmed by the hardware teammate).
> **Scope:** Covers only the USB-serial link between the Raspberry Pi 5 and the ESP32. The ESP32 <-> hoverboard motor board protocol is owned by the hardware teammate's firmware.

### 2.1 Link Configuration
* **Pi <-> ESP32:** Port `/dev/esp32` (udev placeholder) | `115200` baud, `8N1`, binary, **little-endian**, max payload `64` B.
* **Framing:** `SOF` (`0xAA 0x55`, 2 B) | `LEN` (1 B) | `TYPE` (1 B) | `SEQ` (1 B) | `PAYLOAD` (`LEN` B) | `CRC16` (2 B, CRC-16/CCITT-FALSE over `[LEN, TYPE, SEQ, PAYLOAD...]`).
* **ESP32 <-> Front / Rear Motor Boards:** *Open question for hardware teammate* (owned by ESP32 firmware).

### 2.2 Commands (Pi -> ESP32)
* `0x01 HELLO_REQ` (`0 B`): version handshake request.
* `0x02 ENABLE_CMD` (`2 B`): `motors_enable` (`0`/`1`), `arm_enable` (`0`/`1`). Motors start **disabled at boot**.
* `0x03 DRIVE_CMD` (`8 B`): `wheel_vel_rad_s[4]` (`int16[4]` in `0.01 rad/s`, order `[F_L, B_L, F_R, B_R]`, `+` = forward).
* `0x04 ARM_CMD` (`16 B`): `pos_rad[4]` (`int16[4]` in `0.001 rad`), `max_speed[4]` (`uint16[4]` in `0.001 rad/s`, `0` = safe default). Order `[shoulder_joint, elbow_joint, cam_stand_joint, cam_box_joint]`.
* `0x05 HEARTBEAT` (`4 B`, both ways at `10 Hz`): `uptime_ms` (`uint32`).

### 2.3 Feedback (ESP32 -> Pi)
* `0x81 HELLO_RESP` (`8 B`): `proto_major` (`0`), `proto_minor` (`1`), `fw_major/minor/patch`, `capabilities` bitmask, `reserved`.
* `0x82 DRIVE_FB` (`24 B`, `20 Hz`): `wheel_pos_rad[4]` (`int32[4]`, `0.001 rad`), `wheel_vel_rad_s[4]` (`int16[4]`, `0.01 rad/s`).
* `0x83 ARM_FB` (`17 B`, `10 Hz`): `pos_rad[4]` (`int16[4]`, `0.001 rad`), `vel_rad_s[4]` (`int16[4]`, `0.001 rad/s`), `flags` (bit0=`ARM_ESTIMATED`, bit1=`ARM_MOVING`).
* `0x84 SENSORS_FB` (`15 B`, `2 Hz`): `gas_raw` (`uint16`), `gas_ppm` (`uint16`, `0.1 ppm`, `0xFFFF` if uncalibrated), `gas_warmup` (`uint8`), `battery_mv` (`uint16`), `battery_ma` (`int16`, `10 mA`, `+` discharge / `-` charge), `temp_board_f_dc`, `temp_board_r_dc`, `temp_esp_dc` (`int16`, `0.1 °C`).
* `0x85 STATUS_FAULTS` (`6 B`, `2 Hz` & on change): `motors_enabled` (`uint8`), `estop_active` (`uint8`), `fault_mask` (`uint32`: `0x0001` WATCHDOG, `0x0002` ESTOP_ACTIVE, `0x0004` FRONT_BOARD_COMM, `0x0008` REAR_BOARD_COMM, `0x0010` UNDERVOLTAGE, `0x0020` OVERTEMP, `0x0040` CRC_ERROR, `0x0080` BAD_STATE).

### 2.4 Motor Mapping & Sign Convention
* Wheel order: `[F_L, B_L, F_R, B_R]`; `+` = forward motion (ESP32 handles any reversed motor polarity).
* Physical board-to-wheel wiring confirmation: *Open question for hardware teammate* (verify on blocks in Phase 7).

### 2.5 Command Watchdog & Safety Rules
* **Timeout:** `250 ms` (`cmd_timeout_ms: 250`). No valid `DRIVE_CMD` or `HEARTBEAT` for `250 ms` -> immediately set motor speeds to `0` and raise `FAULT_WATCHDOG` (`0x0001`).
* **E-stop & reconnect:** Physical E-stop forces speed `0`, disables motors, and sets `FAULT_ESTOP_ACTIVE`. Releasing E-stop or reconnecting never auto-enables motors.
* **Coast vs brake on watchdog:** *Open question for hardware teammate*.

### 2.6 Limits & Open Items for Hardware Teammate
* Max wheel speed, max acceleration, current limits, and braking behavior: *Open question for hardware teammate* (to be calibrated in Phase 7).
* Real hex byte capture examples & ESP32 firmware repo/commit link: *Open question for hardware teammate*.

---

## 3. MQTT Contract v1 (Matches Implemented Code)

* **Broker:** Mosquitto TCP `localhost:1883` / WebSockets `localhost:9001` (`allow_anonymous false`).
* **Credentials:** `bridge_user` (ROS 2 bridge) and `dashboard_user` (Node-RED / CLI).
* **Base topic:** `amr_ix1/<robot_id>/` (default `robot_id = ix1`).
* **Envelope:** UTF-8 JSON with `"v": 1` and `"ts"` (Unix epoch float seconds).

### 3.1 Topic Table

| Subtopic | QoS | Retain | Rate / Trigger | ROS 2 Source / Target |
| --- | --- | --- | --- | --- |
| `status` | 1 | Yes | On connect / LWT | Bridge lifecycle (`"online"` / `"offline"`) |
| `telemetry/pose` | 0 | No | 10 Hz | `/tf` (`map -> base_footprint`), fallback `/diff_drive_controller/odom` |
| `telemetry/joints` | 0 | No | 10 Hz | `/joint_states` |
| `telemetry/sensors` | 0 | No | 2 Hz | `/gas/ch4`, `/battery_state` |
| `mission/status` | 1 | Yes | On change | `/mission/status` |
| `mission/waypoints` | 1 | Yes | On start / update | `/mission/waypoints` |
| `mission/path` | 0 | No | On change | `/plan` (downsampled <= 120 pts) |
| `events/alerts` | 1 | No | On event | `/events/alerts` |
| `ai/status` | 1 | Yes | On change | `/ai/status` |
| `ai/result` | 1 | No | On event | `/ai/result` |
| `inspection/readings` | 1 | No | On event | `/inspection/readings` |
| `cmd/mission` | 1 | No | On command | `/mission/cmd` (`start`, `pause`, `resume`, `cancel`, `goto:<station>`, `dock`) |
| `cmd/schedule` | 1 | No | On command | `/mission/schedule_cmd` (update/reload `mission_schedule.yaml`) |
| `cmd/nav/goal` | 1 | No | On command | Nav2 `/navigate_to_pose` |
| `cmd/estop` | 1 | No | On command | `/estop/trigger`, `/estop/reset` (`trigger` / `reset`) |
| `cmd/alerts/ack` | 1 | No | On command | `/alerts/ack` |

### 3.2 `amr_ix1/ix1/telemetry/joints` (Cleaned Schema)

Duplicate top-level arm fields and legacy `cam_stand.pitch` were removed in Phase 0 Step 5a.

```json
{
  "v": 1,
  "ts": 1797485354.902,
  "arm": {
    "shoulder": 0.0,
    "elbow": 0.0,
    "wrist": 0.0,
    "cam_box_angle": 0.0
  },
  "wheels": {
    "F_R_W_joint": { "pos": 0.0, "vel": 0.0 },
    "B_R_W_joint": { "pos": 0.0, "vel": 0.0 },
    "F_L_W_joint": { "pos": 0.0, "vel": 0.0 },
    "B_L_W_joint": { "pos": 0.0, "vel": 0.0 }
  }
}

```

### 3.3 `amr_ix1/ix1/mission/status`

* **`state`:** `"idle"` | `"navigating"` | `"inspecting"` | `"paused"` | `"docking"` | `"docked"` | `"completed"` | `"failed"`
* **`phase`:** `IDLE` | `NAVIGATE` | `ARRIVED` | `DEPLOY` | `AIM` | `CAPTURE` | `STOW` | `NEXT` | `PAUSED` | `DOCKING` | `DOCKED` | `COMPLETED` | `FAILED`
* **`arm_state`:** `"stowed"` | `"moving"` | `"deployed"` | `"unknown"`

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

### 3.4 `amr_ix1/ix1/telemetry/pose`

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

### 3.5 `amr_ix1/ix1/telemetry/sensors`

```json
{
  "v": 1,
  "ts": 1795742105.224,
  "ch4_ppm": 17.6,
  "battery_pct": 97.8,
  "battery_v": 41.8
}

```

### 3.6 `amr_ix1/ix1/mission/waypoints` (Schema v2)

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
      "arm": { "shoulder": -0.25, "elbow": 0.654, "wrist": 1.047 },
      "cam_box_angle": -0.08,
      "dwell": 2.0,
      "camera_pitch": 0.0
    }
  ]
}

```

### 3.7 `amr_ix1/ix1/ai/status` (QoS 1, Retained)

Published on AI gateway health/status change and republished on MQTT reconnect. The telemetry bridge ensures `"v": 1` and `"ts"` envelope fields.

```json
{
  "v": 1,
  "ts": 1797627271.62,
  "server_reachable": true,
  "server_status": "ok",
  "last_error": "",
  "camera_resolution": [640, 480]
}
```

### 3.8 `amr_ix1/ix1/ai/result` (QoS 1, Not Retained)

Forwards patrol and gauge inference summaries from `/ai/result` as events (not retained so late subscribers do not treat an old inference as fresh).

When `ppe.violation` is `true` or `leak.detected` is `true` with non-empty `regions` and the server response does not set `evidence.saved: true`, `vision_gateway` saves the transmitted JPEG frame to `~/inspection_runs/alert_evidence/patrol_<req_id>.jpg` and attaches `{"saved": true, "path": "...", "source": "vision_gateway"}`.

```json
{
  "v": 1,
  "ts": 1797627274.848,
  "kind": "gauge",
  "station": "test_gauge",
  "request_id": "g-dc2f3dab14c1",
  "ok": true,
  "ai_status": "ok",
  "attempts": 1,
  "frames_sent": 2,
  "camera_resolution": [640, 480],
  "rtt_ms": 3
}
```

### 3.9 Phase 6 Autonomy Additions

* **`mission/status` additions:** includes `next_run` (next scheduled round metadata) and `charging` (boolean dock charging flag).
* **`/mission/heartbeat` (`std_msgs/Bool`):** published at 2 Hz by `inspection_mission`; `estop_gate_node` trips and latches E-stop after `mission_watchdog_timeout_sec` (default `3.0 s`) once armed.
* **`cmd/schedule`:** routed via `command_node` to `/mission/schedule_cmd` with schema validation and atomic persistence to `mission_schedule.yaml`.
* **Resiliency & fault alerts:** `telemetry_node` buffers offline `/events/alerts` and `/inspection/readings` (`deque(maxlen=200)`) and flushes QoS 1 on reconnect; `command_node` drops stale commands older than `cmd_max_age_sec` (default `15.0 s`, exempting `cmd/estop`). Navigation exhaustion emits `nav_goal_failed`; AMCL covariance/jump triggers `localization_lost`.
