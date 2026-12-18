# AMR-IX1 Phase 0 Close-Out Handoff Report

**Date:** 2026-12-17  
**Branch:** `phase-0-closeout` -> `main`  
**Tag:** `phase-0-done`  
**Scope:** Verification, interface freeze, repo hygiene, Pi hardware sizing, and pre-hardware handoff before the 24 Jan 2027 deadline.

---

## 1. Summary of Changes & Commits

| Step | Commit / File | Change |
| :--- | :--- | :--- |
| Repo Hygiene | `.gitignore`, `amr_ix1_slam` | Updated `.gitignore`, created `phase-0-closeout`, verified clean clone build (fixed empty `maps` dir in `amr_ix1_slam`). |
| Step 3a | `2080acf` (`src/amr_ix1_gazebo/config/controllers.yaml`) | Tuned `wheel_separation_multiplier` to `1.2372`. |
| Step 3b | `66a50ce` (`src/amr_ix1_mission/amr_ix1_mission/inspection_mission.py`) | Added explicit `dock_nav_timed_out` flag so Stage 1 docking timeout aborts cleanly to `idle` instead of falling through to Stage 2 reverse docking. |
| Step 5a | `src/amr_dashboard_bridge/amr_dashboard_bridge/telemetry_node.py` | Removed duplicate top-level arm fields (`shoulder`, `elbow`, `wrist`, `cam_box_angle`) and legacy `cam_stand.pitch` from `telemetry/joints`. |
| Step 5b | `docs/mqtt_contract.md` | Synced section `4.3 amr_ix1/ix1/telemetry/joints` with the cleaned JSON schema. |

---

## 2. Verification Results (Real Outputs & Numbers)

### Step 3b — Full Hands-Off Simulated Mission (10/10 Stations Passed)
All 10 stations executed end-to-end (`PATROL` -> `ARRIVED` -> `AIM` with `dwell=2.00 s` -> `CAPTURE` RGB+thermal -> `PATROL`):

| Station | Position Error (m) | Yaw Error (deg) | Arm Max Error (deg) |
| :--- | :---: | :---: | :---: |
| `electric_1` | 0.119 | 0.38 | 1.03 |
| `electric_2` | 0.028 | 1.24 | 1.03 |
| `pump_1` | 0.190 | 0.77 | 1.09 |
| `pump_2` | 0.115 | 0.06 | 1.09 |
| `tank_1` | 0.093 | 1.81 | 1.14 |
| `tank_2` | 0.100 | 0.72 | 1.04 |
| `store_1` | 0.017 | 0.10 | 1.12 |
| `valve_1` | 0.117 | 1.07 | 1.00 |
| `valve_2` | 0.034 | 0.50 | 1.01 |
| `work_station_point` | 0.090 | 2.68 | 1.01 |

- **Hard Stow Interlock:** Passed (arm stowed to `0.0 rad` before docking).
- **Docking Finding & Fix:** In the first full run, Stage 1 Docking (`0.85, 0.00, 0.0 deg`) hit the 300 s wall-clock `nav_timeout_sec` (due to Gazebo RTF ~40–60%) and fell through to Stage 2 reverse docking with an unaligned heading. Patched in commit `66a50ce` (`dock_nav_timed_out`).

### Step 3c — LiDAR Filter & Local Costmap
- `/lidar_filtered` publish rate: **~3.8–4.2 Hz**.
- `LOCAL_COSTMAP size=100x100 res=0.050m | lethal_cells_within_0.65m=66` (visually confirmed in Gazebo: robot was parked directly next to a vertical pillar on its left).
- `src/amr_ix1_navigation/config/laser_filter.yaml`: `box_frame: base_link`, `x: [-0.31, 0.46]`, `y: [-0.25, 0.25]`, `z: [-0.20, 0.80]`, `invert: false`.
- `src/amr_ix1_navigation/config/nav2_params.yaml`: `local_costmap` (line 121), `global_costmap` (line 152), and `amcl` (line 239) all subscribe to `/lidar_filtered`.

### Step 3d & 5a — MQTT Telemetry & Cleaned Schema
- Confirmed live arm angle transitions on `amr_ix1/ix1/telemetry/joints` and `arm_state: "stowed"` on `amr_ix1/ix1/mission/status`.
- Verified cleaned `amr_ix1/ix1/telemetry/joints` output after Step 5a:
```json
{"v": 1, "ts": 1797485354.902, "arm": {"shoulder": 0.0, "elbow": -0.0, "wrist": -0.0, "cam_box_angle": 0.0}, "wheels": {"F_R_W_joint": {"pos": -0.0, "vel": -0.0}, "B_R_W_joint": {"pos": -0.0, "vel": -0.0}, "F_L_W_joint": {"pos": 0.0, "vel": 0.0}, "B_L_W_joint": {"pos": 0.0, "vel": 0.0}}}

```

### Step 3e — 3D Digital Twin & Dashboard

* Status bar confirmed: `3D Twin (13/13 STL) | S:-0.25 E:0.65 W:1.05 C:-0.08 | rx:47 st:10 pts:2`, link `ONLINE`.
* Page reload recovery verified.

### Step 3f — E-Stop Latch / Unlatch / Dock

* `/estop/state` transitions: `false` -> `true` -> `false`.
* Mission logs:
* `E-STOP LATCHED: arm trajectory frozen in place.`
* `E-STOP UNLATCHED: mission commands re-enabled.`
* `Hard interlock check: stowing 4-DOF arm before docking`
* `Stage 1 Docking` (`0.85, 0.00, 0.0 deg`) -> `Stage 2 Docking` (`0.00, 0.00`) -> `Reverse dock completed (timeout/settled).`



---

## 3. Hardware Sizing (Step 4 — Pi-Bound Nodes Measured on Laptop)

Gazebo, RViz, and Docker/Node-RED were excluded from the measurement:

| Node | CPU % (x86_64) | RAM (MB) |
| --- | --- | --- |
| `nav2_container` | 92.1 | 234.4 |
| `inspection_mission` | 72.3 + 0.0 | 151.3 + 24.7 |
| `alert_node` | 55.7 | 129.5 |
| `telemetry_node` | 61.9 | 75.5 |
| `web_video_server` | 9.1 + 0.0 | 73.4 + 10.6 |
| `command_node` | 9.2 | 72.2 |
| `estop_gate_node` | 4.7 | 65.7 |
| `twist_stamper` | 1.9 | 65.0 |
| `scan_to_scan_filter_chain` | 11.5 | 36.8 |
| `robot_state_publisher` | 6.0 | 32.9 |
| **TOTAL** | **324.4%** | **971.9 MB** |

* **Decision & OS Caveat:**
* **Recommended:** **Raspberry Pi 5 (8 GB + Active Cooler)** running **Ubuntu Server 24.04 LTS (64-bit, headless)** with **ROS 2 Humble inside Docker (`ubuntu:22.04`)**, because Ubuntu 22.04 LTS is **not** officially supported bare-metal on Pi 5.
* **Alternative (bare-metal Humble):** **Raspberry Pi 4 (4/8 GB)** on Ubuntu 22.04.5 LTS, requiring reduced loop/timer rates for the heaviest Python nodes (`inspection_mission`, `telemetry_node`, `alert_node`).


* **Off-Pi:** AI GPU server and Docker stack (`Mosquitto` + `Node-RED`).

---

## 4. Known Issues & Future Improvements (For Next Phase)

1. **Dynamic LiDAR Filtering Toggle:** Currently `nav2_params.yaml` always uses `/lidar_filtered`. For real hardware docking, disable the box filter when the arm is `stowed (0.0 rad)` so the robot retains full 360-degree LiDAR visibility while reversing into the dock.
2. **CPU Optimization:** Profile timer/loop rates in `inspection_mission`, `telemetry_node`, and `alert_node` before real-robot deployment.
3. **Hardware E-Stop Mandate:** Software/MQTT E-stop is **not** safety-rated; real hardware must use a physical NC latching mushroom switch and ESP32 watchdog timer (`< 150–250 ms`).
4. **Sim-Time Timeout:** `inspection_mission.py` uses `time.monotonic()` (wall-clock) for `nav_timeout_sec`; consider ROS clock (`get_clock().now()`) or running Gazebo headless during automated sim tests.

---

## 5. Addendum — Reviewer Close-Out Items (`phase-0-docs`)

### 5.1 Added Frozen Deliverables
- **`docs/interfaces.md` (v1):** Consolidates the AI Services HTTP API (Section 4 proposal), the low-level serial protocol skeleton (Section 3.1, marked *to be filled by the hardware teammate*), and the live MQTT Contract v1 (cleaned `telemetry/joints` without duplicates or `cam_stand.pitch`).
- **`docs/naming.md` (v1):** Documents URDF vs. MQTT joint mappings (`cam_stand_joint` -> `arm.wrist`, `cam_box_joint` -> `arm.cam_box_angle`, wheel keys `F_R_W_joint` / `F_L_W_joint` / `B_R_W_joint` / `B_L_W_joint`), TF frames, ROS 2 / MQTT topics, and planned real-hardware device paths.

### 5.2 Step 3a — Odometry Verification (`wheel_radius: 0.09725`, `wheel_separation_multiplier: 1.2372`)
Simulation-only calibration values (the physical robot will be calibrated independently in Phase 7):
```text
TEST 1 (1m straight): odom=1.0350 m | gazebo=1.0350 m | err=+0.00 cm (+0.00%)
TEST 2 (360 deg spin): odom=360.28 deg | gazebo=355.04 deg | err=+5.23 deg | center_drift=2.36 cm

```

### 5.3 Step 3c — Open-Space Costmap Re-Verification (Arm Raised in `PATROL`)

Re-ran the local costmap check with the robot parked in open space (> 1 m from any wall/pillar) and the 4-DOF arm raised to `PATROL_ARM_POSE` (`[-0.25, 0.654, 1.047, -0.08]`):

```text
OPEN_SPACE_COSTMAP size=100x100 res=0.050m | lethal_cells_within_0.65m=0

```

**Result:** **PASS** — no phantom obstacles from the raised arm.

### 5.4 Static LiDAR Filter Box vs. Chassis Dimensions

From `src/amr_ix1_description/urdf/amr_ix1_dimensions.xacro` (`base_box_x = 0.7135 m`, `base_box_cx = 0.07445 m`, `base_box_y = 0.5893 m`):

* **Chassis front / rear:** `+0.4312 m` / `-0.2823 m`
* **Filter box (`laser_filter.yaml`):** `x: [-0.31, 0.46]`, `y: [-0.25, 0.25]`, `z: [-0.20, 0.80]`, `box_frame: base_link`, `invert: false`
* **Clearance note:** The box matches the Nav2 footprint (`[-0.31, 0.46]`) rather than the bare chassis, extending **~2.9 cm** ahead of the chassis front and **~2.8 cm** behind the rear. It is currently static and active even when the arm is stowed.

### 5.5 Deferred Items

* **Docking timeout root cause & ROS clock:** Deferred to Phase 6 (together with switching `nav_timeout_sec` from wall-clock `time.monotonic()` to ROS time).
* **Physical robot calibration (`wheel_separation_multiplier` & `udev` symlinks):** Deferred to Phase 7.