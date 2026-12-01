# Phase 3 Handoff Report: AMR-IX1 Autonomous Inspection Dashboard & Control System

## 1. Executive Summary

Phase 3 of the **AMR-IX1 Autonomous Mobile Robot (AMR) Inspection System** has been completed, integrated, and verified end-to-end. The system now provides a closed-loop supervisory control, telemetry, and safety architecture bridging **ROS 2 Humble** (Gazebo Ignition Fortress + Nav2 + AMCL) with **FlowFuse Dashboard 2.0 (Node-RED)** over an authenticated, ACL-restricted **Eclipse Mosquitto MQTT** broker.

All five core Phase 3 deliverables—including the multi-rule Alert Engine with hysteresis/debounce, interactive Dashboard alert management, full Mission Lifecycle Daemon (`Start`, `Pause`, `Resume`, `Cancel`, `Goto`, two-stage reverse `Dock`, and `Click-to-Goal` with heading), latching simulation E-STOP gate with hardware E-STOP specification, and Mosquitto ACL enforcement—are operational and synchronized in the workspace.

---

## 2. Architecture & Component Overview

```text
+-----------------------------------------------------------------------------------+
|                        FlowFuse Dashboard 2.0 (Node-RED)                          |
|  - Live Telemetry & MJPEG Video Streams   - Mission Controls (Start/Pause/Dock)   |
|  - Interactive Map (Click-to-Goal + Yaw)  - Alert Center & Acknowledge (QoS 1)    |
|  - Latching E-STOP & Reset Controls                                               |
+-----------------------------------------+-----------------------------------------+
                                          | MQTT (TCP 1883 / WS 9001, ACL Enforced)
                                          v
+-----------------------------------------------------------------------------------+
|                    Eclipse Mosquitto Broker (amr_ix1_mosquitto)                   |
|  - Namespace: amr_ix1/ix1/... (Contract v1)                                       |
|  - ACL Policy: Only `dashboard_user` may publish to `cmd/#`                       |
+-----------------------------------------+-----------------------------------------+
                                          |
                                          v
+-----------------------------------------------------------------------------------+
|                       ROS 2 Bridge & Safety Layer (amr_dashboard_bridge)          |
|  - telemetry_node.py  : ROS 2 <-> MQTT bridge, LWT status, QoS 1 command relay    |
|  - command_node.py    : Validates & routes mission commands + Click-to-Goal Nav2  |
|  - estop_gate_node.py : Latching /cmd_vel -> /cmd_vel_safe gate (20 Hz zero-hold) |
|  - alert_node.py      : Rule engine (CH4, Battery, Thermal, AMCL, Comms) + Ack    |
|  - gas_sim_node.py    : Spatial CH4 concentration plume simulator                 |
+-----------------------------------------+-----------------------------------------+
                                          |
                                          v
+-----------------------------------------------------------------------------------+
|                 Autonomous Mission & Navigation Stack (amr_ix1_mission)           |
|  - inspection_mission.py : Continuous Always-On Daemon + Scheduled Patrol         |
|  - Nav2 + AMCL           : Path planning, obstacle avoidance, localization        |
|  - 2-Stage Reverse Dock  : Pre-dock open-space alignment + straight reverse slide |
+-----------------------------------------------------------------------------------+

```

---

## 3. Deliverables & Implementation Details

### 3.1 Alert Engine (`amr_dashboard_bridge/alert_node.py`)

* **Implemented Rules & Thresholds:**
* **Methane ($\text{CH}_4$) Concentration:** Tiered `warning` ($\ge 45\text{ ppm}$ on, $\le 38\text{ ppm}$ off) and `critical` ($\ge 80\text{ ppm}$ on, $\le 70\text{ ppm}$ off) with configurable debounce timers to prevent threshold chatter.
* **Low Battery:** `warning` ($\le 25\%$) and `critical` ($\le 15\%$) with hysteresis recovery ($\ge 30\%$).
* **Station Thermal Hot-Spot:** Evaluates maximum surface temperature ($T_{^\circ\text{C}} = \text{pixel} \times 3.0 - 273.15$) from `/thermal/image` upon arrival at each inspection station (`inspecting` state), saving timestamped thermal evidence images (`evidence_image_path`) to disk when thresholds are exceeded.
* **Localization Uncertainty:** Monitors AMCL pose covariance (`xy_cov` and `yaw_cov`) to detect localization degradation (`localization_lost`).
* **Bridge / Comms Loss:** Tracks MQTT bridge connectivity state and republishes unacknowledged active alerts upon reconnection.


* **Payload Schema (Contract v1):** Publishes JSON payloads on `/events/alerts` $\rightarrow$ `amr_ix1/ix1/events/alerts` (**QoS 1**) containing `id`, `type`, `severity`, `active`, `ts`, `pose`, `station`, `value`, `threshold`, `unit`, `evidence_image_path`, `ack`, and `ack_ts`.

### 3.2 Dashboard UI & Alert Center (`dashboard/node-red/flows.json`)

* **Severity-Coded Alert List & Banner:** Displays active and historical alerts color-coded by severity (`critical`, `warning`, `cleared`), paired with a persistent top warning banner and browser audio alert notification.
* **Alert Acknowledgment:** Dedicated **Acknowledge** action publishes `{"id": "<alert_id>"}` (or `"all"`) to `amr_ix1/ix1/cmd/alerts/ack` (**QoS 1**), updating `ack: true` in `alert_node` and synchronizing state across dashboard sessions via `sessionStorage`.
* **Interactive Map Page:** Supports **Click-to-Goal** with click-and-drag heading vector (`yaw`) selection, single-dispatch message gating (`passthru` disabled to prevent duplicate triggers), live robot pose/trail rendering, and station markers.

### 3.3 Command Channel & Continuous Mission Daemon (`command_node.py` & `inspection_mission.py`)

* **Command Validation & Routing (`command_node.py`):** Subscribes to `/dashboard/cmd_raw` (`amr_ix1/ix1/cmd/#`) and routes validated mission directives (`start`, `pause`, `resume`, `cancel`, `goto:<station>`, `dock`) to `/mission/cmd` while enforcing busy-state interlocks against conflicting `Click-to-Goal` dispatches.
* **Always-On Mission Daemon (`inspection_mission.py`):**
* Refactored from a single-run batch script into a persistent **State Machine Daemon** (`daemon_mode:=true`, `auto_start:=false` by default) supporting `idle`, `navigating`, `inspecting`, `paused`, `docking`, and `docked` states.
* Supports optional periodic autonomous patrols via `patrol_interval_sec` and automatic return-to-dock upon patrol completion (`auto_dock_on_complete:=true`).


* **Two-Stage Reverse Docking:**
1. **Stage 1 (Pre-Dock Staging):** Navigates to an open staging point $0.85\text{ m}$ (`dock_approach_dist`) in front of the charging bay along `dock_yaw` and aligns heading in unobstructed space.
2. **Stage 2 (Straight Reverse Slide):** Reverses linearly (`-0.12 m/s`) through `/cmd_vel` (protected by `estop_gate_node`) into `(dock_x, dock_y)` without in-place rotation inside tight dock clearances.



### 3.4 Emergency Stop & Hardware Safety Specification (`estop_gate_node.py` & `docs/SAFETY_ESTOP.md`)

* **Simulation Latching Gate:** `estop_gate_node.py` intercepts `/cmd_vel` and outputs `/cmd_vel_safe`. Upon receiving `{"action": "trigger"}` on `cmd/estop`, it latches immediately (`latched = True`) and publishes zero `Twist` (`0.0 m/s`) at $20\text{ Hz}$ while blocking all motion commands until an explicit `{"action": "reset"}` is received.
* **Physical Robot Hardware Mandate (Documented in `docs/SAFETY_ESTOP.md`):**
* WiFi, MQTT, and Node-RED commands **must never** serve as the primary safety E-STOP on the physical AMR-IX1 hardware.
* Physical deployment requires a **hardwired latching mushroom E-STOP switch** cutting motor driver power/enable lines directly, backed by an **ESP32 hardware watchdog timer (WDT)** that zeroes motor PWM outputs within $<100\text{ ms}$ upon loss of Raspberry Pi 5 / micro-ROS heartbeat or local fault trigger.



### 3.5 MQTT Broker Security & ACLs (`dashboard/mosquitto/`)

* Enforced username/password authentication and Mosquitto ACL rules restricting write access on `amr_ix1/ix1/cmd/#` exclusively to `dashboard_user`, preventing unauthorized telemetry clients or external subscribers from injecting motion or mission commands.

---

## 4. Verification & Acceptance Test Results

| Test Case | Verification Method | Result |
| --- | --- | --- |
| **MQTT Broker & Dashboard Link** | Verified Docker network (`dashboard_default`) alias resolution and Node-RED `ONLINE` status badge. | **PASS** |
| **Command Channel & Mission Lifecycle** | Tested `Start`, `Pause`, `Resume`, `Cancel`, `Go To Station`, and `Dock` from Dashboard UI; verified state transitions on `/mission/status`. | **PASS** |
| **Two-Stage Reverse Docking** | Executed `Dock` command from remote waypoint; robot aligned at pre-dock staging point and reversed cleanly into dock bay (`pose: x=-0.008, y=0.088, yaw=0.004 rad`). | **PASS** |
| **Click-to-Goal with Heading** | Armed map click tool, dragged target heading vector, and verified single goal dispatch and Nav2 execution. | **PASS** |
| **Latching E-STOP & Reset** | Triggered `E-STOP` during active navigation; verified immediate `0.0 m/s` lock on `/cmd_vel_safe`, motion rejection while latched, and single-click `Reset`. | **PASS** |
| **Alert Engine & Hysteresis** | Simulated $\text{CH}_4$ threshold crossings (`warning` $\rightarrow$ `critical` $\rightarrow$ recovery); verified single edge-triggered alerts, audio/banner alert, and `Acknowledge` persistence. | **PASS** |
| **Mosquitto ACL Enforcement** | Attempted unauthorized publish to `cmd/mission` with non-dashboard credentials; verified broker rejection. | **PASS** |

---

## 5. Key Artifacts & Modified Files

* `src/amr_ix1_mission/amr_ix1_mission/inspection_mission.py` — Continuous mission daemon, scheduled patrol timer, pause/resume/cancel/goto handlers, and two-stage reverse docking.
* `src/amr_dashboard_bridge/amr_dashboard_bridge/command_node.py` — MQTT command validator, mission router, and busy-interlocked Click-to-Goal handler.
* `src/amr_dashboard_bridge/amr_dashboard_bridge/estop_gate_node.py` — Latching `/cmd_vel` $\rightarrow$ `/cmd_vel_safe` safety gate with clean `rclpy` shutdown handling.
* `src/amr_dashboard_bridge/amr_dashboard_bridge/alert_node.py` — Multi-sensor alert engine with hysteresis, debounce, thermal evidence capture, and QoS 1 acknowledgment.
* `dashboard/node-red/flows.json` — Synchronized FlowFuse Dashboard 2.0 flow configuration.
* `docs/SAFETY_ESTOP.md` — Simulation vs. physical hardware (ESP32 WDT + physical kill switch) safety specification.

---

## 6. Readiness for Phase 4 (Physical Robot Deployment)

To transition this validated stack onto the physical **AMR-IX1** platform (Raspberry Pi 5 + ESP32 + RPLIDAR C1):

1. **Map & Waypoint Calibration:** Record the physical facility map via SLAM (`slam_toolbox`), capture physical inspection stations using `waypoint_recorder.py`, and set physical charging bay coordinates via `dock_x`, `dock_y`, and `dock_yaw` parameters.
2. **Sensor & Actuator Bringup:** Launch hardware drivers (`use_sim_time:=false`) publishing `/scan`, `/odom`, `/camera/image`, and `/battery_state`, subscribing to `/cmd_vel_safe`.
3. **Hardware Safety Integration:** Wire the physical mushroom E-STOP switch and configure the ESP32 micro-ROS watchdog timeout ($<100\text{ ms}$) prior to powered wheel testing.