# AMR-IX1 - Phase 6 Part 2 Report: Fault Handling

- **Branch:** `phase-6-autonomy`
- **Stop-point tag:** `phase-6b-done`
- **Status:** Part 2 complete (live Gazebo fault-injection scenarios queued for Part 3).

## Summary of Part 2 Items

| Item | Commit | Status | Notes |
| :--- | :--- | :--- | :--- |
| **2.1 Navigation retries & skip alert** | `26bd769` | Done | `nav_max_retries` (2), `nav_recovery_spin_sec` (2.5 s), `nav_recovery_spin_wz` (0.4 rad/s), `publish_mission_alert()`, `recover_nav()`, CSV log, skip on exhaustion. |
| **2.2 Localization lost recovery** | `ad5b5b4` | Done | `/amcl_pose` covariance & jump checks (`amcl_xy_cov_on=0.50`, `amcl_xy_cov_off=0.25`, `amcl_yaw_cov_on=0.35`, `amcl_yaw_cov_off=0.15`, `amcl_debounce_sec=2.0`, `amcl_jump_dist_m=1.5`), spin to re-localize, dock fallback. |
| **2.3 AI server down / gauge unreadable** | verified | Done | ROS-clock `ai_ack_timeout_sec` (10.0 s), `gauge_ack_retries` (1), and `gauge_max_nudges` (2) active inside the round loop. |
| **2.4 MQTT/WiFi loss buffering & stale drop** | `78066bc` | Done | Bounded `deque(maxlen=200)` offline buffer + QoS 1 flush in `telemetry_node.py`; `cmd_max_age_sec=15.0` stale drop (exempting `cmd/estop`) in `command_node.py`. |
| **2.5 Arm fault retry & logging** | `6d46d0d` | Done | `set_arm_stowed(retries=1)` with E-stop guard, `ARM FAULT` error log in `_safe_stow`, and `ensure_stowed_before_navigate` interlock. |
| **2.6 Mission-node watchdog** | `c926322` | Done | 2 Hz `/mission/heartbeat` in `inspection_mission.py` (`auto_start=False`) + `mission_watchdog_timeout_sec=3.0` latch in `estop_gate_node.py`. |

## Verification Output (Step 2.6 Watchdog Smoke Test)

```text
[INFO] [1798034655.228428978] [amr_estop_gate]: EstopGateNode ready (/cmd_vel -> /cmd_vel_safe, latched=False)
data: false
publisher: beginning loop
publishing #1: std_msgs.msg.Bool(data=True)
[ERROR] [1798034659.310621213] [amr_estop_gate]: MISSION WATCHDOG TRIPPED! No heartbeat for 1.5s. Velocity zeroed. Explicit reset required.
data: true
```

---
