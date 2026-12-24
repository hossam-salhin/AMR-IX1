# AMR-IX1 — Phase 6 Part 0 Report: Carry-Over Fixes

- **Branch:** `phase-6-autonomy`
- **Stop-point tag:** `phase-6-0-done`
- **Status:** Part 0 complete (with honest notes on uncaptured fault tests).

## Summary of Part 0 Items

| Item | Status | Evidence / Notes |
| :--- | :--- | :--- |
| **0.1 Git tags** | Done | Prior direct commits on `main` kept untouched; `phase-5-final` tagged; work on `phase-6-autonomy`. |
| **0.2 Compressed camera** | Partial | `alert_node` and `inspection_mission` switched to `/camera/image/compressed` (`57755d9`). |
| **0.3 `vision_gateway` compressed** | Done | Switched to `/camera/image/compressed` with zero-copy JPEG patrol forward (`79f4da2`). CPU dropped from **19.0%** (12 s) to **1.4%** (90 s steady state). |
| **0.4 Camera topic parity** | Done | Documented in `docs/naming.md` (`38a0780`). |
| **0.5(a) A2–A5 evidence** | Done | Confirmed commits `4ff4fc1` (dedup/cooldown: `ai_patrol_trigger_count=2`, `ai_alert_cooldown_sec=15.0`), `e39dc43` (`patrol_{req_id}.jpg`), `8ea3b60` (`flows.json`), `1de6a46` & `38a0780` (docs sync). Saved evidence JPEGs (7–16 KB) present in `~/inspection_runs/alert_evidence/`. |
| **0.5(b) `ros2_control` + `fake_esp32.py`** | Partial | No C++ `gtest` tests exist in `amr_ix1_hardware` (`0 tests`). Live `hardware:=real` via `/dev/esp32` symlink verified: `/battery_state` (`41.2 V`, `-1.5 A`), `/estop/hw_active` (`false`), `/gas/ch4` (`nan`), teleop integrated odom (`x = 0.0485 m`), and arm trajectory patrol→stow `SUCCEEDED`. Kill/restart/comm-loss/heartbeat-loss logs not captured. |
| **0.6 `launch_mission` + 90 s CPU/RAM** | Done | Added `launch_mission` (default `false`) to `real_bringup.launch.py` (`384f56d`). Measured 90 s steady state (excludes Nav2, LiDAR, camera drivers; see table below). |
| **0.7 Frame names & `view_frames`** | Done | `laser_Link` consistent across `amr_ix1_base.xacro`, `amr_ix1_gazebo.xacro`, and `real_bringup.launch.py`; `laser_filter.yaml` uses `box_frame: base_link`. Active TF tree verified (`odom -> base_footprint -> base_link -> laser_Link`, arm chain, wheels; no `map` since Nav2 was off). |
| **0.8 `docker-compose.robot.yml` auth/ACL** | Done | Mounts `amr_ix1.conf`, `acl`, and `passwd` matching `dashboard/docker-compose.yml` (`passwd` is gitignored and must be copied via `scp` or generated on Pi 5). |

## 90 s Steady-State CPU & RAM (Step 0.6c)
*Excludes Nav2, `sllidar_ros2`, and `v4l2_camera` drivers.*

| Node | Phase 5 (12 s) %CPU | Phase 6 (90 s) %CPU | RSS (MB) |
| :--- | ---: | ---: | ---: |
| `telemetry_node` | 25.9% | 14.5% | 70.5 |
| `alert_node` | 24.9% | 7.0% | 120.0 |
| `ekf_node` | 4.9% | 2.4% | 31.9 |
| `estop_gate_node` | 12.6% | 2.1% | 61.9 |
| `vision_gateway` | 19.0% | 1.4% | 123.8 |
| `robot_state_publisher` | 3.8% | 1.2% | 28.3 |
| `command_node` | 14.6% | 1.1% | 67.2 |
| `scan_to_scan_filter_chain` | 4.1% | 0.9% | 31.3 |
| `twist_stamper` | 11.7% | 0.8% | 61.8 |

*Note: `inspection_mission` and `ros2_control_node` did not match the 15-char `ps` `comm` grep (`inspection_miss`, `ros2_control_no`).*
