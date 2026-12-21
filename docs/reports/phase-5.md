# AMR-IX1 — Phase 5 Final Report: Close-out, Hardware Interface & Real Bring-up

- **Branch:** `phase-5-hardware` (merged to `main`, tagged `phase-5-done`)
- **Partial Milestone:** `phase-5a-done` (`019fe39`) — Part B (Protocol v0, `fake_esp32.py`, `amr_ix1_hardware`, `controllers_real.yaml`)
- **Status:** Software-side Phase 5 **COMPLETE**; physical calibration and on-robot Pi 5 deployment deferred to Phase 7.

---

## 1. Key Commits on `phase-5-hardware`

| Commit | Step | Description |
| :--- | :--- | :--- |
| `1de6a46` | A0–A5 | Phase 4 close-out fixes and report updates |
| `3e1eae8` | A6 | Add optional `ai-stub` profile to `dashboard/docker-compose.yml` |
| `019fe39` | B1–B5 | Protocol v0 proposal, `fake_esp32.py`, `amr_ix1_hardware` C++ `SystemInterface`, `controllers_real.yaml` (`phase-5a-done`) |
| `414d869` | C1 | Add `ekf.yaml`, set `enable_odom_tf: false`, wire `/cmd_vel_safe`, bridge/vision/nav, and guarded sensor drivers in `real_bringup.launch.py` |
| `296d3d1` | C2 | Document hardware E-stop latch, comm-loss freeze, and non-safety-rated warning in `docs/safety_estop.md` |
| `464c4a3` | C3 | Add `deploy/` (`udev`, multi-arch `Dockerfile.robot`, `docker-compose.robot.yml`, `systemd`, `chrony`) |
| `5efa152` | C4 | Wire `/estop/hw_active` into `estop_gate_node.py` with reset guard |
| `688ebfc` | C5 | Add `hardware/README.md` teammate guide and wheels-off-the-ground first-joint-test checklist |

---

## 2. Part A Close-out Summary

* **A6 (Environment & `ai-stub`):** Verified `ai_server_stub/requirements.txt` is pinned (`fastapi==0.115.6`, `uvicorn[standard]==0.32.1`, `python-multipart==0.0.17`). Added `ai-stub` service under `profiles: ["ai-stub"]` in `dashboard/docker-compose.yml` so default `docker compose config --services` starts only `mosquitto` and `node-red`, while `--profile ai-stub` adds `ai-stub`.

---

## 3. Part C: Real Bring-up, Safety & Deployment

### 3.1 Real Bring-up (`C1`, `414d869`)
* Added `src/amr_ix1_bringup/config/ekf.yaml` (`robot_localization`, 2D mode, 30 Hz) fusing `/diff_drive_controller/odom` and `/imu` to publish the single `odom -> base_footprint` TF.
* Set `enable_odom_tf: false` in `src/amr_ix1_bringup/config/controllers_real.yaml`.
* Updated `src/amr_ix1_bringup/launch/real_bringup.launch.py` to:
  * Route `twist_stamper` from `/cmd_vel_safe` -> `/diff_drive_controller/cmd_vel`.
  * Include `bridge.launch.py` (`use_sim_sensors:=false`, `use_sim_time:=false`), `vision.launch.py`, and optional `navigation.launch.py` (`launch_nav:=false` default).
  * Guard optional `sllidar_ros2` (RPLIDAR C1, `frame_id: laser_Link`) and `v4l2_camera` with clear warnings when not installed on the laptop.
* Verified `python3 -m py_compile` (`SYNTAX_OK`) and `colcon build --packages-select amr_ix1_bringup --symlink-install` (`Finished <<< amr_ix1_bringup [0.18s]`).

### 3.2 Safety Policy (`C2`, `296d3d1`)
* Updated `docs/safety_estop.md` documenting boot-disabled motors, `/estop/hw_active` latching, `250 ms` ESP32 watchdog, zero-velocity / arm-freeze on comm loss, no auto-enable after reconnect, and an explicit warning that software E-stop is **not safety-rated**.

### 3.3 Pi 5 Deployment Bundle (`C3`, `464c4a3`)
* `deploy/udev/99-amr-ix1.rules` (`/dev/esp32`, `/dev/rplidar`, `/dev/amr_camera` placeholders for real serial numbers).
* `deploy/docker/Dockerfile.robot` (`ubuntu:22.04` + ROS 2 Humble multi-arch image so Humble runs cleanly inside Docker on a Raspberry Pi 5 running Ubuntu 24.04).
* `deploy/docker/docker-compose.robot.yml` (`mosquitto` + `robot` only, `network_mode: host`, `restart: unless-stopped`; no dashboard/AI/DB). Verified with `docker compose config --services`.
* `deploy/systemd/amr-ix1.service` (auto-start at boot) and `deploy/chrony/chrony.conf.example` (network clock sync).

### 3.4 Safety Tests (`C4`, `5efa152`)
1. **`fake_esp32.py` + `test_esp32.py` (normal boot):**
   * `PASS 1 HELLO: proto=v0.1 fw=0.1.0`
   * `PASS 2 DISABLED_LOCKOUT: motors stayed 0.0 rad/s while disabled`
   * `PASS 3 DRIVE: vel=[1.0, 1.0, 1.0, 1.0] pos=[0.3, 0.3, 0.3, 0.3]`
   * `PASS 4 WATCHDOG: stopped at 0.0 rad/s, fault_mask=0x0001`
   * `PASS 5 SENSORS+DISABLE: gas_raw=1200 batt=41.20V crc_err=0`
   * `ALL_PROTOCOL_V0_TESTS_PASSED`
2. **`fake_esp32.py --estop`:** Refused drive command; wheels remained clamped at `[0.0, 0.0, 0.0, 0.0] rad/s`.
3. **`estop_gate_node` hardware E-stop latch (`5efa152`):**
   * `1. Initial /estop/state = False`
   * `2. After /estop/hw_active=True -> state=True, /cmd_vel_safe.linear.x=0.0`
   * `3. Reset while hw_active=True -> state=True`
   * `4. After /estop/hw_active=False (no reset) -> state=True`
   * `5. After /estop/reset (hw cleared) -> state=False, /cmd_vel_safe.linear.x=0.5`
   * `ALL_HW_ESTOP_GATE_TESTS_PASSED`

### 3.5 Teammate Guide (`C5`, `688ebfc`)
* Added `hardware/README.md` covering `fake_esp32.py`, `test_esp32.py`, ESP32 firmware expectations, and the mandatory wheels-off-the-ground first-joint-test checklist.

### 3.6 CPU & RAM Benchmark (`C6`, `real_bringup.launch.py hardware:=mock` + `fake_esp32.py`)
Measured 12s after launch (`launch_bridge:=true launch_vision:=true launch_nav:=false launch_lidar:=false launch_camera:=false`):

| PID | %CPU | %MEM | RSS (MB) | Process |
| ---: | ---: | ---: | ---: | :--- |
| 17319 | 25.9% | 0.5% | 69.5 | `telemetry_node` |
| 17323 | 24.9% | 1.0% | 118.6 | `alert_node` |
| 17327 | 19.0% | 1.0% | 122.9 | `vision_gateway` |
| 17325 | 14.6% | 0.5% | 66.4 | `command_node` |
| 17321 | 12.6% | 0.5% | 61.2 | `estop_gate_node` |
| 17315 | 11.7% | 0.5% | 60.9 | `twist_stamper` |
| 17311 | 6.3% | 0.3% | 42.3 | `ros2_control_node` |
| 17313 | 4.9% | 0.2% | 30.8 | `ekf_node` |
| 17317 | 4.1% | 0.2% | 30.6 | `scan_to_scan_filter_chain` |
| 17309 | 3.8% | 0.2% | 27.5 | `robot_state_publisher` |
| 17304 | 0.9% | 0.0% | 11.8 | `fake_esp32.py` |
| **Subtotal** | **128.7%** | — | **642.6 MB** | **Bringup + fake ESP32** |

*(Raw `ps` grep total was `132.7%` / `957.8 MB` because it also matched leftover `16872 estop_gate_node` [2.2%, 59.8 MB] and VS Code `15983 code` [1.8%, 255.4 MB]. Note: `%CPU` taken at 12s post-launch includes Python/ROS initialization overhead.)*

---

## 4. Handoff Notes for Phase 7 (Real Robot Bring-up & Calibration)

1. **Add `launch_mission` arg to `real_bringup.launch.py`:** Wire `inspection_mission` behind `launch_mission` (default `false` for laptop/joint tests and SLAM; `true` in `deploy/docker/Dockerfile.robot` for autonomous dock startup).
2. **Real-robot `arm64` Docker build & sensor drivers:** Build `deploy/docker/Dockerfile.robot` for `linux/arm64` on the Pi 5 (Ubuntu 24.04 host) and install `sllidar_ros2`, `v4l2_camera`, and the chosen IMU driver.
3. **Update `udev` serials:** Replace `SERIAL_ESP32` and `SERIAL_LIDAR` in `deploy/udev/99-amr-ix1.rules` with real values from `udevadm info`.
4. **Calibrate `controllers_real.yaml`:** Measure real `wheel_radius`, `wheel_separation`, `wheel_separation_multiplier`, and velocity/arm limits on the physical chassis (after completing the wheels-off-the-ground checklist in `hardware/README.md`).
5. **Confirm Protocol v0 with teammate:** Verify `hardware/protocol_v0.md` against the final ESP32 firmware and run `python3 hardware/tools/test_esp32.py --port /dev/esp32`.
6. **SLAM / Waypoint workflow on real robot:** Start with `launch_nav:=false launch_mission:=false`, run `ros2 launch amr_ix1_slam slam.launch.py use_sim_time:=false` inside the container via `docker exec -it amr_ix1_robot bash`, save maps/waypoints to a host-mounted volume, then switch back to `launch_nav:=true`.
