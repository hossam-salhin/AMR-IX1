# AMR-IX1 — Phase 6 Part 1 Report: Mission Core

- **Branch:** `phase-6-autonomy`
- **Stop-point tag:** `phase-6a-done`
- **Status:** Part 1 code complete (live Gazebo scenario validation scheduled in Part 3.1).

## Summary of Part 1 Items

| Item | Commit | Status | Notes |
| :--- | :--- | :--- | :--- |
| **1.1 Mission audit** | *(read-only)* | Done | Audited 1,441-line `inspection_mission.py`, states/phases, commands, wall-clock calls, battery (missing), docking. |
| **1.2 ROS clock timeouts & dock root cause** | `243cd22` | Done | Replaced all `time.monotonic()` waits/timeouts with `self.now_sec()` / `mission.now_sec()`. Identified wall-clock vs sim-time mismatch, tight `StoppedGoalChecker` yaw tolerance (`0.10 rad`), and static LiDAR box filter as dock timeout causes. |
| **1.3 YAML scheduler, persistence & `cmd/schedule`** | `aab6fe9` | Done | Added `config/mission_schedule.yaml`, `scheduler.py` (validation, atomic persistence, `missed_schedule_policy: skip|run_late`, priority ordering), `command_node.py` `cmd/schedule` -> `/mission/schedule_cmd`, and `next_run`/`battery_pct`/`charging` on `/mission/status`. Does not override `inspection_waypoints_cell_centers.yaml`. |
| **1.4 Battery-aware behavior** | `ede82d0` | Done | Subscribed to `/battery_state`; added `battery_start_min` (30%), `battery_return_min` (20%), `battery_resume_min` (80%); refuses low-battery start/resume, saves `battery_resume_idx`, docks to charge, auto-resumes, emits alerts on `/events/alerts`. |
| **1.5 Dock logic & charging** | `dde615f`, `07473a3` | Done | Added `POWER_SUPPLY_STATUS_CHARGING/FULL/DISCHARGING` in `battery_sim_node.py` based on `/mission/status` (`state == "docked"`). Added `scan_mux` to bypass LiDAR box filter when `arm_state == "stowed"` or `state` in `("docking", "docked")`, wired in both `gazebo.launch.py` and `real_bringup.launch.py`. |
| **1.6 Idle at dock** | *(this commit)* | Done | Daemon idles at dock with arm stowed, accepts operator preemption (`start`, `goto:<station>`, `dock`), and runs scheduled rounds when battery allows. |
