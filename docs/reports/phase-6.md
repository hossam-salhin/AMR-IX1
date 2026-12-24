# AMR-IX1 - Phase 6 Final Report: Carry-Over Fixes, Autonomy & Fault Handling

- **Branch:** `phase-6-autonomy` (merged into `main` with `--no-ff`)
- **Milestone tags:** `phase-5-final`, `phase-6-0-done`, `phase-6a-done` (`c9c0524`), `phase-6b-done` (`470d3b7`), `phase-6-done`
- **Status:** Complete

## Summary of Commits

| Commit | Scope | Description |
| :--- | :--- | :--- |
| *(tag `phase-6-0-done`)* | Part 0 | Carry-over fixes and evidence |
| `aab6fe9` | Part 1 (1.3) | YAML mission scheduler, persistence, `cmd/schedule` routing, `next_run` |
| `c9c0524` | Part 1 (1.6) | Part 1 partial report (`docs/reports/phase-6a.md`, tag `phase-6a-done`) |
| `26bd769` | Part 2 (2.1) | Bounded Nav2 retries (`nav_max_retries=2`), recovery spin, `nav_goal_failed` alert |
| `ad5b5b4` | Part 2 (2.2) | Localization lost detection (AMCL cov/jump), spin relocalize, dock fallback |
| *(verified)* | Part 2 (2.3) | Verified Phase 4 `ai_ack_timeout_sec=10.0`, `gauge_ack_retries=1`, `gauge_max_nudges=2` |
| `78066bc` | Part 2 (2.4) | Offline MQTT buffer (`deque(maxlen=200)`) QoS 1 flush; drop stale commands (`cmd_max_age_sec=15.0`, exempting `cmd/estop`) |
| `6d46d0d` | Part 2 (2.5) | Bounded arm stow retry (`retries=1`, never on E-stop) and `ARM FAULT` logging |
| `c926322` | Part 2 (2.6) | 2 Hz `/mission/heartbeat` and `estop_gate_node` watchdog (`mission_watchdog_timeout_sec=3.0`) |
| `470d3b7` | Part 2 (2.6) | Part 2 report (`docs/reports/phase-6b.md`, tag `phase-6b-done`) |
| `fc4385a` | Part 3 (3.3) | Sync `docs/interfaces.md` and `docs/naming.md` with Phase 6 topics and fields |
| `cdff756` | Part 3 (3.0) | Make `tf_logger.py` default log path portable (`~/amr_ix1_tf_logs`) and sync `docs/mqtt_contract.md` |
| `a45ac7a` | Part 3 (3.1) | Add `scripts/phase6_scenario_runner.py` (7/7 PASS) |
| `e912bda` | Part 3 (3.2) | Add `Schedule` page, battery/charging state, fault log, and `cmd/schedule` to `dashboard/node-red/flows.json` (deployed to `amr_ix1_nodered`) |

## Verified Test Outputs

### 1. Watchdog Smoke Test (Step 2.6)

```text
[INFO] [1798034655.228428978] [amr_estop_gate]: EstopGateNode ready (/cmd_vel -> /cmd_vel_safe, latched=False)
data: false
publisher: beginning loop
publishing #1: std_msgs.msg.Bool(data=True)
[ERROR] [1798034659.310621213] [amr_estop_gate]: MISSION WATCHDOG TRIPPED! No heartbeat for 1.5s. Velocity zeroed. Explicit reset required.
data: true
```

### 2. Scripted Scenario Runner (Step 3.1)

```text
=== AMR-IX1 Phase 6 Part 3.1 Scenario Runner ===
[PASS] 1. blocked_aisle         -> ok
[PASS] 2. ai_server_down        -> ok
[PASS] 3. low_battery_mid_round -> ok
[PASS] 4. gas_leak_at_station   -> ok
[PASS] 5. estop_mid_round       -> latched=True, reset=True
[PASS] 6. mqtt_loss             -> telemetry=ok, command=ok, fifo_200=True
[PASS] 7. localization_lost     -> ok
=== SUMMARY: 7/7 PASSED ===
```

### 3. Node-RED Container Verification (Step 3.2)

```text
CONTAINER_NODES: 70
PAGES: ['Overview', 'Alerts', 'Map', 'Schedule']
HAS_CMD_SCHEDULE: True
HAS_FAULT_LOG: True
```

---
