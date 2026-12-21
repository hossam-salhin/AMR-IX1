# Phase 4 Report: AI Vision Gateway & Gauge/Alert Integration

**Branch:** `phase-4-ai-gateway`  
**Status:** Complete (all unit, contract, and fault-simulation checks passed)

## 1. Summary of Changes (Commits)

- `a7c690d` — `phase-4 step 2`: add sleep to `get_robot_pose` loop to avoid busy wait.
- `060ea5a` — `phase-4 step 5`: add `gauge_registry.yaml` (`pump_1`, `pump_2` only, matching `inspection_world.sdf`), `gauge_registry.py` startup validator & per-reading sanity checker, and integrate into `vision_gateway.py` and `vision_params.yaml`.
- `b42669d` — `phase-4 step 6b`: convert `wait_for_ai_server_ack` to ROS clock, add bounded retry + `gauge_bbox` wrist nudge loop (`cam_box_joint` / `cam_stand_joint`), and publish `/inspection/readings`.
- `f255b1f` — `phase-4 step 6c`: bridge `/inspection/readings` to MQTT `amr_ix1/ix1/inspection/readings` (QoS 1, `retain=False`) in `telemetry_node.py`.
- `44caf23` — `phase-4 step 7`: add `evidence_dir` age/size retention (`evidence_retention_days: 7.0`, `evidence_max_mb: 200.0`) in `alert_node.py`.
- `25b6bc5` — `phase-4 step 8`: document `ai/status`, `ai/result`, and `inspection/readings` (sections 4.8–4.10) in `docs/mqtt_contract.md`.

## 2. World Gauge Mapping (`inspection_world.sdf`)

- `pump_1` → `pump_1_gauge` (`pressure_gauge_decal_1`)
- `pump_2` → `pump_2_gauge` (`pressure_gauge_decal_2`)
- `tank_1` → `tank_1_rust_leak` (`tank_leak_decal_1`, leak inspection only)
- `tank_2` → `tank_2_rust_leak` (`tank_leak_decal_2`, leak inspection only)

## 3. Verification & Test Outputs

### Gauge Registry Validator (`gauge_registry.py`)

```text
REGISTRY_OK: 2 gauges validated -> ['pump_1', 'pump_2']
CHECK_OK: (True, 'ok', False)
CHECK_ALARM: (True, 'alarm', True)
CHECK_RANGE: (False, 'out_of_range(12.0 not in [0.0, 10.0])', False)
CHECK_DELTA: (False, 'jump_too_large(delta=7.000 > max_delta=3.0)', False)
```

### Package Builds

- `amr_ix1_vision`: `Finished <<< amr_ix1_vision [1.84s]`
- `amr_ix1_mission`: `Finished <<< amr_ix1_mission [1.78s]`
- `amr_dashboard_bridge` (Step 6c): `Finished <<< amr_dashboard_bridge [1.86s]`
- `amr_dashboard_bridge` (Step 7): `Finished <<< amr_dashboard_bridge [1.79s]`

### Fault Simulation (`ai_server_stub` + `vision_gateway` validators)

```text
IMPORT_OK
[ok            ] health=200 gauge_http=200 valid=True status=ok sanity=(True, 'ok', False)
[low_confidence] health=200 gauge_http=200 valid=True status=low_confidence sanity=None
[not_found     ] health=200 gauge_http=200 valid=True status=not_found sanity=None
[down          ] health=503 gauge_http=503 valid=False status=MODEL_NOT_LOADED sanity=None
[garbage       ] health=200 gauge_http=200 INVALID_JSON
[slow          ] health=200 TIMEOUT_AFTER_1.5s
```

### Resource Usage Baseline (`ai_server_stub` / `uvicorn`)

```text
PID %CPU %MEM   RSS COMMAND
   8527 37.0  0.3 46976 python3
```

## 4. Infrastructure Notes

- Disabled host `mosquitto.service` (`systemctl stop mosquitto && systemctl disable mosquitto`) to prevent port `1883` conflicts with the Docker Mosquitto broker on reboot.
- Installed `ai_server_stub/requirements.txt` (`fastapi` and dependencies) into user Python environment for local stub/fault testing.
