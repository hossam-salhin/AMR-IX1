# AMR-IX1 Hardware & ESP32 Integration Guide (Protocol v0)

This directory contains the provisional **Pi 5 <-> ESP32 serial protocol v0** specification (`hardware/protocol_v0.md`), Python reference codec (`hardware/tools/protocol_v0.py`), virtual ESP32 simulator (`hardware/tools/fake_esp32.py`), and bench test tool (`hardware/tools/test_esp32.py`).

## 1. Run the Virtual ESP32 (`fake_esp32.py`)

Use this on a laptop to test `amr_ix1_hardware`, `real_bringup.launch.py`, and the protocol tools without physical hardware:

```bash
# Normal mode (prints the allocated PTY, e.g. FAKE_ESP32_PORT=/dev/pts/1)
python3 hardware/tools/fake_esp32.py

# Simulate an active hardware E-stop
python3 hardware/tools/fake_esp32.py --estop
```

## 2. Run the Bench Test Tool Against the Fake or Real ESP32

```bash
# Against the fake ESP32 (replace /dev/pts/1 with the printed port)
python3 hardware/tools/test_esp32.py --port /dev/pts/1

# Against the real ESP32 on the Pi 5 or laptop
python3 hardware/tools/test_esp32.py --port /dev/esp32
```

`test_esp32.py` verifies:
1. `HELLO` version handshake (`proto=v0.1`).
2. `DISABLED_LOCKOUT` (motors stay at `0.0 rad/s` while disabled).
3. `DRIVE` command/feedback response.
4. `WATCHDOG` stop (`fault_mask=0x0001` after `250 ms` without heartbeat/command).
5. `SENSORS+DISABLE` (gas raw, battery voltage, CRC error count, and clean disable).

## 3. What ROS 2 Expects from the ESP32 Firmware

* **Disabled at boot:** Motors remain disabled until an explicit enable frame arrives.
* **250 ms command/heartbeat watchdog:** If no valid command or heartbeat arrives for `250 ms`, stop all wheel motors immediately and set the watchdog fault bit (`0x0001`).
* **No auto-enable after reconnect:** After a serial drop, fault, or reboot, wait for an explicit enable command.
* **Hardware E-stop input:** While the physical E-stop NC relay/input is active, clamp wheel velocity to `0.0` and report E-stop status so `amr_ix1_hardware` publishes `/estop/hw_active: true`.
* **CRC-16 framing & version handshake:** Follow `hardware/protocol_v0.md` (exact framing, sequence numbers, CRC-16, and `HELLO` response). Note: the ESP32 <-> hoverboard motor board protocol remains owned by the firmware teammate.
* **Persistent USB device name:** Provide the ESP32 USB-serial chip `idVendor`, `idProduct`, and `serial` so `deploy/udev/99-amr-ix1.rules` binds it to `/dev/esp32`.

## 4. First-Joint-Test Checklist (Real Hardware)

> **Safety Warning:** Software E-stop (`estop_gate_node`, `/estop/hw_active`) is **not safety-rated**. Keep a hand on the physical latching NC E-stop mushroom button at all times.

- [ ] **Raise the robot so all 4 wheels are completely off the ground** on a sturdy stand/blocks.
- [ ] Verify physical NC E-stop cuts motor power cleanly before running any software.
- [ ] Verify persistent udev symlinks (`/dev/esp32`, `/dev/rplidar`, `/dev/video0`).
- [ ] Run `python3 hardware/tools/test_esp32.py --port /dev/esp32` and confirm all 5 checks pass.
- [ ] Confirm wheels stay motionless at boot until explicitly enabled.
- [ ] Test **each wheel individually** at very low speed; confirm forward/backward polarity and left/right mapping match `docs/naming.md` and `controllers_real.yaml`.
- [ ] Test **each arm joint individually** (`shoulder_joint`, `elbow_joint`, `cam_stand_joint`, `cam_box_joint`) within soft limits with slow duration commands.
- [ ] Unplug USB serial briefly during a low-speed spin and confirm motors stop within `250 ms`, a fault is logged, and replugging does **not** re-enable motors.
- [ ] Verify physical E-stop latches `/estop/hw_active=true` and `/estop/state=true`, and blocks `/cmd_vel_safe`.
- [ ] Only after all checks pass on blocks, place the robot on the floor in an open area for Phase 7 odometry/controller calibration.
