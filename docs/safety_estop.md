# AMR-IX1 Emergency Stop (E-Stop) Safety Architecture

## 1. Simulation & Supervisory Software E-Stop (`estop_gate_node`)
In simulation and dashboard operation, `estop_gate_node` (`amr_dashboard_bridge`) implements a **latching software E-stop**:
* **Trigger:** Publishing `{"v": 1, "ts": ..., "action": "trigger"}` to `amr_ix1/<robot_id>/cmd/estop` (MQTT QoS 1) or `true` to `/estop` (`std_msgs/msg/Bool`).
* **Latching Behavior:** Once triggered, `latched = true` locks immediately. All incoming velocity commands are blocked, and zero `geometry_msgs/msg/Twist` messages are continuously published at `20 Hz` to bring the robot to an immediate halt.
* **Explicit Reset Required:** Clearing the stop requires an explicit operator reset command (`{"v": 1, "ts": ..., "action": "reset"}` on `cmd/estop` or `std_msgs/msg/Empty` on `/estop/reset`).

## 2. Mandatory Real-Hardware E-Stop Requirements (Raspberry Pi 5 + ESP32)
> **CRITICAL SAFETY NOTICE:** The MQTT / ROS 2 E-stop is **NOT** a safety-rated emergency stop and **must never** be relied upon as the primary stop mechanism on the physical AMR-IX1 robot.

When transitioning from simulation to physical hardware (hoverboard hub motors, ESP32 motor controller, Raspberry Pi 5), the hardware E-stop **must**:
1. **Not Depend on WiFi, MQTT, or ROS 2:** Network latency, packet loss, broker crashes, or Linux user-space stalls must never prevent motor shutdown.
2. **Physical Hardware Cutoff Switch:** Include a physical, latching red mushroom Normally-Closed (NC) E-stop button mounted on the chassis that directly interrupts motor controller enable/brake lines (or main contactor coil) at the electrical level.
3. **ESP32 Hardware Watchdog Timer:** The ESP32 firmware driving the hoverboard hub motors must enforce a strict communication watchdog (e.g., `150–250 ms` timeout on serial/micro-ROS heartbeat from the Raspberry Pi 5). If heartbeats cease or a hardware E-stop input pin trips, the ESP32 must immediately zero PWM/UART motor commands and engage active motor braking in hardware.
---

## Phase 5 Hardware Safety & Comm-Loss Policy

> **Warning:** The software E-stop (`/estop/trigger`, `/estop/hw_active`, `estop_gate_node`) is **not safety-rated** and does not replace a hardwired physical E-stop relay cutting motor power.

* **Disabled at boot:** `amr_ix1_hardware` and the ESP32 firmware keep motors disabled at boot until explicitly enabled.
* **Hardware E-stop latch:** When `/estop/hw_active` goes `true`, `estop_gate_node` latches the E-stop and blocks all `/cmd_vel` output to `/cmd_vel_safe`. Clearing requires an explicit reset after the hardware fault is gone.
* **Command / heartbeat watchdog (250 ms):** On the ESP32, if no valid command or heartbeat arrives for `250 ms`, wheel motors stop immediately.
* **Comm loss & reconnect:** On serial disconnect, `amr_ix1_hardware` reports a fault, commands zero velocity, and holds/freezes the arm position command. Reconnecting **never** auto-enables the motors.
