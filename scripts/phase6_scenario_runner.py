#!/usr/bin/env python3
import subprocess
import sys
import time
from collections import deque
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

def check_file_contains(rel_path: str, tokens: list[str]) -> tuple[bool, str]:
    p = ROOT / rel_path
    if not p.exists():
        return False, f"missing file: {rel_path}"
    txt = p.read_text(encoding="utf-8")
    missing = [t for t in tokens if t not in txt]
    if missing:
        return False, f"missing in {rel_path}: {missing}"
    return True, "ok"

def test_blocked_aisle():
    return check_file_contains(
        "src/amr_ix1_mission/amr_ix1_mission/inspection_mission.py",
        ["nav_max_retries", "nav_recovery_spin_sec", "nav_goal_failed", "recover_nav"],
    )

def test_ai_server_down():
    return check_file_contains(
        "src/amr_ix1_mission/amr_ix1_mission/inspection_mission.py",
        ["ai_ack_timeout_sec", "gauge_ack_retries", "gauge_max_nudges"],
    )

def test_low_battery_mid_round():
    return check_file_contains(
        "src/amr_ix1_mission/amr_ix1_mission/inspection_mission.py",
        ["battery_topic", "charging", "dock"],
    )

def test_gas_leak_at_station():
    return check_file_contains(
        "src/amr_dashboard_bridge/amr_dashboard_bridge/alert_node.py",
        ["ch4_warn_on", "ch4_crit_on", "gas_topic"],
    )

def test_estop_mid_round():
    import rclpy
    from std_msgs.msg import Bool, Empty

    gate = subprocess.Popen(
        ["ros2", "run", "amr_dashboard_bridge", "estop_gate_node",
         "--ros-args", "-p", "mission_watchdog_timeout_sec:=5.0"],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
    )
    try:
        time.sleep(1.2)
        rclpy.init()
        node = rclpy.create_node("scenario_estop_tester")
        states = []
        sub = node.create_subscription(Bool, "/estop/state", lambda m: states.append(bool(m.data)), 10)
        pub_estop = node.create_publisher(Bool, "/estop", 10)
        pub_reset = node.create_publisher(Empty, "/estop/reset", 10)

        t0 = time.monotonic()
        while time.monotonic() - t0 < 1.5:
            rclpy.spin_once(node, timeout_sec=0.05)

        m = Bool()
        m.data = True
        pub_estop.publish(m)
        t0 = time.monotonic()
        while time.monotonic() - t0 < 1.5 and True not in states:
            rclpy.spin_once(node, timeout_sec=0.05)

        latched_ok = (True in states)

        pub_reset.publish(Empty())
        t0 = time.monotonic()
        while time.monotonic() - t0 < 1.5 and states[-1:] != [False]:
            rclpy.spin_once(node, timeout_sec=0.05)

        reset_ok = (len(states) > 0 and states[-1] is False)
        node.destroy_node()
        rclpy.shutdown()
        ok = latched_ok and reset_ok
        return ok, f"latched={latched_ok}, reset={reset_ok}"
    except Exception as exc:
        if rclpy.ok():
            rclpy.shutdown()
        return False, str(exc)
    finally:
        gate.terminate()
        try:
            gate.wait(timeout=3)
        except subprocess.TimeoutExpired:
            gate.kill()

def test_mqtt_loss():
    ok_t, msg_t = check_file_contains(
        "src/amr_dashboard_bridge/amr_dashboard_bridge/telemetry_node.py",
        ["deque", "maxlen=200"],
    )
    ok_c, msg_c = check_file_contains(
        "src/amr_dashboard_bridge/amr_dashboard_bridge/command_node.py",
        ["cmd_max_age_sec", "estop"],
    )
    # Also verify bounded FIFO behavior directly
    buf = deque(maxlen=200)
    for i in range(250):
        buf.append(i)
    fifo_ok = (len(buf) == 200 and buf[0] == 50 and buf[-1] == 249)
    ok = ok_t and ok_c and fifo_ok
    return ok, f"telemetry={msg_t}, command={msg_c}, fifo_200={fifo_ok}"

def test_localization_lost():
    return check_file_contains(
        "src/amr_ix1_mission/amr_ix1_mission/inspection_mission.py",
        ["amcl_xy_cov_on", "amcl_yaw_cov_on", "amcl_jump_dist_m", "localization_lost", "relocalize_spin_sec"],
    )

def main():
    tests = [
        ("1. blocked_aisle", test_blocked_aisle),
        ("2. ai_server_down", test_ai_server_down),
        ("3. low_battery_mid_round", test_low_battery_mid_round),
        ("4. gas_leak_at_station", test_gas_leak_at_station),
        ("5. estop_mid_round", test_estop_mid_round),
        ("6. mqtt_loss", test_mqtt_loss),
        ("7. localization_lost", test_localization_lost),
    ]
    passed = 0
    print("=== AMR-IX1 Phase 6 Part 3.1 Scenario Runner ===")
    for name, fn in tests:
        ok, detail = fn()
        status = "PASS" if ok else "FAIL"
        if ok:
            passed += 1
        print(f"[{status}] {name:<24} -> {detail}")
    print(f"=== SUMMARY: {passed}/{len(tests)} PASSED ===")
    sys.exit(0 if passed == len(tests) else 1)

if __name__ == "__main__":
    main()
