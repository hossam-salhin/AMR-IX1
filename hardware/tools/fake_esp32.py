#!/usr/bin/env python3
"""Simulated ESP32 speaking AMR-IX1 protocol v0 over a Linux PTY."""

import argparse
import os
import pty
import select
import struct
import time
import tty

from protocol_v0 import (
    CAP_TEMPS,
    FAULT_CRC_ERROR,
    FAULT_ESTOP_ACTIVE,
    FAULT_WATCHDOG,
    FMT_ARM_CMD,
    FMT_ARM_FB,
    FMT_DRIVE_CMD,
    FMT_DRIVE_FB,
    FMT_ENABLE_CMD,
    FMT_HEARTBEAT,
    FMT_HELLO_RESP,
    FMT_SENSORS_FB,
    FMT_STATUS_FAULTS,
    FrameParser,
    MSG_ARM_CMD,
    MSG_ARM_FB,
    MSG_DRIVE_CMD,
    MSG_DRIVE_FB,
    MSG_ENABLE_CMD,
    MSG_HEARTBEAT,
    MSG_HELLO_REQ,
    MSG_HELLO_RESP,
    MSG_SENSORS_FB,
    MSG_STATUS_FAULTS,
    PROTO_MAJOR,
    PROTO_MINOR,
    encode_frame,
)

WATCHDOG_SEC = 0.250


def run(estop_initial: bool = False) -> None:
    master_fd, slave_fd = pty.openpty()
    tty.setraw(master_fd)
    tty.setraw(slave_fd)
    slave_name = os.ttyname(slave_fd)
    print(f"FAKE_ESP32_PORT={slave_name}", flush=True)

    parser = FrameParser()
    t0 = time.monotonic()
    last_step = t0
    last_cmd_rx = t0
    last_drive_fb = t0
    last_arm_fb = t0
    last_sensor_fb = t0
    last_status_fb = t0
    last_hb = t0
    seq = 0

    motors_enabled = 0
    arm_enabled = 0
    estop_active = 1 if estop_initial else 0
    fault_mask = FAULT_ESTOP_ACTIVE if estop_active else 0
    last_sent_status = None

    wheel_cmd_vel = [0.0, 0.0, 0.0, 0.0]
    wheel_vel = [0.0, 0.0, 0.0, 0.0]
    wheel_pos = [0.0, 0.0, 0.0, 0.0]
    arm_pos = [0.0, 0.0, 0.0, 0.0]
    arm_vel = [0.0, 0.0, 0.0, 0.0]

    def send(msg_type: int, payload: bytes) -> None:
        nonlocal seq
        os.write(master_fd, encode_frame(msg_type, seq, payload))
        seq = (seq + 1) & 0xFF

    def send_status() -> None:
        nonlocal last_sent_status
        last_sent_status = (motors_enabled, estop_active, fault_mask)
        send(MSG_STATUS_FAULTS, struct.pack(FMT_STATUS_FAULTS, motors_enabled, estop_active, fault_mask))

    try:
        while True:
            rlist, _, _ = select.select([master_fd], [], [], 0.01)
            now = time.monotonic()
            dt = now - last_step
            last_step = now

            if rlist:
                try:
                    data = os.read(master_fd, 256)
                except OSError:
                    break
                if data:
                    prev_crc = parser.crc_errors
                    for msg_type, _seq, payload in parser.feed(data):
                        if msg_type == MSG_HELLO_REQ:
                            resp = struct.pack(
                                FMT_HELLO_RESP,
                                PROTO_MAJOR,
                                PROTO_MINOR,
                                0, 1, 0,
                                CAP_TEMPS,
                                0,
                            )
                            send(MSG_HELLO_RESP, resp)
                        elif msg_type == MSG_ENABLE_CMD and len(payload) == 2:
                            req_m, req_a = struct.unpack(FMT_ENABLE_CMD, payload)
                            if estop_active:
                                motors_enabled = 0
                                arm_enabled = 0
                            else:
                                motors_enabled = 1 if req_m else 0
                                arm_enabled = 1 if req_a else 0
                                if motors_enabled:
                                    fault_mask &= ~FAULT_WATCHDOG
                            last_cmd_rx = now
                        elif msg_type == MSG_DRIVE_CMD and len(payload) == 8:
                            vals = struct.unpack(FMT_DRIVE_CMD, payload)
                            last_cmd_rx = now
                            if motors_enabled and not estop_active:
                                wheel_cmd_vel = [v / 100.0 for v in vals]
                                fault_mask &= ~FAULT_WATCHDOG
                            else:
                                wheel_cmd_vel = [0.0, 0.0, 0.0, 0.0]
                        elif msg_type == MSG_ARM_CMD and len(payload) == 16:
                            vals = struct.unpack(FMT_ARM_CMD, payload)
                            last_cmd_rx = now
                            if arm_enabled and not estop_active:
                                arm_pos = [v / 1000.0 for v in vals[:4]]
                        elif msg_type == MSG_HEARTBEAT and len(payload) == 4:
                            last_cmd_rx = now
                    if parser.crc_errors > prev_crc:
                        fault_mask |= FAULT_CRC_ERROR

            # Watchdog rule
            if motors_enabled and (now - last_cmd_rx) > WATCHDOG_SEC:
                wheel_cmd_vel = [0.0, 0.0, 0.0, 0.0]
                fault_mask |= FAULT_WATCHDOG

            if estop_active:
                motors_enabled = 0
                wheel_cmd_vel = [0.0, 0.0, 0.0, 0.0]
                fault_mask |= FAULT_ESTOP_ACTIVE

            # Integrate wheel state
            for i in range(4):
                wheel_vel[i] = wheel_cmd_vel[i] if (motors_enabled and not estop_active) else 0.0
                wheel_pos[i] += wheel_vel[i] * dt

            if (now - last_drive_fb) >= 0.05:  # 20 Hz
                last_drive_fb = now
                p_i32 = [int(round(p * 1000.0)) for p in wheel_pos]
                v_i16 = [max(-32768, min(32767, int(round(v * 100.0)))) for v in wheel_vel]
                send(MSG_DRIVE_FB, struct.pack(FMT_DRIVE_FB, *p_i32, *v_i16))

            if (now - last_arm_fb) >= 0.10:  # 10 Hz
                last_arm_fb = now
                ap = [int(round(p * 1000.0)) for p in arm_pos]
                av = [int(round(v * 1000.0)) for v in arm_vel]
                send(MSG_ARM_FB, struct.pack(FMT_ARM_FB, *ap, *av, 0x01))  # ARM_ESTIMATED

            if (now - last_sensor_fb) >= 0.50:  # 2 Hz
                last_sensor_fb = now
                send(
                    MSG_SENSORS_FB,
                    struct.pack(FMT_SENSORS_FB, 1200, 0xFFFF, 0, 41200, 150, 320, 315, 385),
                )

            if (now - last_hb) >= 0.10:  # 10 Hz
                last_hb = now
                send(MSG_HEARTBEAT, struct.pack(FMT_HEARTBEAT, int((now - t0) * 1000)))

            cur_status = (motors_enabled, estop_active, fault_mask)
            if cur_status != last_sent_status or (now - last_status_fb) >= 0.50:
                last_status_fb = now
                send_status()
    except KeyboardInterrupt:
        pass
    finally:
        os.close(slave_fd)
        os.close(master_fd)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--estop", action="store_true", help="Simulate active hardware E-stop")
    args = ap.parse_args()
    run(estop_initial=args.estop)
