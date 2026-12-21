#!/usr/bin/env python3
"""Automated test client for AMR-IX1 protocol v0 (PTY or real /dev/esp32)."""

import argparse
import os
import select
import struct
import termios
import time

from protocol_v0 import (
    FAULT_WATCHDOG,
    FMT_DRIVE_CMD,
    FMT_DRIVE_FB,
    FMT_ENABLE_CMD,
    FMT_HELLO_RESP,
    FMT_SENSORS_FB,
    FMT_STATUS_FAULTS,
    FrameParser,
    MSG_DRIVE_CMD,
    MSG_DRIVE_FB,
    MSG_ENABLE_CMD,
    MSG_HELLO_REQ,
    MSG_HELLO_RESP,
    MSG_SENSORS_FB,
    MSG_STATUS_FAULTS,
    PROTO_MAJOR,
    PROTO_MINOR,
    encode_frame,
)


def open_raw_serial(port: str) -> int:
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    attrs = termios.tcgetattr(fd)
    attrs[0] = 0
    attrs[1] = 0
    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL | termios.B115200
    attrs[3] = 0
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    return fd


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", required=True, help="Serial port (e.g. /dev/pts/5 or /dev/esp32)")
    args = ap.parse_args()

    fd = open_raw_serial(args.port)
    parser = FrameParser()
    seq = 0
    latest_drive = None
    latest_status = None
    latest_sensors = None
    hello = None

    def send(msg_type: int, payload: bytes = b"") -> None:
        nonlocal seq
        os.write(fd, encode_frame(msg_type, seq, payload))
        seq = (seq + 1) & 0xFF

    def pump(duration: float) -> None:
        nonlocal hello, latest_drive, latest_status, latest_sensors
        end = time.monotonic() + duration
        while time.monotonic() < end:
            rlist, _, _ = select.select([fd], [], [], 0.01)
            if rlist:
                try:
                    data = os.read(fd, 512)
                except BlockingIOError:
                    continue
                for msg_type, _s, payload in parser.feed(data):
                    if msg_type == MSG_HELLO_RESP and len(payload) == 8:
                        hello = struct.unpack(FMT_HELLO_RESP, payload)
                    elif msg_type == MSG_DRIVE_FB and len(payload) == 24:
                        vals = struct.unpack(FMT_DRIVE_FB, payload)
                        latest_drive = (
                            [v / 1000.0 for v in vals[:4]],
                            [v / 100.0 for v in vals[4:]],
                        )
                    elif msg_type == MSG_SENSORS_FB and len(payload) == 15:
                        latest_sensors = struct.unpack(FMT_SENSORS_FB, payload)
                    elif msg_type == MSG_STATUS_FAULTS and len(payload) == 6:
                        latest_status = struct.unpack(FMT_STATUS_FAULTS, payload)

    try:
        # 1. HELLO handshake
        send(MSG_HELLO_REQ)
        pump(0.25)
        assert hello is not None, "No HELLO_RESP received"
        assert (hello[0], hello[1]) == (PROTO_MAJOR, PROTO_MINOR), f"Proto mismatch: {hello}"
        print(f"PASS 1 HELLO: proto=v{hello[0]}.{hello[1]} fw={hello[2]}.{hello[3]}.{hello[4]}")

        # 2. Boot state must be disabled & ignore DRIVE_CMD
        pump(0.2)
        assert latest_status is not None and latest_status[0] == 0, f"Expected disabled at boot: {latest_status}"
        send(MSG_DRIVE_CMD, struct.pack(FMT_DRIVE_CMD, 100, 100, 100, 100))
        pump(0.2)
        assert latest_drive is not None and all(abs(v) < 1e-3 for v in latest_drive[1]), f"Moved while disabled: {latest_drive}"
        print("PASS 2 DISABLED_LOCKOUT: motors stayed 0.0 rad/s while disabled")

        # 3. Enable & drive at 1.0 rad/s for 0.3 s
        send(MSG_ENABLE_CMD, struct.pack(FMT_ENABLE_CMD, 1, 0))
        for _ in range(6):
            send(MSG_DRIVE_CMD, struct.pack(FMT_DRIVE_CMD, 100, 100, 100, 100))
            pump(0.05)
        assert all(abs(v - 1.0) < 0.05 for v in latest_drive[1]), f"Expected ~1.0 rad/s: {latest_drive}"
        assert all(p > 0.1 for p in latest_drive[0]), f"Expected pos > 0.1 rad: {latest_drive}"
        print(f"PASS 3 DRIVE: vel={[round(v, 2) for v in latest_drive[1]]} pos={[round(p, 2) for p in latest_drive[0]]}")

        # 4. Watchdog test: stop sending for 0.45 s (> 250 ms)
        pump(0.45)
        assert all(abs(v) < 1e-3 for v in latest_drive[1]), f"Watchdog failed to stop: {latest_drive}"
        assert latest_status[2] & FAULT_WATCHDOG, f"FAULT_WATCHDOG not set: {latest_status}"
        print(f"PASS 4 WATCHDOG: stopped at 0.0 rad/s, fault_mask=0x{latest_status[2]:04x}")

        # 5. Sensors received & clean disable
        assert latest_sensors is not None, "No SENSORS_FB received"
        send(MSG_ENABLE_CMD, struct.pack(FMT_ENABLE_CMD, 0, 0))
        pump(0.15)
        assert latest_status[0] == 0, f"Failed to disable: {latest_status}"
        print(f"PASS 5 SENSORS+DISABLE: gas_raw={latest_sensors[0]} batt={latest_sensors[3]/1000:.2f}V crc_err={parser.crc_errors}")
        print("ALL_PROTOCOL_V0_TESTS_PASSED")
    finally:
        os.close(fd)


if __name__ == "__main__":
    main()
