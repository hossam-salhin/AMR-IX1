"""Pure-Python codec for AMR-IX1 Pi <-> ESP32 serial protocol (v0 PROPOSAL)."""

import struct
from typing import List, Tuple

SOF = b"\xAA\x55"
MAX_PAYLOAD = 64

PROTO_MAJOR = 0
PROTO_MINOR = 1

# Message IDs
MSG_HELLO_REQ = 0x01
MSG_ENABLE_CMD = 0x02
MSG_DRIVE_CMD = 0x03
MSG_ARM_CMD = 0x04
MSG_HEARTBEAT = 0x05

MSG_HELLO_RESP = 0x81
MSG_DRIVE_FB = 0x82
MSG_ARM_FB = 0x83
MSG_SENSORS_FB = 0x84
MSG_STATUS_FAULTS = 0x85

# Fault bits
FAULT_WATCHDOG = 0x0001
FAULT_ESTOP_ACTIVE = 0x0002
FAULT_FRONT_BOARD_COMM = 0x0004
FAULT_REAR_BOARD_COMM = 0x0008
FAULT_UNDERVOLTAGE = 0x0010
FAULT_OVERTEMP = 0x0020
FAULT_CRC_ERROR = 0x0040
FAULT_BAD_STATE = 0x0080

# Capabilities bits
CAP_ARM_POS_FB = 0x01
CAP_GAS_PPM = 0x02
CAP_TEMPS = 0x04

# Struct formats (little-endian)
FMT_HELLO_RESP = "<BBBBBBH"     # 8 B
FMT_ENABLE_CMD = "<BB"          # 2 B
FMT_DRIVE_CMD = "<4h"           # 8 B  (0.01 rad/s)
FMT_ARM_CMD = "<4h4H"           # 16 B (0.001 rad, 0.001 rad/s)
FMT_HEARTBEAT = "<I"            # 4 B  (uptime_ms)
FMT_DRIVE_FB = "<4i4h"          # 24 B (0.001 rad, 0.01 rad/s)
FMT_ARM_FB = "<4h4hB"           # 17 B (0.001 rad, 0.001 rad/s, flags)
FMT_SENSORS_FB = "<HHBHhhhh"    # 15 B
FMT_STATUS_FAULTS = "<BBI"      # 6 B


def crc16_ccitt_false(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def encode_frame(msg_type: int, seq: int, payload: bytes = b"") -> bytes:
    if len(payload) > MAX_PAYLOAD:
        raise ValueError(f"Payload too large: {len(payload)} > {MAX_PAYLOAD}")
    body = bytes([len(payload), msg_type & 0xFF, seq & 0xFF]) + payload
    crc = crc16_ccitt_false(body)
    return SOF + body + struct.pack("<H", crc)


class FrameParser:
    def __init__(self) -> None:
        self._buf = bytearray()
        self.crc_errors = 0
        self.len_errors = 0

    def feed(self, data: bytes) -> List[Tuple[int, int, bytes]]:
        self._buf.extend(data)
        frames: List[Tuple[int, int, bytes]] = []
        while True:
            idx = self._buf.find(SOF)
            if idx < 0:
                # Keep last byte if it might be start of SOF
                if self._buf and self._buf[-1] == SOF[0]:
                    self._buf = self._buf[-1:]
                else:
                    self._buf.clear()
                break
            if idx > 0:
                del self._buf[:idx]
            if len(self._buf) < 7:  # SOF(2)+LEN(1)+TYPE(1)+SEQ(1)+CRC(2)
                break
            length = self._buf[2]
            if length > MAX_PAYLOAD:
                self.len_errors += 1
                del self._buf[:2]
                continue
            total = 2 + 3 + length + 2
            if len(self._buf) < total:
                break
            body = bytes(self._buf[2 : 2 + 3 + length])
            recv_crc = struct.unpack_from("<H", self._buf, 2 + 3 + length)[0]
            calc_crc = crc16_ccitt_false(body)
            del self._buf[:total]
            if recv_crc != calc_crc:
                self.crc_errors += 1
                continue
            frames.append((body[1], body[2], body[3:]))
        return frames
