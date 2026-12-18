"""Protokol frame STM32 <-> ROS2. HARUS sama dengan protocol.c / robot.c di firmware.

Frame (little-endian):  AA 55 | LEN | TYPE | PAYLOAD | CRC16_L CRC16_H
CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) atas LEN + TYPE + PAYLOAD.
"""
import math
import struct
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

MAX_PAYLOAD = 48

# Host -> STM32
MSG_CMD_THRUSTER = 0x01   # int16[6], -1000..+1000
MSG_CMD_KILL = 0x02       # uint8: 1 = KILL, 0 = ARM
MSG_CMD_PING = 0x03
# STM32 -> Host
MSG_TELEMETRY = 0x81

STATUS_KILL = 0x01
STATUS_FAILSAFE = 0x02
STATUS_IMU_OK = 0x04
STATUS_DEPTH_REAL = 0x08

TELEM_FMT = "<BIf3f3f"                 # status, tick_ms, depth, acc[3], gyro[3]
TELEM_LEN = struct.calcsize(TELEM_FMT)  # 33


def crc16(data: bytes, crc: int = 0xFFFF) -> int:
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def build(msg_type: int, payload: bytes = b"") -> bytes:
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("payload terlalu panjang")
    body = bytes([len(payload), msg_type]) + payload
    return b"\xAA\x55" + body + struct.pack("<H", crc16(body))


def thruster_payload(values: Sequence[float]) -> bytes:
    """6 nilai float -1.0..+1.0 -> 6 x int16 (-1000..+1000). NaN/inf dianggap 0."""
    out: List[int] = []
    for v in values:
        v = float(v)
        if not math.isfinite(v):
            v = 0.0
        v = max(-1.0, min(1.0, v))
        out.append(int(round(v * 1000.0)))
    return struct.pack("<6h", *out)


class FrameParser:
    """Parser aliran byte -> frame valid. Tahan sampah, frame terpotong, dan CRC salah."""

    def __init__(self) -> None:
        self.buf = bytearray()

    def feed(self, data: bytes) -> List[Tuple[int, bytes]]:
        self.buf += data
        frames: List[Tuple[int, bytes]] = []
        while True:
            i = self.buf.find(b"\xAA\x55")
            if i < 0:
                self.buf = self.buf[-1:]          # simpan kemungkinan 0xAA yang terpotong
                break
            if i > 0:
                del self.buf[:i]
            if len(self.buf) < 4:
                break
            length = self.buf[2]
            if length > MAX_PAYLOAD:
                del self.buf[:2]
                continue
            total = length + 6
            if len(self.buf) < total:
                break
            body = bytes(self.buf[2:4 + length])
            crc_rx = struct.unpack("<H", self.buf[4 + length:6 + length])[0]
            if crc_rx == crc16(body):
                frames.append((self.buf[3], bytes(self.buf[4:4 + length])))
                del self.buf[:total]
            else:
                del self.buf[:2]                  # CRC salah -> cari header berikutnya
        return frames


@dataclass
class Telemetry:
    status: int
    tick_ms: int
    depth_m: float
    acc_g: Tuple[float, float, float]
    gyro_dps: Tuple[float, float, float]

    @property
    def killed(self) -> bool:
        return bool(self.status & STATUS_KILL)

    @property
    def failsafe(self) -> bool:
        return bool(self.status & STATUS_FAILSAFE)

    @property
    def imu_ok(self) -> bool:
        return bool(self.status & STATUS_IMU_OK)

    @property
    def depth_real(self) -> bool:
        return bool(self.status & STATUS_DEPTH_REAL)


def decode_telemetry(payload: bytes) -> Optional[Telemetry]:
    if len(payload) != TELEM_LEN:
        return None
    st, tick, depth, ax, ay, az, gx, gy, gz = struct.unpack(TELEM_FMT, payload)
    return Telemetry(st, tick, depth, (ax, ay, az), (gx, gy, gz))
