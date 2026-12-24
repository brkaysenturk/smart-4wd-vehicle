"""ESP-NOW 11-byte paket protokolu (esp32/common/espnow_protocol.h eslenigi)."""

from dataclasses import dataclass
from enum import IntEnum
import struct

ESPNOW_PACKET_MAGIC = 0xA5
ESPNOW_FLAG_CALIBRATED = 0x01
ESPNOW_FLAG_AUTO_RUNNING = 0x02
ESPNOW_FLAG_PARK_LEFT = 0x04
ESPNOW_FLAG_PARK_RUNNING = 0x08
_STRUCT_FMT = "<BHBBhhBB"


class DriveMode(IntEnum):
    MODE_1_CRUISE = 1
    MODE_2_JOYSTICK = 2
    MODE_3_AUTONOMOUS = 3
    MODE_4_PARALLEL_PARK = 4


def _crc8(data: bytes) -> int:
    crc = 0x5A
    for b in data:
        crc ^= b
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0x07) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


@dataclass
class EspNowControlPacket:
    seq_num: int
    mode: DriveMode
    cruise_speed_pct: int
    pitch_deg: float
    roll_deg: float
    flags: int = ESPNOW_FLAG_CALIBRATED

    def pack(self) -> bytes:
        pitch_c = max(-90.0, min(90.0, self.pitch_deg))
        roll_c = max(-90.0, min(90.0, self.roll_deg))
        pitch_x10 = int(round(pitch_c * 10.0))
        roll_x10 = int(round(roll_c * 10.0))
        body = struct.pack(
            "<BHBBhhB",
            ESPNOW_PACKET_MAGIC,
            self.seq_num & 0xFFFF,
            int(self.mode),
            int(self.cruise_speed_pct),
            pitch_x10,
            roll_x10,
            self.flags & 0xFF,
        )
        return body + bytes([_crc8(body)])

    @classmethod
    def unpack(cls, raw: bytes) -> "EspNowControlPacket":
        if len(raw) != struct.calcsize(_STRUCT_FMT):
            raise ValueError("Gecersiz ESP-NOW paket boyutu")
        magic, seq, mode_val, spd, p10, r10, flags, chk = struct.unpack(_STRUCT_FMT, raw)
        if magic != ESPNOW_PACKET_MAGIC:
            raise ValueError("Gecersiz magic bayti")
        if chk != _crc8(raw[:-1]):
            raise ValueError("Checksum hatasi")
        if mode_val < 1 or mode_val > 4 or spd > 100:
            raise ValueError("Gecersiz mod veya hiz alani")
        return cls(
            seq_num=seq,
            mode=DriveMode(mode_val),
            cruise_speed_pct=spd,
            pitch_deg=p10 * 0.1,
            roll_deg=r10 * 0.1,
            flags=flags,
        )
