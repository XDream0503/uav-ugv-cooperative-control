"""core1 <-> core2 RS-485 链路层（chassisLink / THVD1450）协议解析与构造。

与板端单一真相源同源（不可擅改，改板端协议须同步本文件）：
  帧:   0x7A | len | payload[len] | checksum | 0x55
        checksum = len XOR payload 各字节（初值=len）
  载荷(payload[0]=类型):
    MSG_COMMAND(0x02)     core1->core2, 规范15B；兼容14B缺省sysByte=0、16B忽略扩展尾字节
    MSG_TELEMETRY(0x01)   core2->core1, 14B: type + vx/vy/yawRate(3×f32) + status(bit4=模式2LoRa缓降请求, bit5=姿态故障)
    MSG_LORA_MOTION(0x03) core2->core1, 规范14B；flags bit0=请求、bit1=姿态故障；兼容13B缺省flags=0

来源：core1/core2 comm/chassisLinkProtocol.h + THVD1450_protocol.c/h。波特率 115200 8N1。
"""

from __future__ import annotations

import struct
from dataclasses import dataclass, field

FRAME_HEAD = 0x7A
FRAME_TAIL = 0x55
PAYLOAD_MAX = 16

# 消息类型（payload[0]）
MSG_TELEMETRY = 0x01  # core2 -> core1
MSG_COMMAND = 0x02  # core1 -> core2
MSG_LORA_MOTION = 0x03  # core2 -> core1

MSG_NAMES = {
    MSG_TELEMETRY: "TELEMETRY(core2->core1)",
    MSG_COMMAND: "COMMAND(core1->core2)",
    MSG_LORA_MOTION: "LORA_MOTION(core2->core1)",
}

# MSG_COMMAND 的 cmd 字节位（chassisLink.h）
CMD_BITS = [
    ("ESTOP", 0x01),
    ("ENABLE", 0x02),
    ("LAUNCH", 0x08),
    ("CORE0_ALIVE", 0x10),
]

# MSG_TELEMETRY 的 status 字节位
STATUS_BITS = [
    ("ENABLED", 0x01),
    ("LINK_OK", 0x02),
    ("ESTOP", 0x04),
    ("LAUNCHED", 0x08),
    ("MODE2_LORA_LAND_REQ", 0x10),
    ("ATTITUDE_FAULT", 0x20),
]

# sysByte：bit0=控制源(1=LoRa/0=485)，bit1-3=蜂鸣码
SYS_SOURCE_LORA = 0x01
SYS_BUZZER_SHIFT = 1
SYS_BUZZER_MASK = 0x07


def checksum(payload: bytes) -> int:
    """checksum = len XOR payload 各字节（初值=len），与板端 THVD1450ProtocolChecksum 一致。"""
    value = len(payload) & 0xFF
    for item in payload:
        value ^= item
    return value & 0xFF


def encode_frame(payload: bytes) -> bytes:
    """payload -> 完整帧字节（含 head/len/checksum/tail）。"""
    if len(payload) > PAYLOAD_MAX:
        raise ValueError(f"payload too long: {len(payload)} > {PAYLOAD_MAX}")
    return bytes([FRAME_HEAD, len(payload)]) + payload + bytes([checksum(payload), FRAME_TAIL])


def _decode_bits(value: int, bits: list[tuple[str, int]]) -> list[str]:
    return [name for name, mask in bits if value & mask]


def build_command(vx: float, vy: float, wz: float, cmd: int, sys_byte: int) -> bytes:
    """构造 MSG_COMMAND payload（PC 扮 core1 主，发给 core2）。"""
    return bytes([MSG_COMMAND]) + struct.pack("<fff", vx, vy, wz) + bytes([cmd & 0xFF, sys_byte & 0xFF])


def build_telemetry(vx: float, vy: float, yaw_rate: float, status: int) -> bytes:
    """构造 MSG_TELEMETRY payload（PC 扮 core2 从，应答 core1）。"""
    return bytes([MSG_TELEMETRY]) + struct.pack("<fff", vx, vy, yaw_rate) + bytes([status & 0xFF])


def build_lora_motion(vx: float, vy: float, wz: float, flags: int) -> bytes:
    """构造 MSG_LORA_MOTION payload（PC 扮 core2 从，模式3 应答）。"""
    return bytes([MSG_LORA_MOTION]) + struct.pack("<fff", vx, vy, wz) + bytes([flags & 0xFF])


@dataclass(frozen=True)
class DecodedFrame:
    """解码后的一帧（供 GUI 显示）。"""

    msg_type: int
    name: str
    payload: bytes
    fields: dict[str, object] = field(default_factory=dict)

    @property
    def is_from_core1(self) -> bool:
        return self.msg_type == MSG_COMMAND

    @property
    def is_from_core2(self) -> bool:
        return self.msg_type in (MSG_TELEMETRY, MSG_LORA_MOTION)

    def summary(self) -> str:
        parts = [f"{k}={v}" for k, v in self.fields.items()]
        return " ".join(parts)


def decode_payload(payload: bytes) -> DecodedFrame:
    """按 payload[0] 类型解码字段；未知/越界类型也返回（fields 标 raw）。"""
    if not payload:
        return DecodedFrame(0, "EMPTY", payload, {"raw": ""})

    msg_type = payload[0]
    name = MSG_NAMES.get(msg_type, f"UNKNOWN(0x{msg_type:02X})")

    if msg_type == MSG_COMMAND and len(payload) >= 14:
        vx, vy, wz = struct.unpack("<fff", payload[1:13])
        cmd = payload[13]
        sys_byte = payload[14] if len(payload) >= 15 else 0
        source = "LoRa" if (sys_byte & SYS_SOURCE_LORA) else "485"
        buzzer = (sys_byte >> SYS_BUZZER_SHIFT) & SYS_BUZZER_MASK
        fields = {
            "vx": round(vx, 4),
            "vy": round(vy, 4),
            "wz": round(wz, 4),
            "cmd": f"0x{cmd:02X}[" + "|".join(_decode_bits(cmd, CMD_BITS)) + "]",
            "src": source,
            "buz": buzzer,
        }
        return DecodedFrame(msg_type, name, payload, fields)

    if msg_type == MSG_TELEMETRY and len(payload) >= 14:
        vx, vy, yaw = struct.unpack("<fff", payload[1:13])
        status = payload[13]
        fields = {
            "vx": round(vx, 4),
            "vy": round(vy, 4),
            "yawRate": round(yaw, 4),
            "status": f"0x{status:02X}[" + "|".join(_decode_bits(status, STATUS_BITS)) + "]",
        }
        return DecodedFrame(msg_type, name, payload, fields)

    if msg_type == MSG_LORA_MOTION and len(payload) >= 13:
        vx, vy, wz = struct.unpack("<fff", payload[1:13])
        flags = payload[13] if len(payload) >= 14 else 0
        fields = {
            "vx": round(vx, 4),
            "vy": round(vy, 4),
            "wz": round(wz, 4),
            "flags": f"0x{flags:02X}",
            "s3s4Req": 1 if (flags & 0x01) else 0,
            "attitudeFault": 1 if (flags & 0x02) else 0,
        }
        return DecodedFrame(msg_type, name, payload, fields)

    return DecodedFrame(msg_type, name, payload, {"raw": payload.hex(" ")})


class FrameParser:
    """字节流增量帧解析器（镜像板端 THVD1450ProtocolInputByte 状态机，供 GUI 接收线程喂字节）。"""

    _WAIT_HEAD = 0
    _WAIT_LEN = 1
    _WAIT_PAYLOAD = 2
    _WAIT_CKSUM = 3
    _WAIT_TAIL = 4

    def __init__(self) -> None:
        self._state = self._WAIT_HEAD
        self._length = 0
        self._buf = bytearray()
        self._cksum = 0
        # 计数（供 GUI 统计）
        self.checksum_errors = 0
        self.tail_errors = 0
        self.length_errors = 0

    def feed(self, data: bytes) -> list[bytes]:
        """喂入若干字节，返回本次解析出的完整 payload 列表。"""
        frames: list[bytes] = []
        for byte in data:
            payload = self._feed_byte(byte)
            if payload is not None:
                frames.append(payload)
        return frames

    def _feed_byte(self, byte: int) -> bytes | None:
        if self._state == self._WAIT_HEAD:
            if byte == FRAME_HEAD:
                self._state = self._WAIT_LEN
            return None

        if self._state == self._WAIT_LEN:
            if byte > PAYLOAD_MAX:
                self.length_errors += 1
                self._reset()
                return None
            self._length = byte
            self._cksum = byte
            self._buf = bytearray()
            self._state = self._WAIT_CKSUM if byte == 0 else self._WAIT_PAYLOAD
            return None

        if self._state == self._WAIT_PAYLOAD:
            self._buf.append(byte)
            self._cksum ^= byte
            if len(self._buf) >= self._length:
                self._state = self._WAIT_CKSUM
            return None

        if self._state == self._WAIT_CKSUM:
            if byte != self._cksum:
                self.checksum_errors += 1
                self._restart_or_reset(byte)
                return None
            self._state = self._WAIT_TAIL
            return None

        if self._state == self._WAIT_TAIL:
            if byte == FRAME_TAIL:
                payload = bytes(self._buf)
                self._reset()
                return payload
            self.tail_errors += 1
            self._restart_or_reset(byte)
            return None

        self._reset()
        return None

    def _restart_or_reset(self, byte: int) -> None:
        # 与板端一致：错误字节若恰为 HEAD，则当作新帧起点重新对齐。
        if byte == FRAME_HEAD:
            self._reset()
            self._state = self._WAIT_LEN
        else:
            self._reset()

    def _reset(self) -> None:
        self._state = self._WAIT_HEAD
        self._length = 0
        self._buf = bytearray()
        self._cksum = 0
