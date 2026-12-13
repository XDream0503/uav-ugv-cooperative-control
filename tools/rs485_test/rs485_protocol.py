import math
import struct
import time
from typing import Optional

import serial

FRAME_HEAD = 0x7A
FRAME_TAIL = 0x55
PAYLOAD_MAX = 16
FLOAT_COUNT_MAX = PAYLOAD_MAX // 4


def checksum(payload: bytes) -> int:
    value = len(payload)
    for item in payload:
        value ^= item
    return value & 0xFF


def encode_frame(payload: bytes) -> bytes:
    if len(payload) > PAYLOAD_MAX:
        raise ValueError(f"payload too long: {len(payload)} > {PAYLOAD_MAX}")
    return bytes([FRAME_HEAD, len(payload)]) + payload + bytes([checksum(payload), FRAME_TAIL])


def read_exact(port: serial.Serial, length: int, deadline: float) -> Optional[bytes]:
    data = bytearray()
    while len(data) < length and time.monotonic() < deadline:
        chunk = port.read(length - len(data))
        if chunk:
            data.extend(chunk)
    if len(data) != length:
        return None
    return bytes(data)


def read_frame(port: serial.Serial, timeout_s: float) -> Optional[bytes]:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        head = read_exact(port, 1, deadline)
        if head is None:
            return None
        if head[0] != FRAME_HEAD:
            continue

        length_raw = read_exact(port, 1, deadline)
        if length_raw is None:
            return None
        length = length_raw[0]
        if length > PAYLOAD_MAX:
            continue

        payload = read_exact(port, length, deadline)
        tail = read_exact(port, 2, deadline)
        if payload is None or tail is None:
            return None
        if tail[0] != checksum(payload) or tail[1] != FRAME_TAIL:
            continue
        return payload
    return None


def build_hex_payload(text: str) -> bytes:
    normalized = "".join(text.split())
    try:
        payload = bytes.fromhex(normalized)
    except ValueError as exc:
        raise ValueError("hex payload must contain only hexadecimal bytes") from exc
    if len(payload) > PAYLOAD_MAX:
        raise ValueError("hex payload exceeds 16 bytes")
    return payload


def build_float_payload(values: list[float]) -> bytes:
    if not 1 <= len(values) <= FLOAT_COUNT_MAX:
        raise ValueError("float payload requires 1 to 4 values")
    if not all(math.isfinite(item) for item in values):
        raise ValueError("float payload values must be finite")
    return struct.pack("<" + "f" * len(values), *values)


def build_u32_payload(value: int) -> bytes:
    if not 0 <= value <= 0xFFFFFFFF:
        raise ValueError("u32 payload must be in range 0..4294967295")
    return struct.pack("<I", value)


def parse_float_values(text: str) -> list[float]:
    parts = [item.strip() for item in text.replace(";", ",").split(",")]
    values = [float(item) for item in parts if item]
    if not 1 <= len(values) <= FLOAT_COUNT_MAX:
        raise ValueError("float payload requires 1 to 4 values")
    if not all(math.isfinite(item) for item in values):
        raise ValueError("float payload values must be finite")
    return values


def describe_payload(payload: bytes) -> str:
    fields = [f"hex={payload.hex()}"]
    if len(payload) == 4:
        fields.append(f"u32={struct.unpack('<I', payload)[0]}")
        fields.append(f"f32={struct.unpack('<f', payload)[0]:.6g}")
    if len(payload) in (4, 8, 12, 16):
        floats = struct.unpack("<" + "f" * (len(payload) // 4), payload)
        fields.append("floats=" + ",".join(f"{item:.6g}" for item in floats))
    return " ".join(fields)
