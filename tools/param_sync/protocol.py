"""Wire codec for the Core1 parameter synchronization gateway."""
from __future__ import annotations

from dataclasses import dataclass
from enum import IntEnum
import struct
import zlib

MAGIC = b"PSYN"
PROTOCOL_MAJOR = 2
PROTOCOL_MINOR = 0
MAX_DECODED_FRAME = 4096
_HEADER = struct.Struct("<4sBBBBIIIH")
_CRC = struct.Struct("<I")


class MessageType(IntEnum):
    HELLO = 1
    HELLO_ACK = 2
    ENUM_TARGETS = 3
    TARGETS = 4
    READ_META = 5
    META = 6
    READ_CHUNK = 7
    CHUNK = 8
    ERROR = 16
    READ_RUNTIME_META = 17
    RUNTIME_META = 18
    READ_RUNTIME_CHUNK = 19
    RUNTIME_CHUNK = 20


class Target(IntEnum):
    CORE0 = 0
    CORE1 = 1
    CORE2 = 2
    CORE3 = 3
    CORE4 = 4
    GATEWAY = 0xFF


@dataclass(frozen=True)
class Frame:
    message_type: MessageType
    target: int
    session: int
    sequence: int
    flags: int = 0
    payload: bytes = b""


def cobs_encode(data: bytes) -> bytes:
    out = bytearray(b"\x00")
    code_index = 0
    code = 1
    for value in data:
        if value == 0:
            out[code_index] = code
            code_index = len(out)
            out.append(0)
            code = 1
        else:
            out.append(value)
            code += 1
            if code == 0xFF:
                out[code_index] = code
                code_index = len(out)
                out.append(0)
                code = 1
    out[code_index] = code
    return bytes(out)


def cobs_decode(data: bytes) -> bytes:
    out = bytearray()
    index = 0
    while index < len(data):
        code = data[index]
        if code == 0:
            raise ValueError("COBS数据中包含零code")
        index += 1
        end = index + code - 1
        if end > len(data):
            raise ValueError("COBS块越界")
        out.extend(data[index:end])
        index = end
        if code != 0xFF and index < len(data):
            out.append(0)
    return bytes(out)


def encode_frame(frame: Frame) -> bytes:
    payload = bytes(frame.payload)
    if len(payload) > MAX_DECODED_FRAME - _HEADER.size - _CRC.size:
        raise ValueError("payload过长")
    raw = _HEADER.pack(
        MAGIC,
        PROTOCOL_MAJOR,
        PROTOCOL_MINOR,
        int(frame.message_type),
        int(frame.target),
        frame.session & 0xFFFFFFFF,
        frame.sequence & 0xFFFFFFFF,
        frame.flags & 0xFFFFFFFF,
        len(payload),
    ) + payload
    raw += _CRC.pack(zlib.crc32(raw) & 0xFFFFFFFF)
    return cobs_encode(raw) + b"\x00"


def decode_frame(encoded: bytes) -> Frame:
    raw = cobs_decode(encoded.rstrip(b"\x00"))
    if len(raw) < _HEADER.size + _CRC.size or len(raw) > MAX_DECODED_FRAME:
        raise ValueError("帧长度非法")
    header = _HEADER.unpack_from(raw)
    magic, major, minor, msg, target, session, sequence, flags, payload_len = header
    if magic != MAGIC or major != PROTOCOL_MAJOR or minor > PROTOCOL_MINOR:
        raise ValueError("协议身份不匹配")
    expected = _HEADER.size + payload_len + _CRC.size
    if len(raw) != expected:
        raise ValueError("payload长度不匹配")
    stored_crc = _CRC.unpack_from(raw, len(raw) - _CRC.size)[0]
    if (zlib.crc32(raw[:-_CRC.size]) & 0xFFFFFFFF) != stored_crc:
        raise ValueError("CRC错误")
    try:
        message_type = MessageType(msg)
    except ValueError as exc:
        raise ValueError(f"未知消息类型 {msg}") from exc
    return Frame(message_type, target, session, sequence, flags,
                 raw[_HEADER.size:-_CRC.size])


class StreamParser:
    """Noise-tolerant COBS frame parser for the shared debug UART."""

    def __init__(self) -> None:
        self._buffer = bytearray()
        self.error_count = 0

    def feed(self, data: bytes) -> list[Frame]:
        self._buffer.extend(data)
        frames: list[Frame] = []
        while True:
            try:
                end = self._buffer.index(0)
            except ValueError:
                if len(self._buffer) > MAX_DECODED_FRAME * 2:
                    del self._buffer[:-MAX_DECODED_FRAME]
                    self.error_count += 1
                break
            candidate = bytes(self._buffer[:end])
            del self._buffer[: end + 1]
            if not candidate:
                continue
            try:
                frames.append(decode_frame(candidate))
            except ValueError:
                self.error_count += 1
        return frames
