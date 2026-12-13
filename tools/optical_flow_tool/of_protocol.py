"""优象 UPixels 光流模块数据帧解析（LC302 系列，14 字节定长帧）。

帧格式（小端）：
  [0]  帧头  0xFE
  [1]  载荷长度 0x0A (=10)
  [2:4]  flow_x  int16  X 方向光流积分（运动期间累积，无符号方向由硬件定）
  [4:6]  flow_y  int16  Y 方向光流积分
  [6:8]  dt_us   uint16 积分时长（微秒）
  [8:10] dist_mm uint16 对地距离（mm，无 ToF 时为固定占位如 999）
  [10]   valid   uint8  0xF5=数据有效 / 0x00=无效（质量不足/静止）
  [11]   version uint8
  [12]   checksum uint8 = XOR of bytes[2:12]
  [13]   帧尾  0x55

本模块为纯 Python，无硬件依赖，可直接 `python of_protocol.py` 跑自测。
"""
from __future__ import annotations

from dataclasses import dataclass

FRAME_HEAD = 0xFE
FRAME_TAIL = 0x55
FRAME_LEN_FIELD = 0x0A
FRAME_SIZE = 14
VALID_FLAG = 0xF5


@dataclass(frozen=True)
class FlowFrame:
    """一帧解析后的光流数据。"""

    flow_x: int
    flow_y: int
    dt_us: int
    dist_mm: int
    valid: bool
    valid_raw: int
    version: int
    raw: bytes

    @property
    def sensor_fps(self) -> float:
        """由积分时长推算的瞬时帧率（Hz）。dt 为 0 时返回 0。"""
        return 1_000_000.0 / self.dt_us if self.dt_us > 0 else 0.0


def _u16(lo: int, hi: int) -> int:
    return lo | (hi << 8)


def _i16(lo: int, hi: int) -> int:
    v = _u16(lo, hi)
    return v - 0x10000 if v >= 0x8000 else v


def checksum(payload10: bytes) -> int:
    """对 10 字节载荷（bytes[2:12]）做异或校验。"""
    cs = 0
    for b in payload10:
        cs ^= b
    return cs & 0xFF


def parse_frame(buf: bytes) -> FlowFrame | None:
    """解析单个 14 字节帧。校验失败返回 None。"""
    if len(buf) != FRAME_SIZE:
        return None
    if buf[0] != FRAME_HEAD or buf[1] != FRAME_LEN_FIELD or buf[13] != FRAME_TAIL:
        return None
    payload = buf[2:12]
    if checksum(payload) != buf[12]:
        return None
    valid_raw = buf[10]
    return FlowFrame(
        flow_x=_i16(buf[2], buf[3]),
        flow_y=_i16(buf[4], buf[5]),
        dt_us=_u16(buf[6], buf[7]),
        dist_mm=_u16(buf[8], buf[9]),
        valid=(valid_raw == VALID_FLAG),
        valid_raw=valid_raw,
        version=buf[11],
        raw=bytes(buf),
    )


class FlowFrameParser:
    """流式字节解析器：喂入任意分片字节，吐出完整帧。

    自动在字节流中同步帧头 0xFE，校验长度域 / 帧尾 / 异或校验和；
    校验失败时丢弃 1 字节重新同步，计入 error_count。
    """

    def __init__(self, max_buffer: int = 4096) -> None:
        self._buf = bytearray()
        self._max_buffer = max_buffer
        self.frame_count = 0
        self.error_count = 0

    def feed(self, data: bytes) -> list[FlowFrame]:
        frames: list[FlowFrame] = []
        self._buf.extend(data)
        if len(self._buf) > self._max_buffer:
            # 防御：异常情况下缓冲区无限增长
            del self._buf[: len(self._buf) - self._max_buffer]
        while True:
            # 同步帧头
            head = self._buf.find(FRAME_HEAD)
            if head < 0:
                self._buf.clear()
                break
            if head > 0:
                del self._buf[:head]
            if len(self._buf) < FRAME_SIZE:
                break
            candidate = bytes(self._buf[:FRAME_SIZE])
            frame = parse_frame(candidate)
            if frame is not None:
                self.frame_count += 1
                frames.append(frame)
                del self._buf[:FRAME_SIZE]
            else:
                # 当前 0xFE 不是真帧头，丢 1 字节重新同步
                self.error_count += 1
                del self._buf[:1]
        return frames


# ---- 自测：用用户提供的真实 rawData 验证解析 ----
_SAMPLE_LOG = """
FE 0A D3 FF 70 00 40 51 E7 03 F5 00 5C 55
FE 0A 79 00 A9 FF 40 51 E7 03 F5 00 2F 55
FE 0A ED 00 DD FE 40 51 E7 03 F5 00 CE 55
FE 0A 00 00 00 00 40 51 E7 03 00 00 F5 55
FE 0A 08 FD D8 00 40 51 E7 03 F5 00 2D 55
FE 0A 98 FF 2B 00 40 51 E7 03 F5 00 4C 55
FE 0A 23 FF 78 FF 40 51 E7 03 F5 00 5B 55
FE 0A F0 FF 9C FF 40 51 E7 03 F5 00 6C 55
"""


def _selftest() -> None:
    lines = [ln.strip() for ln in _SAMPLE_LOG.strip().splitlines() if ln.strip()]
    raw = bytes(int(tok, 16) for ln in lines for tok in ln.split())
    parser = FlowFrameParser()
    frames = parser.feed(raw)
    assert parser.error_count == 0, f"意外校验错误: {parser.error_count}"
    assert len(frames) == len(lines), f"帧数不符: {len(frames)} != {len(lines)}"
    f0 = frames[0]
    assert (f0.flow_x, f0.flow_y) == (-45, 112), f0
    assert f0.dt_us == 20800 and f0.dist_mm == 999 and f0.valid
    assert not frames[3].valid and frames[3].flow_x == 0
    last = frames[-1]
    assert (last.flow_x, last.flow_y) == (-16, -100), last
    print(f"自测通过：{len(frames)} 帧全部解析，0 校验错误")
    for i, f in enumerate(frames):
        print(
            f"  [{i}] flow=({f.flow_x:+5d},{f.flow_y:+5d}) "
            f"dt={f.dt_us}us ({f.sensor_fps:5.1f}Hz) "
            f"dist={f.dist_mm}mm valid={f.valid}"
        )


if __name__ == "__main__":
    _selftest()
