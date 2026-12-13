"""Read-only client for exporting the five boards' current Flash images."""
from __future__ import annotations

from dataclasses import dataclass
from enum import IntEnum
import secrets
import struct
import time
from typing import Callable

from protocol import Frame, MessageType, StreamParser, Target, encode_frame

_HELLO_ACK = struct.Struct("<IIBB")
_HELLO_TIMEOUT_ATTEMPTS = 3
_HELLO_RETRY_DELAY_S = 0.05
_HELLO_RECOVERY_WINDOW_S = 8.0
_SLOT_REQ = struct.Struct("<B")
_LIBRARY_META = struct.Struct("<BBBBIIIIIH")
_LIBRARY_CHUNK_REQ = struct.Struct("<BHH")
_LIBRARY_CHUNK_HEAD = struct.Struct("<BHH")
_RUNTIME_META = struct.Struct("<BBBBBBBBIIIIIH2x")
_RUNTIME_CHUNK_REQ = struct.Struct("<HH")
_RUNTIME_CHUNK_HEAD = struct.Struct("<HH")

CAP_READ = 1 << 0
CAP_LIBRARY_RUNTIME_SPLIT = 1 << 2
REQUIRED_CAPABILITIES = CAP_READ | CAP_LIBRARY_RUNTIME_SPLIT
RUNTIME_REPAIR_DEFAULTS = 1 << 0
RUNTIME_REPAIR_ALLOWED = RUNTIME_REPAIR_DEFAULTS


class LibraryEntryState(IntEnum):
    EMPTY = 0
    VALID = 1
    INVALID = 2


class LibrarySlotState(IntEnum):
    EMPTY = 0
    COMPLETE = 1
    PARTIAL = 2
    INVALID = 3


@dataclass(frozen=True)
class LibrarySlotMeta:
    core_id: int
    slot: int
    state: LibraryEntryState
    reserved: int
    flash_version: int
    generation: int
    blob_crc: int
    transaction_id: int
    schema_hash: int
    blob_bytes: int

    @property
    def valid(self) -> bool:
        return self.state == LibraryEntryState.VALID


@dataclass(frozen=True)
class LibrarySlotBlob:
    meta: LibrarySlotMeta
    data: bytes


@dataclass(frozen=True)
class RuntimeMeta:
    core_id: int
    valid: bool
    bank: int
    dirty: bool
    flash_version: int
    generation: int
    blob_crc: int
    schema_hash: int
    blob_bytes: int
    repair_flags: int = 0
    source_slot: int = 0
    transaction_id: int = 0

    @property
    def flash_crc(self) -> int:
        return self.blob_crc

    @property
    def repaired_defaults(self) -> bool:
        return bool(self.repair_flags & RUNTIME_REPAIR_DEFAULTS)


@dataclass(frozen=True)
class RuntimeBlob:
    meta: RuntimeMeta
    data: bytes


@dataclass(frozen=True)
class SystemSnapshot:
    library: dict[tuple[int, int], LibrarySlotBlob]
    runtime: dict[int, RuntimeBlob]
    library_errors: dict[int, list[dict]]
    runtime_errors: list[dict]


def classify_library_slot(
        metas: dict[tuple[int, int], LibrarySlotMeta], slot: int
        ) -> LibrarySlotState:
    entries = [metas.get((core_id, slot)) for core_id in range(5)]
    if any(entry is None for entry in entries):
        return LibrarySlotState.INVALID
    states = [entry.state for entry in entries if entry is not None]
    if any(state == LibraryEntryState.INVALID for state in states):
        return LibrarySlotState.INVALID
    valid = states.count(LibraryEntryState.VALID)
    if valid == 5:
        identities = {entry.transaction_id for entry in entries
                      if entry is not None}
        return (LibrarySlotState.COMPLETE
                if len(identities) == 1
                and 0 not in identities and 0xFFFFFFFF not in identities
                else LibrarySlotState.INVALID)
    if valid == 0 and all(state == LibraryEntryState.EMPTY for state in states):
        return LibrarySlotState.EMPTY
    return LibrarySlotState.PARTIAL


class GatewayError(RuntimeError):
    def __init__(self, message: str, *, core_id: int | None = None) -> None:
        self.core_id = core_id
        super().__init__(f"Core{core_id}: {message}" if core_id is not None else message)


class GatewayTimeout(GatewayError):
    """The expected serial response was not observed before the deadline."""


def require_runtime_saved(metas: dict[int, RuntimeMeta]) -> None:
    for core_id in range(5):
        meta = metas.get(core_id)
        if meta is None:
            raise GatewayError("运行Flash元数据缺失", core_id=core_id)
        if not meta.valid:
            raise GatewayError("运行Flash无效", core_id=core_id)


def _decode_gateway_error(payload: bytes) -> GatewayError:
    if len(payload) >= 7 and payload[:2] == b"E2":
        core, _reserved, _phase, _code, text_length = struct.unpack_from("<BBBBB", payload, 2)
        if len(payload) == 7 + text_length and (core == 0xFF or core < 5):
            text = payload[7:].decode("utf-8", errors="replace")
            return GatewayError(text or "板端拒绝读取",
                                core_id=None if core == 0xFF else core)
    return GatewayError(payload.decode("utf-8", errors="replace") or "板端拒绝读取")


class GatewayClient:
    def __init__(self, port, timeout_s: float = 1.0, *,
                 hello_recovery_s: float = _HELLO_RECOVERY_WINDOW_S) -> None:
        self.port = port
        self.timeout_s = timeout_s
        self.parser = StreamParser()
        self.session = secrets.randbits(32) or 1
        self.sequence = 0
        self.gateway_boot = 0
        self.target_mask = 0
        self.capabilities = 0
        self.hello_recovery_s = hello_recovery_s

    def _next_sequence(self) -> int:
        self.sequence = (self.sequence + 1) & 0xFFFFFFFF or 1
        return self.sequence

    def request(self, message_type: MessageType, target: int,
                expected: MessageType, payload: bytes = b"", *,
                sequence: int | None = None) -> Frame:
        sequence = self._next_sequence() if sequence is None else sequence
        self.port.write(encode_frame(Frame(
            message_type, int(target), self.session, sequence, payload=payload)))
        deadline = time.monotonic() + self.timeout_s
        while time.monotonic() < deadline:
            data = self.port.read(getattr(self.port, "in_waiting", 0) or 1)
            for frame in self.parser.feed(data):
                if frame.session != self.session or frame.sequence != sequence:
                    continue
                if frame.target != int(target):
                    raise GatewayError("响应target与请求不一致")
                if frame.message_type == MessageType.ERROR:
                    error = _decode_gateway_error(frame.payload)
                    if error.core_id is None and int(target) != int(Target.GATEWAY):
                        raise GatewayError(str(error), core_id=int(target)) from error
                    raise error
                if frame.message_type == expected:
                    return frame
        raise GatewayTimeout(f"等待{expected.name}超时")

    def hello(self) -> None:
        parser_errors_before = self.parser.error_count
        timeout_attempts = 0
        recovery_deadline = time.monotonic() + self.hello_recovery_s
        first_boot = 0
        while True:
            try:
                frame = self.request(
                    MessageType.HELLO, Target.GATEWAY, MessageType.HELLO_ACK,
                    struct.pack("<I", self.session))
            except GatewayTimeout as exc:
                timeout_attempts += 1
                if timeout_attempts == _HELLO_TIMEOUT_ATTEMPTS:
                    delta = self.parser.error_count - parser_errors_before
                    raise GatewayTimeout(
                        f"等待HELLO_ACK超时，已尝试{timeout_attempts}次，解析错误增量={delta}") from exc
                time.sleep(_HELLO_RETRY_DELAY_S)
                continue
            if len(frame.payload) != _HELLO_ACK.size:
                raise GatewayError("HELLO_ACK长度错误")
            boot, capabilities, available, mask = _HELLO_ACK.unpack(frame.payload)
            if boot == 0 or available not in (0, 1):
                raise GatewayError("HELLO_ACK身份字段非法")
            if first_boot == 0:
                first_boot = boot
            elif boot != first_boot:
                raise GatewayError("HELLO恢复期间网关boot发生变化")
            self.gateway_boot = boot
            self.capabilities = capabilities
            self.target_mask = mask
            if capabilities & REQUIRED_CAPABILITIES != REQUIRED_CAPABILITIES:
                raise GatewayError(
                    "固件不支持参数库及运行Flash只读导出，"
                    f"capabilities=0x{capabilities:08X}")
            if available and mask == 0x1F:
                break
            if time.monotonic() >= recovery_deadline:
                raise GatewayError(f"五核未全部在线，mask=0x{mask:02X}")
            time.sleep(_HELLO_RETRY_DELAY_S)
        targets = self.request(
            MessageType.ENUM_TARGETS, Target.GATEWAY, MessageType.TARGETS)
        if targets.payload != b"\x1f":
            raise GatewayError("五核枚举结果不完整")

    def read_runtime_meta(self, core_id: int) -> RuntimeMeta:
        frame = self.request(
            MessageType.READ_RUNTIME_META, core_id, MessageType.RUNTIME_META)
        if len(frame.payload) != _RUNTIME_META.size:
            raise GatewayError("运行Flash META长度错误", core_id=core_id)
        values = _RUNTIME_META.unpack(frame.payload)
        if (values[0] != core_id or values[1] not in (0, 1) or
                values[4] not in (0, 1)):
            raise GatewayError("运行Flash META身份或布尔字段非法", core_id=core_id)
        if values[1] and values[2] not in (0, 1):
            raise GatewayError("运行Flash bank非法", core_id=core_id)
        if (values[3] != 0 or values[5] not in range(0, 6) or
                values[6] & ~RUNTIME_REPAIR_ALLOWED or values[7] != 0):
            raise GatewayError("运行Flash META来源或保留字段非法", core_id=core_id)
        return RuntimeMeta(
            core_id=values[0], valid=bool(values[1]), bank=values[2],
            dirty=bool(values[4]), repair_flags=values[6],
            flash_version=values[8], generation=values[9],
            blob_crc=values[10], schema_hash=values[12],
            blob_bytes=values[13], source_slot=values[5],
            transaction_id=values[11])

    def read_library_meta(self, core_id: int, slot: int) -> LibrarySlotMeta:
        if slot not in range(1, 6):
            raise GatewayError("库槽号必须为1～5", core_id=core_id)
        frame = self.request(
            MessageType.READ_META, core_id, MessageType.META,
            _SLOT_REQ.pack(slot))
        if len(frame.payload) != _LIBRARY_META.size:
            raise GatewayError("库槽META长度错误", core_id=core_id)
        values = _LIBRARY_META.unpack(frame.payload)
        try:
            state = LibraryEntryState(values[2])
        except ValueError as exc:
            raise GatewayError("库槽状态非法", core_id=core_id) from exc
        if (values[0] != core_id or values[1] != slot or values[3] != 0):
            raise GatewayError("库槽META身份或保留字段非法", core_id=core_id)
        return LibrarySlotMeta(
            core_id=values[0], slot=values[1], state=state,
            reserved=values[3], flash_version=values[4],
            generation=values[5], blob_crc=values[6],
            transaction_id=values[7], schema_hash=values[8],
            blob_bytes=values[9])

    def read_library_blob(self, meta: LibrarySlotMeta,
                          chunk_size: int = 192) -> LibrarySlotBlob:
        if not meta.valid:
            return LibrarySlotBlob(meta, b"")
        output = bytearray()
        while len(output) < meta.blob_bytes:
            length = min(chunk_size, meta.blob_bytes - len(output))
            frame = self.request(
                MessageType.READ_CHUNK, meta.core_id, MessageType.CHUNK,
                _LIBRARY_CHUNK_REQ.pack(meta.slot, len(output), length))
            if len(frame.payload) < _LIBRARY_CHUNK_HEAD.size:
                raise GatewayError("库槽CHUNK过短", core_id=meta.core_id)
            slot, offset, total = _LIBRARY_CHUNK_HEAD.unpack_from(frame.payload)
            data = frame.payload[_LIBRARY_CHUNK_HEAD.size:]
            if (slot != meta.slot or offset != len(output) or
                    total != meta.blob_bytes or len(data) != length):
                raise GatewayError("库槽CHUNK身份错误", core_id=meta.core_id)
            output.extend(data)
        return LibrarySlotBlob(meta, bytes(output))

    def read_runtime_blob(self, meta: RuntimeMeta,
                          chunk_size: int = 192) -> RuntimeBlob:
        if not meta.valid:
            return RuntimeBlob(meta, b"")
        output = bytearray()
        while len(output) < meta.blob_bytes:
            length = min(chunk_size, meta.blob_bytes - len(output))
            frame = self.request(
                MessageType.READ_RUNTIME_CHUNK, meta.core_id,
                MessageType.RUNTIME_CHUNK,
                _RUNTIME_CHUNK_REQ.pack(len(output), length))
            if len(frame.payload) < _RUNTIME_CHUNK_HEAD.size:
                raise GatewayError("运行Flash CHUNK过短", core_id=meta.core_id)
            offset, total = _RUNTIME_CHUNK_HEAD.unpack_from(frame.payload)
            data = frame.payload[_RUNTIME_CHUNK_HEAD.size:]
            if offset != len(output) or total != meta.blob_bytes or len(data) != length:
                raise GatewayError("运行Flash CHUNK身份错误", core_id=meta.core_id)
            output.extend(data)
        return RuntimeBlob(meta, bytes(output))

    def read_runtime_metas(self) -> dict[int, RuntimeMeta]:
        return {core_id: self.read_runtime_meta(core_id) for core_id in range(5)}

    def read_library_slot(self, slot: int,
                          progress: Callable[[int, int], None] | None = None
                          ) -> tuple[dict[tuple[int, int], LibrarySlotBlob],
                                     list[dict]]:
        blobs: dict[tuple[int, int], LibrarySlotBlob] = {}
        diagnostics: list[dict] = []
        before: dict[int, LibrarySlotMeta] = {}
        for core_id in range(5):
            try:
                before[core_id] = self.read_library_meta(core_id, slot)
            except GatewayError as exc:
                diagnostics.append({"core_id": core_id, "error": str(exc)})
        if diagnostics:
            return blobs, diagnostics
        for core_id in range(5):
            meta = before[core_id]
            try:
                blobs[(core_id, slot)] = self.read_library_blob(meta)
            except GatewayError as exc:
                diagnostics.append({"core_id": core_id, "error": str(exc)})
            if progress is not None:
                progress(core_id + 1, 5)
        if diagnostics:
            return blobs, diagnostics
        after: dict[int, LibrarySlotMeta] = {}
        for core_id in range(5):
            try:
                after[core_id] = self.read_library_meta(core_id, slot)
            except GatewayError as exc:
                diagnostics.append({"core_id": core_id, "error": str(exc)})
        if diagnostics:
            return blobs, diagnostics
        if after != before:
            diagnostics.append({"core_id": None,
                                "error": "读取期间库槽身份发生变化"})
        return blobs, diagnostics

    def read_snapshot(self,
                      progress: Callable[[int, int], None] | None = None
                      ) -> SystemSnapshot:
        library: dict[tuple[int, int], LibrarySlotBlob] = {}
        self.library_diagnostics: dict[int, list[dict]] = {}
        completed = 0
        for slot in range(1, 6):
            slot_blobs, errors = self.read_library_slot(slot)
            library.update(slot_blobs)
            if errors:
                self.library_diagnostics[slot] = errors
            completed += 5
            if progress is not None:
                progress(completed, 30)
        runtime_errors: list[dict] = []
        before: dict[int, RuntimeMeta] = {}
        for core_id in range(5):
            try:
                meta = self.read_runtime_meta(core_id)
                if not meta.valid:
                    raise GatewayError("运行Flash无效", core_id=core_id)
                before[core_id] = meta
            except GatewayError as exc:
                runtime_errors.append({"core_id": core_id, "error": str(exc)})
        runtime: dict[int, RuntimeBlob] = {}
        for core_id in range(5):
            if core_id in before:
                try:
                    runtime[core_id] = self.read_runtime_blob(before[core_id])
                except GatewayError as exc:
                    runtime_errors.append({"core_id": core_id,
                                           "error": str(exc)})
            if progress is not None:
                progress(completed + core_id + 1, 30)
        for core_id in list(runtime):
            try:
                after = self.read_runtime_meta(core_id)
                if after != before[core_id]:
                    raise GatewayError("读取期间运行Flash身份发生变化",
                                       core_id=core_id)
            except GatewayError as exc:
                runtime.pop(core_id, None)
                runtime_errors.append({"core_id": core_id, "error": str(exc)})
        return SystemSnapshot(library, runtime, self.library_diagnostics,
                              runtime_errors)
