"""In-memory read-only gateway used by Python protocol tests."""
from __future__ import annotations

import struct

from client import (CAP_LIBRARY_RUNTIME_SPLIT, CAP_READ, LibrarySlotBlob,
                    RuntimeBlob, RuntimeMeta)
from protocol import Frame, MessageType, StreamParser, Target, encode_frame

_HELLO_ACK = struct.Struct("<IIBB")
_LIBRARY_META = struct.Struct("<BBBBIIIIIH")
_LIBRARY_CHUNK_REQ = struct.Struct("<BHH")
_RUNTIME_META = struct.Struct("<BBBBBBBBIIIIIH2x")
_RUNTIME_CHUNK_REQ = struct.Struct("<HH")


class InMemoryGatewayPort:
    def __init__(self, runtime: dict[int, RuntimeBlob], *,
                 library: dict[tuple[int, int], LibrarySlotBlob] | None = None,
                 target_mask: int = 0x1F,
                 capabilities: int = CAP_READ | CAP_LIBRARY_RUNTIME_SPLIT,
                 boot_generation: int = 1) -> None:
        self.runtime = dict(runtime)
        self.library = dict(library or {})
        self.target_mask = target_mask
        self.available_override: bool | None = None
        self.capabilities = capabilities
        self.boot_generation = boot_generation
        self.parser = StreamParser()
        self.output = bytearray()
        self.requests: list[Frame] = []
        self.drop_response_once: set[MessageType] = set()
        self.closed = False

    def __enter__(self):
        return self

    def __exit__(self, *_args) -> None:
        self.close()

    @property
    def in_waiting(self) -> int:
        return len(self.output)

    def close(self) -> None:
        self.closed = True

    def read(self, size: int = 1) -> bytes:
        if not self.output:
            return b""
        size = max(1, min(size, len(self.output)))
        data = bytes(self.output[:size])
        del self.output[:size]
        return data

    def write(self, data: bytes) -> int:
        for request in self.parser.feed(data):
            self.requests.append(request)
            response = self._handle(request)
            if response.message_type in self.drop_response_once:
                self.drop_response_once.remove(response.message_type)
            else:
                self.output.extend(encode_frame(response))
        return len(data)

    @staticmethod
    def _response(request: Frame, message_type: MessageType,
                  payload: bytes = b"") -> Frame:
        return Frame(message_type, request.target, request.session,
                     request.sequence, payload=payload)

    def _error(self, request: Frame, text: str) -> Frame:
        return self._response(request, MessageType.ERROR, text.encode("utf-8"))

    def _handle(self, request: Frame) -> Frame:
        if request.message_type == MessageType.HELLO:
            available = int(self.target_mask == 0x1F if
                            self.available_override is None else
                            self.available_override)
            return self._response(
                request, MessageType.HELLO_ACK,
                _HELLO_ACK.pack(self.boot_generation, self.capabilities,
                                available, self.target_mask))
        if request.message_type == MessageType.ENUM_TARGETS:
            return self._response(
                request, MessageType.TARGETS, bytes([self.target_mask]))
        if request.target not in self.runtime:
            return self._error(request, "TARGET")
        if request.message_type == MessageType.READ_META:
            if len(request.payload) != 1:
                return self._error(request, "FRAME")
            slot = request.payload[0]
            library_blob = self.library.get((request.target, slot))
            if library_blob is None:
                payload = _LIBRARY_META.pack(
                    request.target, slot, 0, 0, 0, 0, 0, 0, 0, 0)
            else:
                meta = library_blob.meta
                payload = _LIBRARY_META.pack(
                    meta.core_id, meta.slot, int(meta.state), meta.reserved,
                    meta.flash_version, meta.generation, meta.blob_crc,
                    meta.transaction_id, meta.schema_hash, meta.blob_bytes)
            return self._response(request, MessageType.META, payload)
        if request.message_type == MessageType.READ_CHUNK:
            if len(request.payload) != _LIBRARY_CHUNK_REQ.size:
                return self._error(request, "FRAME")
            slot, offset, length = _LIBRARY_CHUNK_REQ.unpack(request.payload)
            library_blob = self.library.get((request.target, slot))
            if (library_blob is None or length == 0 or
                    offset + length > len(library_blob.data)):
                return self._error(request, "RANGE")
            payload = struct.pack("<BHH", slot, offset,
                                  len(library_blob.data)) + \
                library_blob.data[offset:offset + length]
            return self._response(request, MessageType.CHUNK, payload)
        blob = self.runtime[request.target]
        if request.message_type == MessageType.READ_RUNTIME_META:
            meta = blob.meta
            payload = _RUNTIME_META.pack(
                meta.core_id, int(meta.valid), meta.bank, 0,
                int(meta.dirty), meta.source_slot, meta.repair_flags,
                0, meta.flash_version, meta.generation,
                meta.blob_crc, meta.transaction_id, meta.schema_hash,
                meta.blob_bytes)
            return self._response(request, MessageType.RUNTIME_META, payload)
        if request.message_type == MessageType.READ_RUNTIME_CHUNK:
            if len(request.payload) != _RUNTIME_CHUNK_REQ.size:
                return self._error(request, "FRAME")
            offset, length = _RUNTIME_CHUNK_REQ.unpack(request.payload)
            if length == 0 or offset + length > len(blob.data):
                return self._error(request, "RANGE")
            payload = struct.pack("<HH", offset, len(blob.data)) + \
                blob.data[offset:offset + length]
            return self._response(request, MessageType.RUNTIME_CHUNK, payload)
        return self._error(request, "READ_ONLY")
