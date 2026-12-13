"""Parameter schema loading and exact scalar blob conversion."""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import hashlib
import json
import math
import struct
import zlib

from profile import ParameterRecord

_FORMATS = {"u8": "<B", "i8": "<b", "u16": "<H", "i16": "<h",
            "u32": "<I", "i32": "<i", "f32": "<f"}


@dataclass(frozen=True)
class ParameterDefinition:
    param_id: int
    name: str
    value_type: str
    unit: str
    offset: int
    record_class: str
    source: dict | None


@dataclass(frozen=True)
class CoreSchema:
    core_id: int
    flash_version: int
    blob_bytes: int
    flash_magic: int
    crc_offset: int
    schema_hash: int
    parameters: tuple[ParameterDefinition, ...]

    def validate_blob(self, blob: bytes, expected_crc: int | None = None) -> None:
        if len(blob) != self.blob_bytes:
            raise ValueError(f"Core{self.core_id} blob长度错误")
        magic, version, payload_bytes = struct.unpack_from("<III", blob, 0)
        if (magic != self.flash_magic or version != self.flash_version or
                payload_bytes != self.blob_bytes):
            raise ValueError(f"Core{self.core_id} blob头错误")
        stored_crc = struct.unpack_from("<I", blob, self.crc_offset)[0]
        computed_crc = zlib.crc32(blob[:self.crc_offset]) & 0xFFFFFFFF
        if stored_crc != computed_crc or (expected_crc is not None and
                                          stored_crc != expected_crc):
            raise ValueError(f"Core{self.core_id} blob CRC错误")

    def decode(self, blob: bytes, generation: int,
               blob_crc: int) -> list[ParameterRecord]:
        self.validate_blob(blob, blob_crc)
        records: list[ParameterRecord] = []
        for item in self.parameters:
            fmt = _FORMATS[item.value_type]
            size = struct.calcsize(fmt)
            if item.offset < 0 or item.offset + size > len(blob):
                raise ValueError(f"schema偏移越界: {item.name}")
            raw = blob[item.offset:item.offset + size]
            value = struct.unpack(fmt, raw)[0]
            if item.value_type == "f32" and not math.isfinite(value):
                raise ValueError(f"Core{self.core_id} 非有限参数: {item.name}")
            text = format(value, ".9g") if item.value_type == "f32" else str(value)
            records.append(ParameterRecord(
                core_id=self.core_id, param_id=item.param_id, name=item.name,
                record_class=item.record_class, value_type=item.value_type,
                unit=item.unit, value=text,
                raw_hex=raw.hex().upper(), schema_hash=f"0x{self.schema_hash:08X}",
                flash_version=self.flash_version, generation=generation,
                blob_crc=blob_crc))
        return records

    def encode(self, records: list[ParameterRecord]) -> bytes:
        indexed = {(record.core_id, record.param_id): record for record in records}
        expected = {(self.core_id, item.param_id) for item in self.parameters}
        actual = {key for key in indexed if key[0] == self.core_id}
        if actual != expected:
            raise ValueError(f"Core{self.core_id} CSV字段不完整")
        blob = bytearray(self.blob_bytes)
        struct.pack_into("<III", blob, 0, self.flash_magic,
                         self.flash_version, self.blob_bytes)
        for item in self.parameters:
            record = indexed[(self.core_id, item.param_id)]
            if record.value_type != item.value_type or record.record_class != item.record_class:
                raise ValueError(f"Core{self.core_id} 类型/类别不匹配: {item.name}")
            raw = bytes.fromhex(record.raw_hex)
            if len(raw) != struct.calcsize(_FORMATS[item.value_type]):
                raise ValueError(f"Core{self.core_id} raw长度错误: {item.name}")
            # value is informative; exact wire/Flash identity is raw_hex.
            blob[item.offset:item.offset + len(raw)] = raw
        struct.pack_into("<I", blob, self.crc_offset,
                         zlib.crc32(blob[:self.crc_offset]) & 0xFFFFFFFF)
        return bytes(blob)


def _canonical_hash(document: dict) -> int:
    canonical = json.dumps(document, ensure_ascii=False, sort_keys=True,
                           separators=(",", ":")).encode("utf-8")
    return int.from_bytes(hashlib.sha256(canonical).digest()[:4], "little")


def load_schemas(root: Path) -> dict[int, CoreSchema]:
    result: dict[int, CoreSchema] = {}
    for path in sorted(root.glob("core[0-4].json")):
        document = json.loads(path.read_text(encoding="utf-8"))
        expected = _canonical_hash({k: v for k, v in document.items() if k != "schema_hash"})
        declared = int(str(document.get("schema_hash", hex(expected))), 0)
        if declared != expected:
            raise ValueError(f"schema hash不匹配: {path}")
        parameters = tuple(ParameterDefinition(
            param_id=int(item["id"]), name=item["name"], value_type=item["type"],
            unit=item.get("unit", ""), offset=int(item["offset"]),
            record_class=item.get("record_class", "parameter"),
            source=item.get("source"))
            for item in document["parameters"])
        ids = [p.param_id for p in parameters]
        if len(ids) != len(set(ids)):
            raise ValueError(f"schema param id重复: {path}")
        schema = CoreSchema(int(document["core_id"]), int(document["flash_version"]),
                            int(document["blob_bytes"]), int(document["flash_magic"], 0),
                            int(document["crc_offset"]), declared, parameters)
        result[schema.core_id] = schema
    if set(result) != set(range(5)):
        raise ValueError("必须存在Core0-Core4五份schema")
    return result


def validate_profile(profile, schemas: dict[int, CoreSchema]) -> None:
    profile.validate_complete()
    records = {(record.core_id, record.param_id): record for record in profile.records}
    expected = {(core_id, item.param_id): (schema, item)
                for core_id, schema in schemas.items() for item in schema.parameters}
    if set(records) != set(expected):
        raise ValueError("CSV不是当前五核完整352项schema")
    for key, (schema, item) in expected.items():
        record = records[key]
        if (record.name != item.name or record.value_type != item.value_type or
                record.record_class != item.record_class or record.unit != item.unit):
            raise ValueError(f"CSV字段身份不匹配: Core{key[0]}/{key[1]}")
        if int(record.schema_hash, 0) != schema.schema_hash:
            raise ValueError(f"CSV schema hash不匹配: Core{key[0]}")
        if record.flash_version != schema.flash_version:
            raise ValueError(f"CSV Flash版本不匹配: Core{key[0]}")
        raw = bytes.fromhex(record.raw_hex)
        if len(raw) != struct.calcsize(_FORMATS[item.value_type]):
            raise ValueError(f"CSV raw长度不匹配: Core{key[0]}/{item.name}")
        numeric = struct.unpack(_FORMATS[item.value_type], raw)[0]
        try:
            displayed = float(record.value) if item.value_type == "f32" else int(record.value, 0)
        except ValueError as exc:
            raise ValueError(f"CSV显示值非法: Core{key[0]}/{item.name}") from exc
        if item.value_type == "f32":
            if not math.isfinite(numeric) or not math.isfinite(displayed) or \
                    struct.pack("<f", displayed) != raw:
                raise ValueError(f"CSV value/raw不一致: Core{key[0]}/{item.name}")
        elif displayed != numeric:
            raise ValueError(f"CSV value/raw不一致: Core{key[0]}/{item.name}")
    for core_id, schema in schemas.items():
        core_records = [record for record in profile.records if record.core_id == core_id]
        identities = {(record.generation, record.blob_crc)
                      for record in core_records}
        if len(identities) != 1:
            raise ValueError(f"Core{core_id} CSV快照元数据不一致")
        encoded = schema.encode(profile.records)
        stored_crc = struct.unpack_from("<I", encoded, schema.crc_offset)[0]
        if stored_crc != core_records[0].blob_crc:
            raise ValueError(f"Core{core_id} CSV blob CRC不一致")
