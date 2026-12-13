"""Typed five-board Flash snapshot and CSV persistence."""
from __future__ import annotations

from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
import csv
import hashlib
import json
import os
import shutil
import tempfile
import uuid

FORMAT_VERSION = 7
LEGACY_FORMAT_VERSIONS = frozenset({2, 3, 4, 5, 6})
REQUIRED_CORES = frozenset(range(5))
CSV_COLUMNS = (
    "format_version", "snapshot_id", "saved_at", "source_kind",
    "source_slot", "core_id", "param_id",
    "name", "record_class", "type", "unit", "value", "raw_hex",
    "schema_hash", "flash_version", "generation", "blob_crc",
)


@dataclass(frozen=True)
class ParameterRecord:
    core_id: int
    param_id: int
    name: str
    record_class: str
    value_type: str
    unit: str
    value: str
    raw_hex: str
    schema_hash: str
    flash_version: int
    generation: int
    blob_crc: int


@dataclass
class SystemProfile:
    records: list[ParameterRecord]
    source_kind: str = "imported"
    source_slot: int | None = None
    snapshot_id: str = field(default_factory=lambda: str(uuid.uuid4()))
    saved_at: str = field(default_factory=lambda: datetime.now().astimezone().isoformat(
        timespec="milliseconds"))

    def validate_complete(self) -> None:
        if self.source_kind not in {"library", "runtime", "imported"}:
            raise ValueError(f"未知参数来源 {self.source_kind}")
        if self.source_kind == "library" and self.source_slot not in range(1, 6):
            raise ValueError("库槽CSV必须标明槽位1～5")
        if self.source_kind != "library" and self.source_slot is not None:
            raise ValueError("非库槽CSV不得携带库槽号")
        if not self.records:
            raise ValueError("参数集为空")
        cores = {record.core_id for record in self.records}
        if cores != REQUIRED_CORES:
            raise ValueError(f"整机参数不完整，实际核心={sorted(cores)}")
        keys = [(record.core_id, record.param_id) for record in self.records]
        if len(keys) != len(set(keys)):
            raise ValueError("存在重复core_id/param_id")
        for record in self.records:
            if record.value_type not in {
                    "u8", "i8", "u16", "i16", "u32", "i32", "f32"}:
                raise ValueError(f"不支持的类型 {record.value_type}")
            if record.record_class not in {"parameter", "calibration", "derived"}:
                raise ValueError(f"不支持的记录类别 {record.record_class}")
            if not record.schema_hash or not record.raw_hex:
                raise ValueError(f"参数元数据不完整: {record.name}")


class CaptureDiagnostics(list[tuple[int | None, list[dict], str]]):
    def __init__(self, snapshot_id: str, saved_at: str) -> None:
        super().__init__()
        self.snapshot_id = snapshot_id
        self.saved_at = saved_at


def default_export_root() -> Path:
    return Path.home() / "Documents" / "ParamSync"


def timestamp_filename(now: datetime | None = None) -> str:
    current = (now or datetime.now().astimezone()).astimezone()
    return current.strftime("%Y%m%d-%H%M%S-") + \
        f"{current.microsecond // 1000:03d}.csv"


class ProfileCsv:
    @staticmethod
    def save(profile: SystemProfile, path: Path) -> Path:
        profile.validate_complete()
        destination = path.resolve()
        destination.parent.mkdir(parents=True, exist_ok=True)
        fd, temporary_name = tempfile.mkstemp(
            prefix=f".{destination.name}.", suffix=".tmp",
            dir=destination.parent)
        try:
            with os.fdopen(fd, "w", encoding="utf-8", newline="") as stream:
                writer = csv.DictWriter(stream, fieldnames=CSV_COLUMNS)
                writer.writeheader()
                for record in sorted(profile.records,
                                     key=lambda item: (item.core_id, item.param_id)):
                    writer.writerow({
                        "format_version": FORMAT_VERSION,
                        "snapshot_id": profile.snapshot_id,
                        "saved_at": profile.saved_at,
                        "source_kind": profile.source_kind,
                        "source_slot": ("" if profile.source_slot is None
                                        else profile.source_slot),
                        "core_id": record.core_id,
                        "param_id": record.param_id,
                        "name": record.name,
                        "record_class": record.record_class,
                        "type": record.value_type,
                        "unit": record.unit,
                        "value": record.value,
                        "raw_hex": record.raw_hex,
                        "schema_hash": record.schema_hash,
                        "flash_version": record.flash_version,
                        "generation": record.generation,
                        "blob_crc": f"0x{record.blob_crc:08X}",
                    })
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temporary_name, destination)
        finally:
            temporary = Path(temporary_name)
            if temporary.exists():
                temporary.unlink()
        return destination

    @staticmethod
    def load(path: Path) -> SystemProfile:
        with path.open("r", encoding="utf-8-sig", newline="") as stream:
            rows = list(csv.DictReader(stream))
        if not rows:
            raise ValueError("CSV为空")
        try:
            versions = {int(row["format_version"]) for row in rows}
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError("CSV格式版本缺失") from exc
        if len(versions) != 1 or not versions.issubset(
                {FORMAT_VERSION, *LEGACY_FORMAT_VERSIONS}):
            raise ValueError("CSV格式版本不受支持")
        version = versions.pop()
        if version >= 5:
            identities = {(row["snapshot_id"], row["saved_at"]) for row in rows}
            if len(identities) != 1:
                raise ValueError("CSV包含多个快照身份")
            snapshot_id, saved_at = identities.pop()
        else:
            identities = {(row.get("capture_id") or row.get("profile_id"),
                           row.get("saved_at", "")) for row in rows}
            if len(identities) != 1:
                raise ValueError("旧版CSV包含多个快照身份")
            snapshot_id, saved_at = identities.pop()
        if version >= 7:
            source_identities = {
                (row.get("source_kind", ""), row.get("source_slot", ""))
                for row in rows}
            if len(source_identities) != 1:
                raise ValueError("CSV包含多个参数来源")
            source_kind, source_slot_text = source_identities.pop()
            source_slot = int(source_slot_text) if source_slot_text else None
        else:
            source_kind, source_slot = "imported", None
        try:
            snapshot_id = str(uuid.UUID(snapshot_id))
        except (ValueError, TypeError) as exc:
            raise ValueError("CSV快照ID非法") from exc
        try:
            records = [ParameterRecord(
                core_id=int(row["core_id"]), param_id=int(row["param_id"]),
                name=row["name"], record_class=row["record_class"],
                value_type=row["type"], unit=row.get("unit", ""),
                value=row["value"], raw_hex=row["raw_hex"].upper(),
                schema_hash=row["schema_hash"],
                flash_version=int(row["flash_version"]),
                generation=int(row["generation"]),
                blob_crc=int(row["blob_crc"], 0))
                for row in rows]
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError("CSV参数字段非法") from exc
        profile = SystemProfile(records, source_kind=source_kind,
                                source_slot=source_slot,
                                snapshot_id=snapshot_id, saved_at=saved_at)
        profile.validate_complete()
        return profile


class ProfileCapture:
    """Atomically publish one runtime CSV plus five slot results."""

    @staticmethod
    def save(root: Path, profiles: list[SystemProfile],
             diagnostics: list[tuple[int | None, list[dict], str]]) -> tuple[Path, list[Path], list[Path]]:
        if not profiles and not diagnostics:
            raise ValueError("整机读取没有可保存的结果")
        for profile in profiles:
            profile.validate_complete()
        runtime = [item for item in profiles if item.source_kind == "runtime"]
        slots = {item.source_slot for item in profiles
                 if item.source_kind == "library"}
        diagnostic_slots = {slot for slot, _entries, _reason in diagnostics
                            if slot is not None}
        runtime_diagnostics = [item for item in diagnostics if item[0] is None]
        if (((len(runtime) == 1) == (len(runtime_diagnostics) == 1)) or
                len(runtime) > 1 or len(runtime_diagnostics) > 1 or
                len(slots) != len([
                item for item in profiles if item.source_kind == "library"]) or
                slots & diagnostic_slots or
                slots | diagnostic_slots != set(range(1, 6))):
            raise ValueError("capture必须包含runtime结果及五个不重复库槽结果")
        identities = {(item.snapshot_id, item.saved_at) for item in profiles}
        if identities:
            if len(identities) != 1:
                raise ValueError("同次读取缺少共同快照身份")
            snapshot_id, saved_at = identities.pop()
        elif isinstance(diagnostics, CaptureDiagnostics):
            snapshot_id, saved_at = (diagnostics.snapshot_id,
                                     diagnostics.saved_at)
        else:
            raise ValueError("纯诊断capture缺少快照身份")
        snapshot_id = str(uuid.UUID(snapshot_id))
        captures = root.resolve() / "captures"
        captures.mkdir(parents=True, exist_ok=True)
        final = captures / snapshot_id
        if final.exists():
            raise FileExistsError(f"capture已存在: {snapshot_id}")
        staging = captures / f".{snapshot_id}.{uuid.uuid4().hex}.tmp"
        staging.mkdir()
        csv_paths: list[Path] = []
        diagnostic_paths: list[Path] = []
        try:
            ordered = sorted(profiles, key=lambda item: (
                item.source_kind != "runtime", item.source_slot or 0))
            for profile in ordered:
                name = ("runtime.csv" if profile.source_kind == "runtime" else
                        f"library-slot{profile.source_slot}.csv")
                csv_paths.append(ProfileCsv.save(profile, staging / name))
            if diagnostics:
                diagnostic_root = staging / "diagnostics"
                diagnostic_root.mkdir()
                for slot, entries, reason in sorted(
                        diagnostics, key=lambda item: (-1 if item[0] is None
                                                       else item[0])):
                    source_kind = "runtime" if slot is None else "library"
                    path = diagnostic_root / ("runtime.json" if slot is None
                                              else f"library-slot{slot}.json")
                    payload = {
                        "format_version": 1,
                        "snapshot_id": snapshot_id,
                        "saved_at": saved_at,
                        "source_kind": source_kind,
                        "source_slot": slot,
                        "reason": reason,
                        "cores": entries,
                    }
                    with path.open("x", encoding="utf-8", newline="") as stream:
                        json.dump(payload, stream, ensure_ascii=False, indent=2)
                        stream.write("\n")
                        stream.flush()
                        os.fsync(stream.fileno())
                    diagnostic_paths.append(path)
            files = []
            for path in csv_paths + diagnostic_paths:
                files.append({
                    "path": path.relative_to(staging).as_posix(),
                    "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
                })
            manifest = {
                "format_version": 1,
                "snapshot_id": snapshot_id,
                "saved_at": saved_at,
                "complete": True,
                "profile_count": len(csv_paths),
                "diagnostic_count": len(diagnostic_paths),
                "files": files,
            }
            with (staging / "capture.json").open(
                    "x", encoding="utf-8", newline="") as stream:
                json.dump(manifest, stream, ensure_ascii=False, indent=2)
                stream.write("\n")
                stream.flush()
                os.fsync(stream.fileno())
            staging.replace(final)
            return (final,
                    [final / path.relative_to(staging) for path in csv_paths],
                    [final / path.relative_to(staging)
                     for path in diagnostic_paths])
        finally:
            if staging.exists():
                shutil.rmtree(staging)
