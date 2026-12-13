"""Schema-driven update of compiled defaults with crash recovery."""
from __future__ import annotations

from dataclasses import dataclass
from contextlib import contextmanager
from pathlib import Path
import hashlib
import json
import math
import os
import re
import shutil
import struct
import tempfile
import uuid
import subprocess
from typing import Callable

from profile import ParameterRecord, SystemProfile
from audit_schema import audit
from schema import load_schemas, validate_profile

_DEFINE = re.compile(
    r"^(?P<prefix>[ \t]*#[ \t]*define[ \t]+)(?P<name>[A-Za-z_]\w*)(?P<space>[ \t]+)"
    r"(?P<value>[^\r\n]*?)(?P<suffix>[ \t]*(?://[^\r\n]*|/\*[^\r\n]*\*/[ \t]*)?)"
    r"(?=\r?$)", re.MULTILINE)


@dataclass(frozen=True)
class SourceBinding:
    core_id: int
    param_id: int
    path: str
    macro: str
    value_type: str
    literal_type: str


class UpdateSet(dict[Path, bytes]):
    """Replacement bytes plus the exact source baseline they were built from."""

    def __init__(self) -> None:
        super().__init__()
        self.originals: dict[Path, bytes] = {}


def load_bindings(schema_dir: Path) -> dict[tuple[int, int], SourceBinding]:
    result: dict[tuple[int, int], SourceBinding] = {}
    for path in sorted(schema_dir.glob("core[0-4].json")):
        document = json.loads(path.read_text(encoding="utf-8"))
        core_id = int(document["core_id"])
        for item in document["parameters"]:
            if item.get("record_class", "parameter") != "parameter":
                continue
            source = item.get("source")
            if not source:
                raise ValueError(f"源码参数缺少source: Core{core_id}/{item['name']}")
            binding = SourceBinding(core_id, int(item["id"]), source["path"],
                                    source["macro"], item["type"],
                                    source.get("literal_type", item["type"]))
            key = (binding.core_id, binding.param_id)
            if key in result:
                raise ValueError(f"重复schema参数 {key}")
            result[key] = binding
    return result


def bound_source_paths(repo: Path, schema_dir: Path) -> set[Path]:
    """Return the only source files a schema-driven transaction may touch."""
    root = repo.resolve()
    paths = {(root / binding.path).resolve()
             for binding in load_bindings(schema_dir).values()}
    for path in paths:
        try:
            path.relative_to(root)
        except ValueError as exc:
            raise ValueError(f"schema源码路径越出仓库: {path}") from exc
    return paths


def read_source_snapshot(repo: Path, schema_dir: Path) -> tuple[
        dict[tuple[int, int], str], dict[Path, bytes]]:
    """Read each source file once, then parse defaults from those exact bytes."""
    bindings = load_bindings(schema_dir)
    snapshots: dict[Path, bytes] = {}
    for binding in bindings.values():
        path = repo / binding.path
        if path not in snapshots:
            snapshots[path] = path.read_bytes()
    result: dict[tuple[int, int], str] = {}
    for key, binding in bindings.items():
        path = repo / binding.path
        raw_text = snapshots[path]
        if raw_text.startswith(b"\xef\xbb\xbf"):
            raise ValueError(f"禁止读取UTF-8 BOM: {path}")
        text = raw_text.decode("utf-8")
        matches = [match for match in _DEFINE.finditer(text)
                   if match.group("name") == binding.macro]
        if len(matches) != 1:
            raise ValueError(f"宏必须唯一: {binding.macro} in {path}")
        token = matches[0].group("value").strip()
        seen = {binding.macro}
        while re.fullmatch(r"[A-Za-z_]\w*", token):
            if token in seen:
                raise ValueError(f"默认宏循环引用: {binding.macro}")
            seen.add(token)
            aliases = [match for match in _DEFINE.finditer(text)
                       if match.group("name") == token]
            if len(aliases) != 1:
                raise ValueError(f"默认宏无法解析: {binding.macro} -> {token}")
            token = aliases[0].group("value").strip()
        while token.startswith("(") and token.endswith(")"):
            token = token[1:-1].strip()
        if binding.value_type == "f32":
            token = token[:-1] if token.lower().endswith(("f", "u")) else token
            raw = struct.pack("<f", float(token))
        else:
            token = token[:-1] if token.lower().endswith("u") else token
            formats = {"u8": "<B", "i8": "<b", "u16": "<H", "i16": "<h",
                       "u32": "<I", "i32": "<i"}
            raw = struct.pack(formats[binding.value_type], int(token, 0))
        result[key] = raw.hex().upper()
    return result, snapshots


def read_source_defaults(repo: Path, schema_dir: Path) -> dict[tuple[int, int], str]:
    """Read bound default macros back as exact little-endian scalar bytes."""
    return read_source_snapshot(repo, schema_dir)[0]


def _literal(record: ParameterRecord, value_type: str,
             literal_type: str | None = None) -> str:
    raw = bytes.fromhex(record.raw_hex)
    source_type = literal_type or value_type
    if value_type == "f32":
        if len(raw) != 4:
            raise ValueError(f"f32 raw长度错误: {record.name}")
        numeric = struct.unpack("<f", raw)[0]
        if not math.isfinite(numeric):
            raise ValueError(f"f32非有限: {record.name}")
        if source_type != "f32":
            if not numeric.is_integer():
                raise ValueError(f"源码整数宏不能表示非整数值: {record.name}")
            integer = int(numeric)
            ranges = {"u8": (0, 0xFF), "i8": (-0x80, 0x7F),
                      "u16": (0, 0xFFFF), "i16": (-0x8000, 0x7FFF),
                      "u32": (0, 0xFFFFFFFF), "i32": (-0x80000000, 0x7FFFFFFF)}
            if source_type not in ranges or not ranges[source_type][0] <= integer <= ranges[source_type][1]:
                raise ValueError(f"源码整数宏越界: {record.name}")
            return f"({integer}{'u' if source_type.startswith('u') else ''})"
        text = format(numeric, ".9g")
        if "e" not in text.lower() and "." not in text:
            text += ".0"
        # Prove that the emitted decimal resolves to the same float32 bits.
        if struct.pack("<f", float(text)) != raw:
            raise ValueError(f"f32无法精确往返: {record.name}")
        return f"({text}f)"
    formats = {"u8": "<B", "i8": "<b", "u16": "<H", "i16": "<h",
               "u32": "<I", "i32": "<i"}
    if value_type not in formats or len(raw) != struct.calcsize(formats[value_type]):
        raise ValueError(f"整数raw长度错误: {record.name}")
    numeric = struct.unpack(formats[value_type], raw)[0]
    suffix = "u" if value_type.startswith("u") else ""
    return f"({numeric}{suffix})"


def build_update(repo: Path, profile: SystemProfile, schema_dir: Path,
                 expected_defaults: dict[tuple[int, int], str] | None = None) -> UpdateSet:
    profile.validate_complete()
    bindings = load_bindings(schema_dir)
    records = {(r.core_id, r.param_id): r for r in profile.records
               if r.record_class == "parameter"}
    if set(records) != set(bindings):
        missing = sorted(set(bindings) - set(records))
        extra = sorted(set(records) - set(bindings))
        raise ValueError(f"CSV/schema源码字段不一致 missing={missing} extra={extra}")
    current_defaults, source_snapshots = read_source_snapshot(repo, schema_dir)
    if expected_defaults is not None and current_defaults != expected_defaults:
        raise RuntimeError("源码默认值在确认后发生变化")
    grouped: dict[Path, list[tuple[SourceBinding, str]]] = {}
    for key, binding in bindings.items():
        record = records[key]
        if record.value_type != binding.value_type:
            raise ValueError(f"类型不一致 {record.name}")
        if current_defaults.get(key) == record.raw_hex:
            continue
        grouped.setdefault(repo / binding.path, []).append(
            (binding, _literal(record, binding.value_type, binding.literal_type)))
    updates = UpdateSet()
    for path, items in grouped.items():
        if not path.is_file():
            raise ValueError(f"默认值文件不存在: {path}")
        original_bytes = source_snapshots[path]
        if original_bytes.startswith(b"\xef\xbb\xbf"):
            raise ValueError(f"禁止读取UTF-8 BOM: {path}")
        original = original_bytes.decode("utf-8")
        text = original
        macros = [binding.macro for binding, _replacement in items]
        if len(macros) != len(set(macros)):
            raise ValueError(f"多个参数映射到同一宏: {path}")
        for binding, replacement in items:
            matches = [match for match in _DEFINE.finditer(text)
                       if match.group("name") == binding.macro]
            if len(matches) != 1:
                raise ValueError(f"宏必须唯一: {binding.macro} in {path}")
            match = matches[0]
            text = text[:match.start("value")] + replacement + text[match.end("value"):]
        if text != original:
            encoded = text.encode("utf-8")
            if encoded.startswith(b"\xef\xbb\xbf"):
                raise ValueError(f"禁止写入UTF-8 BOM: {path}")
            updates[path] = encoded
            updates.originals[path] = original_bytes
    return updates


def _write_synced(path: Path, content: bytes) -> None:
    fd, name = tempfile.mkstemp(prefix=path.name + ".", suffix=".tmp", dir=path.parent)
    try:
        with os.fdopen(fd, "wb") as stream:
            stream.write(content)
            stream.flush()
            os.fsync(stream.fileno())
        if os.name == "nt":
            import ctypes
            move_file = ctypes.WinDLL("kernel32", use_last_error=True).MoveFileExW
            move_file.argtypes = [ctypes.c_wchar_p, ctypes.c_wchar_p,
                                  ctypes.c_uint32]
            move_file.restype = ctypes.c_int
            # REPLACE_EXISTING | WRITE_THROUGH: the rename itself, not only the
            # temporary file contents, must reach stable storage before the
            # transaction advances its durable decision.
            if move_file(str(name), str(path), 0x1 | 0x8) == 0:
                raise ctypes.WinError(ctypes.get_last_error())
        else:
            os.replace(name, path)
            directory_fd = os.open(path.parent, os.O_RDONLY)
            try:
                os.fsync(directory_fd)
            finally:
                os.close(directory_fd)
    finally:
        temporary = Path(name)
        if temporary.exists():
            temporary.unlink()


@contextmanager
def source_transaction_lock(journal_root: Path):
    """Hold a non-blocking process lock for recovery and the full source write."""
    journal_root.mkdir(parents=True, exist_ok=True)
    lock_path = journal_root / ".source-update.lock"
    descriptor = os.open(lock_path, os.O_CREAT | os.O_RDWR)
    if os.fstat(descriptor).st_size < 1:
        os.lseek(descriptor, 0, os.SEEK_SET)
        os.write(descriptor, b"\0")
        os.fsync(descriptor)
    stream = os.fdopen(descriptor, "r+b")
    try:
        stream.seek(0)
        try:
            if os.name == "nt":
                import msvcrt
                msvcrt.locking(stream.fileno(), msvcrt.LK_NBLCK, 1)
            else:
                import fcntl
                fcntl.flock(stream.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError as exc:
            raise RuntimeError("另一上位机实例正在恢复或写入源码") from exc
        yield
    finally:
        try:
            stream.seek(0)
            if os.name == "nt":
                import msvcrt
                msvcrt.locking(stream.fileno(), msvcrt.LK_UNLCK, 1)
            else:
                import fcntl
                fcntl.flock(stream.fileno(), fcntl.LOCK_UN)
        except OSError:
            pass
        stream.close()


def _recover_atomic_unlocked(
        journal_root: Path, *, repo_root: Path | None = None,
        allowed_targets: set[Path] | None = None) -> list[str]:
    """Resolve prepared by rollback and committed by roll-forward; idempotent."""
    recovered: list[str] = []
    if not journal_root.exists():
        return recovered
    for transaction in sorted(journal_root.glob("txn-*")):
        manifest_path = transaction / "manifest.json"
        if not manifest_path.is_file():
            # No target replacement happens before the manifest is durable.
            shutil.rmtree(transaction)
            continue
        try:
            manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        except (OSError, UnicodeError, json.JSONDecodeError) as exc:
            raise RuntimeError(
                f"源码恢复清单无法解析，已保留: {transaction}") from exc
        manifest_version = manifest.get("format_version")
        if (manifest_version not in (1, 2) or
                not isinstance(manifest.get("transaction_id"), str) or
                not manifest["transaction_id"]):
            raise RuntimeError(f"源码恢复清单身份损坏，已保留: {transaction}")
        resolved_repo = repo_root.resolve() if repo_root is not None else None
        resolved_allowed = ({path.resolve() for path in allowed_targets}
                            if allowed_targets is not None else None)
        if resolved_repo is not None:
            if manifest_version != 2:
                raise RuntimeError(
                    f"旧版源码恢复清单缺少仓库身份，已保留: {transaction}")
            manifest_repo = manifest.get("repo_root")
            if (not isinstance(manifest_repo, str) or
                    Path(manifest_repo).resolve() != resolved_repo):
                raise RuntimeError(
                    f"源码恢复事务属于其他仓库，已保留: {transaction}")
            if resolved_allowed is None:
                raise RuntimeError("安全恢复必须提供schema允许文件集合")
        decision = manifest.get("state")
        if decision not in ("prepared", "committed"):
            raise RuntimeError(f"源码恢复清单决议损坏，已保留: {transaction}")
        actions: list[tuple[Path, bytes, str]] = []
        final_hashes: dict[Path, str] = {}
        files = manifest.get("files")
        if not isinstance(files, list) or not files:
            raise RuntimeError(f"源码恢复清单损坏，已保留: {transaction}")
        for item in files:
            try:
                target = Path(item["target"]).resolve()
                backup = (transaction / item["backup"]).resolve()
                replacement_name = item["replacement"]
                replacement = (transaction / replacement_name).resolve()
                before_hash = item["before_sha256"]
                after_hash = item["after_sha256"]
            except (KeyError, TypeError) as exc:
                raise RuntimeError(f"源码恢复清单字段缺失，已保留: {transaction}") from exc
            try:
                backup.relative_to(transaction.resolve())
                replacement.relative_to(transaction.resolve())
            except ValueError as exc:
                raise RuntimeError(
                    f"源码恢复附件越出事务目录，已保留: {transaction}") from exc
            if resolved_repo is not None:
                try:
                    target.relative_to(resolved_repo)
                except ValueError as exc:
                    raise RuntimeError(
                        f"源码恢复目标越出当前仓库，已保留: {target}") from exc
                if target not in resolved_allowed:
                    raise RuntimeError(
                        f"源码恢复目标不属于schema绑定，已保留: {target}")
            if (not isinstance(before_hash, str) or
                    not isinstance(after_hash, str) or
                    not target.is_file() or
                    len(before_hash) != 64 or len(after_hash) != 64):
                raise RuntimeError(f"源码恢复文件缺失，已保留: {transaction}")
            current_hash = hashlib.sha256(target.read_bytes()).hexdigest()
            if decision == "committed":
                if current_hash == after_hash:
                    pass
                elif current_hash == before_hash:
                    if not replacement.is_file():
                        raise RuntimeError(
                            f"源码前向恢复文件缺失，已保留: {transaction}")
                    replacement_data = replacement.read_bytes()
                    if hashlib.sha256(replacement_data).hexdigest() != after_hash:
                        raise RuntimeError(
                            f"源码前向恢复文件校验失败，已保留: {transaction}")
                    actions.append((target, replacement_data, before_hash))
                else:
                    raise RuntimeError(
                        f"源码前向恢复检测到外部修改，已保留: {target}")
                final_hashes[target] = after_hash
            else:
                if current_hash == before_hash:
                    pass
                elif current_hash == after_hash:
                    if not backup.is_file():
                        raise RuntimeError(
                            f"源码恢复备份缺失，已保留: {transaction}")
                    backup_data = backup.read_bytes()
                    if hashlib.sha256(backup_data).hexdigest() != before_hash:
                        raise RuntimeError(
                            f"源码恢复备份校验失败，已保留: {transaction}")
                    actions.append((target, backup_data, after_hash))
                else:
                    raise RuntimeError(
                        f"源码恢复检测到外部修改，已保留: {target}")
                final_hashes[target] = before_hash
        for target, replacement_data, observed_hash in actions:
            if hashlib.sha256(target.read_bytes()).hexdigest() != observed_hash:
                raise RuntimeError(
                    f"源码恢复写入前检测到外部修改，已保留: {target}")
            _write_synced(target, replacement_data)
            if hashlib.sha256(target.read_bytes()).hexdigest() != hashlib.sha256(
                    replacement_data).hexdigest():
                raise RuntimeError(
                    f"源码恢复写入后检测到外部修改，已保留: {target}")
        for target, expected_hash in final_hashes.items():
            if hashlib.sha256(target.read_bytes()).hexdigest() != expected_hash:
                raise RuntimeError(
                    f"源码恢复后校验失败，已保留: {target}")
        recovered.append(manifest["transaction_id"])
        shutil.rmtree(transaction)
    return recovered


def recover_atomic(journal_root: Path, *, lock_held: bool = False,
                   repo_root: Path | None = None,
                   allowed_targets: set[Path] | None = None) -> list[str]:
    if lock_held:
        return _recover_atomic_unlocked(
            journal_root, repo_root=repo_root,
            allowed_targets=allowed_targets)
    with source_transaction_lock(journal_root):
        return _recover_atomic_unlocked(
            journal_root, repo_root=repo_root,
            allowed_targets=allowed_targets)


def verify_updated_defaults(repo: Path, profile: SystemProfile,
                            schema_dir: Path) -> None:
    """Prove schema coverage, exact source literals and a clean textual diff."""
    errors = audit(schema_dir, repo, repo / "tools/param_sync/generated")
    if errors:
        raise RuntimeError("schema审计失败: " + "; ".join(errors))
    remaining = build_update(repo, profile, schema_dir)
    if remaining:
        names = ", ".join(str(path) for path in sorted(remaining, key=str))
        raise RuntimeError(f"源码默认值重建比对失败: {names}")
    schemas = load_schemas(schema_dir)
    validate_profile(profile, schemas)
    for core_id, core_schema in schemas.items():
        blob = core_schema.encode(profile.records)
        stored_crc = struct.unpack_from("<I", blob, core_schema.crc_offset)[0]
        rebuilt = core_schema.decode(blob, 0, stored_crc)
        expected = {(r.core_id, r.param_id): r.raw_hex for r in profile.records}
        if any(expected[(r.core_id, r.param_id)] != r.raw_hex for r in rebuilt):
            raise RuntimeError(f"Core{core_id} 默认参数流重建不一致")
    subprocess.run(["git", "diff", "--check"], cwd=repo, check=True,
                   capture_output=True, text=True)


def _verify_transaction_postimages(entries: list[dict], stage: str) -> None:
    """Require every source target to still match its prepared postimage."""
    for item in entries:
        target = Path(item["target"])
        if (not target.is_file() or
                hashlib.sha256(target.read_bytes()).hexdigest() !=
                item["after_sha256"]):
            raise RuntimeError(f"源码{stage}检测到外部修改，已保留: {target}")


def apply_atomic(updates: dict[Path, bytes], journal_root: Path,
                 verify: Callable[[], None] | None = None,
                 *, lock_held: bool = False,
                 repo_root: Path | None = None,
                 allowed_targets: set[Path] | None = None) -> None:
    """Replace multiple files, retaining durable originals until commit cleanup.

    A process or machine crash can leave a transaction directory.  The next UI
    start calls recover_atomic before allowing another source write.
    """
    if not lock_held:
        with source_transaction_lock(journal_root):
            apply_atomic(updates, journal_root, verify, lock_held=True,
                         repo_root=repo_root,
                         allowed_targets=allowed_targets)
        return
    if not updates:
        return
    journal_root.mkdir(parents=True, exist_ok=True)
    resolved_repo = repo_root.resolve() if repo_root is not None else None
    resolved_allowed = ({path.resolve() for path in allowed_targets}
                        if allowed_targets is not None else None)
    if resolved_repo is not None and resolved_allowed is None:
        raise ValueError("安全源码事务必须提供schema允许文件集合")
    _recover_atomic_unlocked(journal_root, repo_root=resolved_repo,
                             allowed_targets=resolved_allowed)
    expected_originals = getattr(updates, "originals", {})
    for path, expected in expected_originals.items():
        if path.read_bytes() != expected:
            raise RuntimeError(f"源码在生成更新后被修改: {path}")
    if resolved_repo is not None:
        for path in updates:
            resolved = path.resolve()
            try:
                resolved.relative_to(resolved_repo)
            except ValueError as exc:
                raise ValueError(f"源码更新目标越出仓库: {resolved}") from exc
            if resolved not in resolved_allowed:
                raise ValueError(f"源码更新目标不属于schema绑定: {resolved}")
    transaction_id = uuid.uuid4().hex
    transaction = journal_root / f"txn-{transaction_id}"
    transaction.mkdir()
    entries = []
    for index, path in enumerate(sorted(updates, key=lambda value: str(value))):
        original = path.read_bytes()
        expected = expected_originals.get(path)
        if expected is not None and original != expected:
            raise RuntimeError(f"源码在生成更新后被修改: {path}")
        backup_name = f"{index:03d}.bak"
        replacement_name = f"{index:03d}.new"
        _write_synced(transaction / backup_name, original)
        _write_synced(transaction / replacement_name, updates[path])
        entries.append({"target": str(path.resolve()), "backup": backup_name,
                        "replacement": replacement_name,
                        "before_sha256": hashlib.sha256(original).hexdigest(),
                        "after_sha256": hashlib.sha256(updates[path]).hexdigest()})
    manifest = {"format_version": 2 if resolved_repo is not None else 1,
                "transaction_id": transaction_id,
                "state": "prepared", "files": entries}
    if resolved_repo is not None:
        manifest["repo_root"] = str(resolved_repo)
    manifest_path = transaction / "manifest.json"
    _write_synced(manifest_path, (json.dumps(manifest, ensure_ascii=False, indent=2) + "\n").encode("utf-8"))
    try:
        for item in entries:
            target = Path(item["target"])
            if hashlib.sha256(target.read_bytes()).hexdigest() != item["before_sha256"]:
                raise RuntimeError(f"源码在确认后被修改: {target}")
            _write_synced(target, (transaction / item["replacement"]).read_bytes())
        if verify is not None:
            verify()
        _verify_transaction_postimages(entries, "提交前")
    except Exception:
        _recover_atomic_unlocked(journal_root, repo_root=resolved_repo,
                                 allowed_targets=resolved_allowed)
        raise
    manifest["state"] = "committed"
    committed_content = (json.dumps(
        manifest, ensure_ascii=False, indent=2) + "\n").encode("utf-8")
    try:
        _write_synced(manifest_path, committed_content)
    except Exception:
        # The durable atomic replace may have completed before the OS or a
        # fault-injection wrapper reported failure.  Read the on-disk decision
        # before choosing rollback versus roll-forward; never infer it from the
        # in-memory manifest.
        try:
            durable_manifest = json.loads(
                manifest_path.read_text(encoding="utf-8"))
            durable_decision = durable_manifest.get("state")
            durable_identity = durable_manifest.get("transaction_id")
        except (OSError, UnicodeError, json.JSONDecodeError) as exc:
            raise RuntimeError(
                f"源码提交决议无法裁决，已保留: {transaction}") from exc
        if durable_identity != transaction_id or durable_decision not in (
                "prepared", "committed"):
            raise RuntimeError(
                f"源码提交决议身份损坏，已保留: {transaction}")
        _recover_atomic_unlocked(journal_root, repo_root=resolved_repo,
                                 allowed_targets=resolved_allowed)
        if durable_decision == "committed":
            return
        raise
    _verify_transaction_postimages(entries, "提交后")
    try:
        shutil.rmtree(transaction)
    except OSError:
        # Once COMMITTED is durable the only legal recovery is roll-forward.
        # Reuse the same verifier and cleanup path instead of reporting a
        # rollback-capable failure to the caller.
        _recover_atomic_unlocked(journal_root, repo_root=resolved_repo,
                                 allowed_targets=resolved_allowed)
