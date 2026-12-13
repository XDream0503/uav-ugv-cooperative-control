from __future__ import annotations

from dataclasses import replace
from pathlib import Path
import csv
import hashlib
import json
import struct
import tempfile
import unittest
from unittest import mock

TOOL = Path(__file__).resolve().parents[1]
ROOT = TOOL.parents[1]
SCHEMAS = TOOL / "schemas"

import sys
sys.path.insert(0, str(TOOL))

from client import (CAP_LIBRARY_RUNTIME_SPLIT, CAP_READ, GatewayClient,
                    GatewayError, GatewayTimeout, LibraryEntryState,
                    LibrarySlotBlob, LibrarySlotMeta, LibrarySlotState,
                    RuntimeBlob, RuntimeMeta, classify_library_slot)
from profile import (ParameterRecord, ProfileCapture, ProfileCsv,
                     SystemProfile)
from protocol import (Frame, MessageType, StreamParser, Target, decode_frame,
                      encode_frame)
from schema import load_schemas, validate_profile
from simulator import InMemoryGatewayPort
from source_update import (UpdateSet, apply_atomic, build_update,
                           read_source_defaults, recover_atomic)
from ui import profiles_from_snapshot


FORMATS = {"u8": "<B", "i8": "<b", "u16": "<H", "i16": "<h",
           "u32": "<I", "i32": "<i", "f32": "<f"}


def current_source_profile(schemas) -> SystemProfile:
    defaults = read_source_defaults(ROOT, SCHEMAS)
    records = []
    for core_id, schema in schemas.items():
        for item in schema.parameters:
            raw_hex = defaults.get(
                (core_id, item.param_id),
                "00" * struct.calcsize(FORMATS[item.value_type]))
            numeric = struct.unpack(FORMATS[item.value_type],
                                    bytes.fromhex(raw_hex))[0]
            value = format(numeric, ".9g") if item.value_type == "f32" else str(numeric)
            records.append(ParameterRecord(
                core_id, item.param_id, item.name, item.record_class,
                item.value_type, item.unit, value, raw_hex,
                f"0x{schema.schema_hash:08X}", schema.flash_version,
                1, 0))
    profile = SystemProfile(records)
    crc_by_core = {}
    for core_id, schema in schemas.items():
        blob = schema.encode(profile.records)
        crc_by_core[core_id] = struct.unpack_from("<I", blob, schema.crc_offset)[0]
    profile.records = [replace(record, blob_crc=crc_by_core[record.core_id])
                       for record in profile.records]
    validate_profile(profile, schemas)
    return profile


def simulator_port(schemas) -> InMemoryGatewayPort:
    profile = current_source_profile(schemas)
    runtime = {}
    library = {}
    for core_id, schema in schemas.items():
        data = schema.encode(profile.records)
        crc = struct.unpack_from("<I", data, schema.crc_offset)[0]
        meta = RuntimeMeta(
            core_id=core_id, valid=True, bank=0, dirty=False,
            repair_flags=0,
            flash_version=schema.flash_version, generation=1,
            blob_crc=crc, schema_hash=schema.schema_hash,
            blob_bytes=len(data))
        runtime[core_id] = RuntimeBlob(meta, data)
        for slot in range(1, 6):
            slot_meta = LibrarySlotMeta(
                core_id=core_id, slot=slot, state=LibraryEntryState.VALID,
                reserved=0, flash_version=schema.flash_version,
                generation=slot, blob_crc=crc, transaction_id=0x100 + slot,
                schema_hash=schema.schema_hash, blob_bytes=len(data))
            library[(core_id, slot)] = LibrarySlotBlob(slot_meta, data)
    return InMemoryGatewayPort(runtime, library=library)


class ProtocolTests(unittest.TestCase):
    def test_round_trip(self) -> None:
        frame = Frame(MessageType.READ_RUNTIME_CHUNK, 3, 7, 11,
                      payload=struct.pack("<HH", 4, 16))
        self.assertEqual(frame, decode_frame(encode_frame(frame)))

    def test_stream_parser_recovers_after_noise(self) -> None:
        parser = StreamParser()
        expected = Frame(MessageType.ENUM_TARGETS, int(Target.GATEWAY), 1, 2)
        frames = parser.feed(b"bad\x00" + encode_frame(expected))
        self.assertEqual([expected], frames)
        self.assertEqual(1, parser.error_count)

    def test_mutation_message_names_are_absent(self) -> None:
        names = MessageType.__members__
        for removed in ("PREPARE_BEGIN", "COMMIT", "ACTIVATE",
                        "ABORT", "ACK", "READ_TRANSACTION_STATUS"):
            self.assertNotIn(removed, names)
        self.assertEqual(5, MessageType.READ_META)
        self.assertEqual(8, MessageType.CHUNK)
        self.assertEqual(17, MessageType.READ_RUNTIME_META)
        self.assertEqual(20, MessageType.RUNTIME_CHUNK)


class GatewayReadTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.schemas = load_schemas(SCHEMAS)

    def test_read_only_capability_completes_snapshot(self) -> None:
        port = simulator_port(self.schemas)
        client = GatewayClient(port, timeout_s=0.01)
        client.hello()
        snapshot = client.read_snapshot()
        self.assertEqual(set(range(5)), set(snapshot.runtime))
        self.assertEqual(25, len(snapshot.library))
        allowed = {MessageType.HELLO, MessageType.ENUM_TARGETS,
                   MessageType.READ_META, MessageType.READ_CHUNK,
                   MessageType.READ_RUNTIME_META,
                   MessageType.READ_RUNTIME_CHUNK}
        self.assertTrue(set(request.message_type for request in port.requests) <= allowed)

    def test_zero_transaction_library_slot_is_invalid(self) -> None:
        metas = {}
        for core_id in range(5):
            metas[(core_id, 1)] = LibrarySlotMeta(
                core_id=core_id, slot=1, state=LibraryEntryState.VALID,
                reserved=0, flash_version=1, generation=1, blob_crc=1,
                transaction_id=0, schema_hash=1, blob_bytes=4)
        self.assertEqual(LibrarySlotState.INVALID,
                         classify_library_slot(metas, 1))

    def test_hello_retries_one_lost_ack(self) -> None:
        port = simulator_port(self.schemas)
        port.drop_response_once.add(MessageType.HELLO_ACK)
        client = GatewayClient(port, timeout_s=0.001)
        client.hello()
        self.assertEqual(2, sum(request.message_type == MessageType.HELLO
                                for request in port.requests))

    def test_hello_polls_same_session_until_gateway_available(self) -> None:
        port = simulator_port(self.schemas)
        port.available_override = False
        original = port._handle
        hello_count = 0

        def recovering(request):
            nonlocal hello_count
            response = original(request)
            if request.message_type == MessageType.HELLO:
                hello_count += 1
                if hello_count == 1:
                    port.available_override = None
            return response

        port._handle = recovering
        client = GatewayClient(port, timeout_s=0.001, hello_recovery_s=0.2)
        client.hello()
        hellos = [request for request in port.requests
                  if request.message_type == MessageType.HELLO]
        self.assertEqual(2, len(hellos))
        self.assertEqual(1, len({request.session for request in hellos}))
        self.assertEqual(2, len({request.sequence for request in hellos}))

    def test_missing_board_is_reported(self) -> None:
        port = simulator_port(self.schemas)
        port.target_mask = 0x07
        with self.assertRaisesRegex(GatewayError, "mask=0x07"):
            GatewayClient(port, timeout_s=0.001,
                          hello_recovery_s=0.0).hello()

    def test_invalid_runtime_is_rejected(self) -> None:
        port = simulator_port(self.schemas)
        blob = port.runtime[2]
        port.runtime[2] = RuntimeBlob(replace(blob.meta, valid=False), b"")
        client = GatewayClient(port, timeout_s=0.01)
        client.hello()
        snapshot = client.read_snapshot()
        self.assertNotIn(2, snapshot.runtime)
        self.assertTrue(any(item["core_id"] == 2
                            for item in snapshot.runtime_errors))
        profiles, diagnostics = profiles_from_snapshot(snapshot, self.schemas)
        self.assertEqual(5, len(profiles))
        self.assertEqual([None], [source for source, _entries, _reason
                                  in diagnostics])

    def test_loaded_runtime_provenance_is_accepted(self) -> None:
        port = simulator_port(self.schemas)
        blob = port.runtime[0]
        port.runtime[0] = RuntimeBlob(replace(
            blob.meta, source_slot=1, transaction_id=0x12345678), blob.data)
        client = GatewayClient(port, timeout_s=0.01)
        client.hello()
        meta = client.read_runtime_meta(0)
        self.assertEqual(1, meta.source_slot)
        self.assertEqual(0x12345678, meta.transaction_id)

    def test_invalid_runtime_source_slot_is_rejected(self) -> None:
        port = simulator_port(self.schemas)
        blob = port.runtime[0]
        port.runtime[0] = RuntimeBlob(replace(blob.meta, source_slot=6),
                                      blob.data)
        client = GatewayClient(port, timeout_s=0.01)
        client.hello()
        with self.assertRaisesRegex(GatewayError, "META来源或保留字段非法"):
            client.read_runtime_meta(0)

    def test_runtime_only_capability_is_rejected_before_reads(self) -> None:
        port = simulator_port(self.schemas)
        port.capabilities = CAP_READ
        with self.assertRaisesRegex(GatewayError, "capabilities=0x00000001"):
            GatewayClient(port, timeout_s=0.01).hello()
        self.assertEqual(1, sum(request.message_type == MessageType.HELLO
                                for request in port.requests))
        self.assertFalse(any(request.message_type == MessageType.READ_META
                             for request in port.requests))

    def test_one_bad_slot_does_not_block_other_slots_or_runtime(self) -> None:
        port = simulator_port(self.schemas)
        del port.library[(3, 2)]
        client = GatewayClient(port, timeout_s=0.01)
        client.hello()
        snapshot = client.read_snapshot()
        profiles, diagnostics = profiles_from_snapshot(snapshot, self.schemas)
        self.assertEqual(5, len(profiles))
        self.assertEqual([2], [slot for slot, _entries, _reason in diagnostics])
        self.assertEqual(set(range(5)), set(snapshot.runtime))

    def test_meta_change_during_read_is_rejected(self) -> None:
        port = simulator_port(self.schemas)
        client = GatewayClient(port, timeout_s=0.01)
        client.hello()
        original = client.read_runtime_meta
        calls = 0

        def changing(core_id):
            nonlocal calls
            calls += 1
            meta = original(core_id)
            if calls > 5 and core_id == 4:
                meta = replace(meta, generation=meta.generation + 1)
            return meta

        client.read_runtime_meta = changing
        snapshot = client.read_snapshot()
        self.assertNotIn(4, snapshot.runtime)
        self.assertTrue(any("身份发生变化" in item["error"]
                            for item in snapshot.runtime_errors))


class CsvAndSourceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.schemas = load_schemas(SCHEMAS)
        cls.profile = current_source_profile(cls.schemas)

    def test_runtime_snapshot_becomes_one_complete_csv(self) -> None:
        port = simulator_port(self.schemas)
        client = GatewayClient(port, timeout_s=0.01)
        client.hello()
        profiles, diagnostics = profiles_from_snapshot(
            client.read_snapshot(), self.schemas)
        self.assertEqual(6, len(profiles))
        self.assertEqual([], diagnostics)
        self.assertTrue(all(len(profile.records) == 352 for profile in profiles))
        with tempfile.TemporaryDirectory() as directory:
            capture, paths, diagnostic_paths = ProfileCapture.save(
                Path(directory), profiles, diagnostics)
            self.assertEqual(6, len(paths))
            self.assertEqual([], diagnostic_paths)
            self.assertTrue((capture / "capture.json").is_file())
            loaded = [ProfileCsv.load(path) for path in paths]
            self.assertEqual({("runtime", None),
                              *(("library", slot) for slot in range(1, 6))},
                             {(item.source_kind, item.source_slot)
                              for item in loaded})
            for item in loaded:
                validate_profile(item, self.schemas)

    def test_abnormal_slot_is_json_and_capture_publish_is_atomic(self) -> None:
        port = simulator_port(self.schemas)
        del port.library[(4, 5)]
        client = GatewayClient(port, timeout_s=0.01)
        client.hello()
        profiles, diagnostics = profiles_from_snapshot(
            client.read_snapshot(), self.schemas)
        with tempfile.TemporaryDirectory() as directory:
            capture, paths, diagnostic_paths = ProfileCapture.save(
                Path(directory), profiles, diagnostics)
            self.assertEqual(5, len(paths))
            self.assertEqual(1, len(diagnostic_paths))
            payload = json.loads(diagnostic_paths[0].read_text(encoding="utf-8"))
            self.assertEqual(5, payload["source_slot"])
            manifest = json.loads((capture / "capture.json").read_text(
                encoding="utf-8"))
            self.assertTrue(manifest["complete"])
            self.assertEqual(5, manifest["profile_count"])
            self.assertEqual(1, manifest["diagnostic_count"])

    def test_abnormal_runtime_is_json_and_slots_still_publish(self) -> None:
        port = simulator_port(self.schemas)
        blob = port.runtime[3]
        port.runtime[3] = RuntimeBlob(replace(blob.meta, valid=False), b"")
        client = GatewayClient(port, timeout_s=0.01)
        client.hello()
        profiles, diagnostics = profiles_from_snapshot(
            client.read_snapshot(), self.schemas)
        with tempfile.TemporaryDirectory() as directory:
            capture, paths, diagnostic_paths = ProfileCapture.save(
                Path(directory), profiles, diagnostics)
            self.assertEqual(5, len(paths))
            self.assertEqual(1, len(diagnostic_paths))
            self.assertEqual("runtime.json", diagnostic_paths[0].name)
            payload = json.loads(diagnostic_paths[0].read_text(
                encoding="utf-8"))
            self.assertEqual("runtime", payload["source_kind"])
            self.assertIsNone(payload["source_slot"])
            self.assertTrue((capture / "capture.json").is_file())

    def test_all_six_diagnostics_can_publish_zero_complete_sets(self) -> None:
        port = simulator_port(self.schemas)
        port.library.clear()
        for core_id, blob in list(port.runtime.items()):
            port.runtime[core_id] = RuntimeBlob(
                replace(blob.meta, valid=False), b"")
        client = GatewayClient(port, timeout_s=0.01)
        client.hello()
        profiles, diagnostics = profiles_from_snapshot(
            client.read_snapshot(), self.schemas)
        self.assertEqual([], profiles)
        self.assertEqual(6, len(diagnostics))
        with tempfile.TemporaryDirectory() as directory:
            capture, paths, diagnostic_paths = ProfileCapture.save(
                Path(directory), profiles, diagnostics)
            self.assertEqual([], paths)
            self.assertEqual(6, len(diagnostic_paths))
            manifest = json.loads((capture / "capture.json").read_text(
                encoding="utf-8"))
            self.assertEqual(0, manifest["profile_count"])
            self.assertEqual(6, manifest["diagnostic_count"])

    def test_failed_capture_is_not_partially_visible(self) -> None:
        port = simulator_port(self.schemas)
        client = GatewayClient(port, timeout_s=0.01)
        client.hello()
        profiles, diagnostics = profiles_from_snapshot(
            client.read_snapshot(), self.schemas)
        original = ProfileCsv.save
        calls = 0

        def fail_second(profile, path):
            nonlocal calls
            calls += 1
            if calls == 2:
                raise OSError("disk")
            return original(profile, path)

        with tempfile.TemporaryDirectory() as directory, \
                mock.patch.object(ProfileCsv, "save", side_effect=fail_second):
            with self.assertRaisesRegex(OSError, "disk"):
                ProfileCapture.save(Path(directory), profiles, diagnostics)
            captures = Path(directory) / "captures"
            self.assertEqual([], [path for path in captures.iterdir()
                                  if not path.name.startswith(".")])

    def test_v5_v6_csv_ignore_retired_transaction_id(self) -> None:
        for version in (5, 6):
            with self.subTest(version=version), \
                    tempfile.TemporaryDirectory() as directory:
                path = Path(directory) / f"legacy-v{version}.csv"
                ProfileCsv.save(self.profile, path)
                with path.open("r", encoding="utf-8", newline="") as stream:
                    rows = list(csv.DictReader(stream))
                fieldnames = [*rows[0].keys(), "transaction_id"]
                with path.open("w", encoding="utf-8", newline="") as stream:
                    writer = csv.DictWriter(stream, fieldnames=fieldnames)
                    writer.writeheader()
                    for row in rows:
                        row["format_version"] = str(version)
                        row["transaction_id"] = "123456"
                        writer.writerow(row)
                loaded = ProfileCsv.load(path)
                validate_profile(loaded, self.schemas)
                self.assertEqual(self.profile.records, loaded.records)

    def test_current_defaults_build_no_source_updates(self) -> None:
        updates = build_update(ROOT, self.profile, SCHEMAS)
        self.assertEqual({}, updates)

    def test_changed_csv_builds_only_bound_source_files(self) -> None:
        record = next(item for item in self.profile.records
                      if item.record_class == "parameter" and item.value_type == "u8")
        changed_raw = "01" if record.raw_hex != "01" else "00"
        changed = replace(record, raw_hex=changed_raw,
                          value=str(struct.unpack("<B", bytes.fromhex(changed_raw))[0]))
        profile = SystemProfile([
            changed if item == record else item for item in self.profile.records])
        # CRC metadata belongs to the captured Flash image. Source synchronization
        # validates raw field identity, while build_update only emits bound macros.
        updates = build_update(ROOT, profile, SCHEMAS)
        self.assertTrue(updates)
        self.assertTrue(all(path.resolve().is_relative_to(ROOT.resolve())
                            for path in updates))

    def test_source_update_is_atomic_and_rolls_back_failed_verification(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            repo = Path(directory).resolve()
            target = repo / "defaults.h"
            journal = repo / ".journal"
            target.write_bytes(b"before\n")
            apply_atomic({target: b"after\n"}, journal,
                         verify=lambda: self.assertEqual(
                             b"after\n", target.read_bytes()),
                         repo_root=repo, allowed_targets={target})
            self.assertEqual(b"after\n", target.read_bytes())
            with self.assertRaisesRegex(RuntimeError, "verify failed"):
                apply_atomic({target: b"broken\n"}, journal,
                             verify=lambda: (_ for _ in ()).throw(
                                 RuntimeError("verify failed")),
                             repo_root=repo, allowed_targets={target})
            self.assertEqual(b"after\n", target.read_bytes())
            self.assertEqual([], list(journal.glob("txn-*")))

    def test_source_update_rejects_external_change_after_build(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            repo = Path(directory).resolve()
            target = repo / "defaults.h"
            journal = repo / ".journal"
            target.write_bytes(b"before\n")
            updates = UpdateSet()
            updates[target] = b"after\n"
            updates.originals[target] = b"before\n"
            target.write_bytes(b"external\n")
            with self.assertRaisesRegex(RuntimeError, "生成更新后被修改"):
                apply_atomic(updates, journal, repo_root=repo,
                             allowed_targets={target})
            self.assertEqual(b"external\n", target.read_bytes())
            self.assertEqual([], list(journal.glob("txn-*")))

    def test_source_update_rejects_target_outside_repo(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory).resolve()
            repo = root / "repo"
            repo.mkdir()
            allowed = repo / "defaults.h"
            target = root / "outside.h"
            allowed.write_bytes(b"allowed\n")
            target.write_bytes(b"outside\n")
            with self.assertRaisesRegex(ValueError, "越出仓库"):
                apply_atomic({target: b"changed\n"}, repo / ".journal",
                             repo_root=repo, allowed_targets={allowed})
            self.assertEqual(b"outside\n", target.read_bytes())

    def test_source_recovery_obeys_durable_decision(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            repo = Path(directory).resolve()
            target = repo / "defaults.h"
            journal = repo / ".journal"
            before = b"before\n"
            after = b"after\n"

            def install(state: str, current: bytes) -> Path:
                transaction = journal / f"txn-{state}"
                transaction.mkdir(parents=True)
                target.write_bytes(current)
                (transaction / "000.bak").write_bytes(before)
                (transaction / "000.new").write_bytes(after)
                manifest = {
                    "format_version": 2,
                    "transaction_id": state,
                    "state": state,
                    "repo_root": str(repo),
                    "files": [{
                        "target": str(target),
                        "backup": "000.bak",
                        "replacement": "000.new",
                        "before_sha256": hashlib.sha256(before).hexdigest(),
                        "after_sha256": hashlib.sha256(after).hexdigest(),
                    }],
                }
                (transaction / "manifest.json").write_text(
                    json.dumps(manifest), encoding="utf-8")
                return transaction

            prepared = install("prepared", after)
            self.assertEqual(["prepared"], recover_atomic(
                journal, repo_root=repo, allowed_targets={target}))
            self.assertEqual(before, target.read_bytes())
            self.assertFalse(prepared.exists())

            committed = install("committed", before)
            self.assertEqual(["committed"], recover_atomic(
                journal, repo_root=repo, allowed_targets={target}))
            self.assertEqual(after, target.read_bytes())
            self.assertFalse(committed.exists())


if __name__ == "__main__":
    unittest.main()
