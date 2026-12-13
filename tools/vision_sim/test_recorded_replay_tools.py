#!/usr/bin/env python3
"""Recorded-replay helper and profile-contract regression tests."""

from __future__ import annotations

import json
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

ROOT = Path(__file__).resolve().parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from native_path_bridge import native_io_paths


class ProfileContractTests(unittest.TestCase):
    def test_profiles_distinguish_baseline_and_production(self) -> None:
        profiles = json.loads((ROOT / "recorded_replay_profiles.json").read_text(encoding="utf-8"))

        self.assertEqual(4, profiles["schemaVersion"])
        self.assertIn("no precision claim", profiles["scope"])
        self.assertIn("not bit-exact", profiles["fidelity"]["legacyCanny"])
        self.assertEqual("ee6c63a7", profiles["chevron"]["v27BaselineAtCommit"]["commit"])
        self.assertEqual(230, profiles["chevron"]["v27BaselineAtCommit"]["low"])
        v28 = profiles["chevron"]["v28RevertedProductionDefault"]
        self.assertEqual(110, v28["low"])
        self.assertEqual(40, v28["areaMin"])
        self.assertEqual(28.0, v28["huMax"])
        self.assertIn("reverted", v28["integration"])
        current = profiles["chevron"]["v32ProductionDefault"]
        self.assertEqual(230, current["low"])
        self.assertEqual(15, current["areaMin"])
        self.assertEqual(32.0, current["huMax"])
        self.assertEqual(100, current["orientationBrightMin"])
        self.assertEqual(0.05, current["orientationConfidenceMin"])
        self.assertIn("pending", current["integration"])

    def test_native_mirror_contract_matches_current_production_rules(self) -> None:
        canny_source = (ROOT / "native_canny" / "src" / "om_canny.c").read_text(encoding="utf-8")
        canny_main = (ROOT / "native_canny" / "app" / "main.c").read_text(encoding="utf-8")
        beacon_main = (ROOT / "native_beaconcc" / "app" / "main.c").read_text(encoding="utf-8")
        production_root = ROOT.parents[1] / "core1_cyt4bb7" / "project" / "code"
        production_canny = (production_root / "vision" / "om_canny.c").read_text(encoding="utf-8")
        production_config = (production_root / "config" / "configBeaconDetect.h").read_text(encoding="utf-8")
        core3_root = ROOT.parents[1] / "core3_cyt4bb7" / "project" / "code"
        core1_beacon = (production_root / "vision" / "om_beacon.c").read_text(encoding="utf-8")
        core3_beacon = (core3_root / "vision" / "om_beacon.c").read_text(encoding="utf-8")
        core0_config = (ROOT.parents[1] / "core0_cyt4bb7" / "project" / "code" /
                        "config" / "configVision.h").read_text(encoding="utf-8")

        self.assertIn("(magnitude > edge0) && (magnitude >= edge1)", canny_source)
        self.assertIn("(magnitude > edge0) && (magnitude >= edge1)", production_canny)
        self.assertIn("void cannySetThreshold", canny_source)
        self.assertIn("void cannySetThreshold", production_canny)
        self.assertIn("VISION_LEGACY_CANNY_LOW_DEFAULT  (150u)", production_config)
        self.assertIn("VISION_LEGACY_CANNY_HIGH_DEFAULT (200u)", production_config)
        self.assertIn("uint16_t thresholdLow = 150u", canny_main)
        self.assertIn("uint16_t thresholdHigh = 200u", canny_main)
        self.assertIn('getArgValue(argc, argv, "--low"), 150u', canny_main)
        self.assertIn('getArgValue(argc, argv, "--high"), 200u', canny_main)
        self.assertIn(r'\"firmwareIntegrated\":true', beacon_main)
        self.assertIn("VISION_BINARYCC_LOW_DEFAULT        (210u)", core0_config)
        self.assertIn("VISION_BINARYCC_AREA_MIN_DEFAULT   (15u)", core0_config)
        self.assertIn("VISION_BINARYCC_HU_MAX_DEFAULT     (32.0f)", core0_config)
        for source in (core1_beacon, core3_beacon):
            self.assertNotIn("BEACON_NEAR_CENTER_RADIUS_SQ", source)
            self.assertNotIn("beaconDedupeNearCenters", source)
            self.assertNotIn("beaconDetectGetRawCandidateCount", source)

    def test_core3_v8_explicit_codec_and_invalid_blob_reset(self) -> None:
        core3_root = ROOT.parents[1] / "core3_cyt4bb7" / "project" / "code"
        config = (core3_root / "config" / "configCore3VisionParams.h").read_text(encoding="utf-8")
        blob = (core3_root / "config" / "core3VisionParamsBlob.h").read_text(encoding="utf-8")
        persistence = (core3_root / "config" / "core3VisionParamsPersistence.c").read_text(encoding="utf-8")
        persistence_header = (core3_root / "config" / "core3VisionParamsPersistence.h").read_text(encoding="utf-8")
        storage_header = (core3_root / "config" / "core3VisionParamsStorage.h").read_text(encoding="utf-8")
        runtime = (core3_root / "app" / "core3Runtime.c").read_text(encoding="utf-8")

        for expected in (
            "CORE3_VISION_EXPOSURE_DEFAULT (300u)",
            "CORE3_VISION_HUD_PERIOD_DEFAULT_MS (200u)",
            "CORE3_VISION_HUD_PERIOD_MAX_MS     (200u)",
            "CORE3_VISION_PREVIEW_PERIOD_DEFAULT_MS (40u)",
            "CORE3_VISION_PREVIEW_PERIOD_MIN_MS     (40u)",
            "CORE3_VISION_STATS_PERIOD_DEFAULT_MS (1000u)",
        ):
            self.assertIn(expected, config)
        self.assertIn("CORE3_VISION_PARAMS_FLASH_VERSION (8u)", blob)
        self.assertIn("CORE3_VISION_PARAMS_PARAM_BYTES   (22u)", blob)
        self.assertIn("CORE3_VISION_PARAMS_BLOB_BYTES    (38u)", blob)
        self.assertIn("CORE3_VISION_PARAMS_LOAD_DEFAULTS_REWRITTEN", storage_header)
        self.assertNotIn("CORE3_VISION_PARAMS_LOAD_BAD_CRC", storage_header)
        self.assertIn("core3VisionParamsFlashSave", persistence)
        self.assertNotIn("migrateV6", persistence)
        self.assertNotIn("LOAD_V6_MIGRATED", storage_header)
        self.assertIn("CORE3_VISION_PARAMS_LOAD_DEFAULTS_REWRITTEN", runtime)
        self.assertNotIn("FLASH_SAME_LAYOUT_FIRST_VERSION", persistence)


class NativePathBridgeTests(unittest.TestCase):
    def test_unicode_input_and_output_are_staged_and_published(self) -> None:
        with tempfile.TemporaryDirectory() as root_text:
            root = Path(root_text)
            input_path = root / "中文输入" / "帧.pgm"
            output_path = root / "中文输出" / "掩码.pgm"
            input_path.parent.mkdir()
            input_path.write_bytes(b"input")

            with native_io_paths(input_path, output_path) as (native_input, native_output):
                self.assertTrue(native_input.exists())
                self.assertIsNotNone(native_output)
                self.assertTrue(str(native_input).isascii())
                self.assertTrue(str(native_output).isascii())
                assert native_output is not None
                native_output.write_bytes(b"mask")

            self.assertEqual(b"mask", output_path.read_bytes())
            self.assertFalse(native_input.exists())
            self.assertFalse(native_output.exists())

    def test_copy_failure_still_removes_temporary_input(self) -> None:
        with tempfile.TemporaryDirectory() as root_text:
            missing = Path(root_text) / "中文" / "missing.pgm"
            created: list[Path] = []
            real_named_temp = tempfile.NamedTemporaryFile

            def tracked_named_temp(*args: object, **kwargs: object):
                fp = real_named_temp(*args, **kwargs)
                created.append(Path(fp.name))
                return fp

            with mock.patch("native_path_bridge.tempfile.NamedTemporaryFile", side_effect=tracked_named_temp):
                with self.assertRaises(FileNotFoundError):
                    with native_io_paths(missing):
                        self.fail("missing input must fail before yield")

            self.assertTrue(created)
            self.assertTrue(all(not path.exists() for path in created))


if __name__ == "__main__":
    unittest.main()
