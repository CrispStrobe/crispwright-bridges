"""Unit tests for ESP32 bridge firmware manifest generation and PlatformIO validation."""

from __future__ import annotations

import hashlib
import importlib.util
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
SCRIPT_PATH = REPO_ROOT / "esp32-bridges" / "scripts" / "generate_firmware_manifest.py"
PLATFORMIO_INI = REPO_ROOT / "esp32-bridges" / "firmware" / "platformio.ini"


def _load_manifest_module():
    spec = importlib.util.spec_from_file_location(
        "generate_firmware_manifest", SCRIPT_PATH
    )
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


manifest_mod = _load_manifest_module()


class TestEsp32FirmwareManifest(unittest.TestCase):
    """Validate PlatformIO targets and Web Serial SLIP / esp32sim.wasm manifest output."""

    def test_all_platformio_envs_are_valid_and_recognized(self):
        targets = manifest_mod.parse_platformio_targets(PLATFORMIO_INI)
        target_by_id = {t["id"]: t for t in targets}

        expected_envs = {
            "esp32-ev3-bridge": ("esp32", "ev3-bt", "0x1000"),
            "esp32-nxt-bridge": ("esp32", "nxt-bt", "0x1000"),
            "esp32-rcx-bridge": ("esp32", "pf-ir", "0x1000"),
            "esp32c3-rcx-bridge": ("esp32c3", "pf-ir", "0x0"),
            "esp32s3-rcx-bridge": ("esp32s3", "pf-ir", "0x0"),
            "esp32-mk-adv-bridge": ("esp32", "mk-ble-adv", "0x1000"),
            "esp32c3-mk-adv-bridge": ("esp32c3", "mk-ble-adv", "0x0"),
            "esp32-nrf24-bridge": ("esp32", "nrf24", "0x1000"),
        }

        self.assertEqual(set(target_by_id.keys()), set(expected_envs.keys()))

        for env_id, (
            expected_chip,
            expected_proto,
            expected_boot_offset,
        ) in expected_envs.items():
            target = target_by_id[env_id]
            self.assertEqual(target["chip"], expected_chip)
            self.assertIn(expected_proto, target["protocols"])
            self.assertIn("ble-gatt", target["protocols"])
            self.assertEqual(target["flashOffsets"]["app"], "0x10000")
            self.assertEqual(target["flashOffsets"]["merged"], "0x0")
            self.assertEqual(target["flashOffsets"]["partitions"], "0x8000")
            self.assertEqual(target["flashOffsets"]["bootloader"], expected_boot_offset)

    def test_validate_dry_run_cli_succeeds_without_built_artifacts(self):
        proc = subprocess.run(
            [sys.executable, str(SCRIPT_PATH), "--validate"],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(proc.returncode, 0, msg=proc.stderr)
        self.assertIn("Validated 8 ESP32 firmware targets", proc.stdout)

    def test_manifest_generation_computes_exact_sha256_sizes_and_offsets(self):
        with tempfile.TemporaryDirectory() as tmp:
            dist = Path(tmp) / "dist"
            dist.mkdir()
            out_path = dist / "firmware-manifest.json"

            # Populate synthetic .bin (app + merged + bootloader + partitions) and .elf files
            # for every declared PlatformIO environment.
            targets = manifest_mod.parse_platformio_targets(PLATFORMIO_INI)
            expected_hashes: dict[tuple[str, str], tuple[str, int]] = {}

            for idx, target in enumerate(targets):
                env_id = target["id"]
                payloads = {
                    "merged": f"merged-image-{env_id}-{idx}".encode(),
                    "app": f"app-binary-{env_id}-{idx}".encode() * 17,
                    "bootloader": f"boot-{env_id}".encode(),
                    "partitions": f"part-{env_id}".encode(),
                    "elf": b"\x7fELF" + f"-{env_id}-{idx}".encode() * 11,
                }
                filenames = {
                    "merged": f"{env_id}-merged.bin",
                    "app": f"{env_id}.bin",
                    "bootloader": f"{env_id}-bootloader.bin",
                    "partitions": f"{env_id}-partitions.bin",
                    "elf": f"{env_id}.elf",
                }
                for role, data in payloads.items():
                    file_path = dist / filenames[role]
                    file_path.write_bytes(data)
                    expected_hashes[(env_id, role)] = (
                        hashlib.sha256(data).hexdigest(),
                        len(data),
                    )

            proc = subprocess.run(
                [
                    sys.executable,
                    str(SCRIPT_PATH),
                    "--dist",
                    str(dist),
                    "--out",
                    str(out_path),
                    "--version",
                    "v1.2.3",
                    "--strict",
                ],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(proc.returncode, 0, msg=proc.stderr)
            self.assertTrue(out_path.is_file())

            manifest = json.loads(out_path.read_text(encoding="utf-8"))
            self.assertEqual(manifest["schemaVersion"], 1)
            self.assertEqual(manifest["version"], "v1.2.3")
            self.assertEqual(len(manifest["targets"]), len(targets))

            for entry in manifest["targets"]:
                env_id = entry["id"]
                chip = entry["chip"]
                files_by_role = {f["role"]: f for f in entry["files"]}
                self.assertEqual(
                    set(files_by_role.keys()),
                    {"merged", "app", "bootloader", "partitions", "elf"},
                )

                for role, file_entry in files_by_role.items():
                    exp_sha, exp_size = expected_hashes[(env_id, role)]
                    self.assertEqual(file_entry["sha256"], exp_sha)
                    self.assertEqual(file_entry["sizeBytes"], exp_size)
                    self.assertFalse(file_entry["path"].startswith("/"))

                self.assertEqual(files_by_role["merged"]["flashOffset"], "0x0")
                self.assertEqual(files_by_role["app"]["flashOffset"], "0x10000")
                self.assertEqual(files_by_role["partitions"]["flashOffset"], "0x8000")
                expected_boot = "0x1000" if chip == "esp32" else "0x0"
                self.assertEqual(
                    files_by_role["bootloader"]["flashOffset"], expected_boot
                )
                self.assertIsNone(files_by_role["elf"]["flashOffset"])

    def test_strict_mode_fails_when_artifacts_are_missing(self):
        with tempfile.TemporaryDirectory() as tmp:
            dist = Path(tmp) / "empty_dist"
            dist.mkdir()
            with self.assertRaises(FileNotFoundError):
                manifest_mod.build_manifest(PLATFORMIO_INI, dist_dir=dist, strict=True)

    def test_subdirectory_layout_discovery(self):
        with tempfile.TemporaryDirectory() as tmp:
            dist = Path(tmp) / "nested"
            env_dir = dist / "esp32s3-rcx-bridge"
            env_dir.mkdir(parents=True)
            app_bytes = b"\xe9\x00\x02\x00esp32s3-app"
            elf_bytes = b"\x7fELFesp32s3-elf"
            (env_dir / "firmware.bin").write_bytes(app_bytes)
            (env_dir / "firmware.elf").write_bytes(elf_bytes)

            manifest = manifest_mod.build_manifest(
                PLATFORMIO_INI, dist_dir=dist, strict=False
            )
            s3_entry = next(
                t for t in manifest["targets"] if t["id"] == "esp32s3-rcx-bridge"
            )
            files_by_role = {f["role"]: f for f in s3_entry["files"]}
            self.assertEqual(
                files_by_role["app"]["path"], "esp32s3-rcx-bridge/firmware.bin"
            )
            self.assertEqual(
                files_by_role["app"]["sha256"], hashlib.sha256(app_bytes).hexdigest()
            )
            self.assertEqual(files_by_role["app"]["flashOffset"], "0x10000")
            self.assertEqual(
                files_by_role["elf"]["path"], "esp32s3-rcx-bridge/firmware.elf"
            )
            self.assertEqual(
                files_by_role["elf"]["sha256"], hashlib.sha256(elf_bytes).hexdigest()
            )
            self.assertIsNone(files_by_role["elf"]["flashOffset"])


if __name__ == "__main__":
    unittest.main()
