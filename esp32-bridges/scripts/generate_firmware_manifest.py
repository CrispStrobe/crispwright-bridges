#!/usr/bin/env python3
"""Generate a Web Serial SLIP & esp32sim.wasm firmware manifest for ESP32 bridges.

Reads declared ``[env:*]`` targets from ``esp32-bridges/firmware/platformio.ini``,
validates chip/protocol metadata, discovers compiled ``.bin`` and ``.elf``
artifacts, computes SHA-256 checksums and file sizes, and emits
``firmware-manifest.json`` (schemaVersion 1).

Python 3 standard library only — zero external dependencies.
"""

from __future__ import annotations

import argparse
import configparser
import datetime
import hashlib
import json
import os
import re
import sys
from pathlib import Path
from typing import Any

SCHEMA_VERSION = 1
GENERATOR_ID = "esp32-bridges/scripts/generate_firmware_manifest.py"
DEFAULT_PLATFORMIO_INI = (
    Path(__file__).resolve().parent.parent / "firmware" / "platformio.ini"
)

# Board ID -> Espressif chip family understood by esptool / Web Serial SLIP / esp32sim.wasm.
BOARD_TO_CHIP: dict[str, str] = {
    "esp32dev": "esp32",
    "esp32doit-devkit-v1": "esp32",
    "esp32-c3-devkitm-1": "esp32c3",
    "esp32-s3-devkitc-1": "esp32s3",
    "esp32-s2-saola-1": "esp32s2",
    "esp32-c6-devkitc-1": "esp32c6",
}

CHIP_DISPLAY_NAME: dict[str, str] = {
    "esp32": "ESP32",
    "esp32c3": "ESP32-C3",
    "esp32s3": "ESP32-S3",
    "esp32s2": "ESP32-S2",
    "esp32c6": "ESP32-C6",
}

# Standard esptool / Web Serial SLIP flash offsets per chip family.
CHIP_FLASH_OFFSETS: dict[str, dict[str, str]] = {
    "esp32": {
        "merged": "0x0",
        "bootloader": "0x1000",
        "partitions": "0x8000",
        "boot_app0": "0xe000",
        "app": "0x10000",
    },
    "esp32c3": {
        "merged": "0x0",
        "bootloader": "0x0",
        "partitions": "0x8000",
        "boot_app0": "0xe000",
        "app": "0x10000",
    },
    "esp32s3": {
        "merged": "0x0",
        "bootloader": "0x0",
        "partitions": "0x8000",
        "boot_app0": "0xe000",
        "app": "0x10000",
    },
    "esp32s2": {
        "merged": "0x0",
        "bootloader": "0x1000",
        "partitions": "0x8000",
        "boot_app0": "0xe000",
        "app": "0x10000",
    },
    "esp32c6": {
        "merged": "0x0",
        "bootloader": "0x0",
        "partitions": "0x8000",
        "boot_app0": "0xe000",
        "app": "0x10000",
    },
}

# Compile-time -DBW_TARGET_* macro -> (human-readable role title, protocol identifiers).
TARGET_MACRO_META: dict[str, tuple[str, list[str]]] = {
    "BW_TARGET_EV3": ("EV3 Classic-BT Bridge", ["ev3-bt", "ble-gatt"]),
    "BW_TARGET_NXT": ("NXT Classic-BT Bridge", ["nxt-bt", "ble-gatt"]),
    "BW_TARGET_RCX": ("RCX 38 kHz IR Bridge", ["rcx-ir", "ble-gatt"]),
    "BW_TARGET_PF": ("Power Functions 38 kHz IR Bridge", ["pf-ir", "ble-gatt"]),
    "BW_TARGET_IR_DUAL": (
        "Dual 38 kHz IR Bridge (RCX + Power Functions)",
        ["rcx-ir", "pf-ir", "ble-gatt"],
    ),
    "BW_TARGET_RF24_BLE_ADV": (
        "Mould King 4.0/6.0 BLE-Adv Bridge",
        ["mk-ble-adv", "ble-gatt"],
    ),
    "BW_TARGET_RF24_NRF24": (
        "nRF24L01+ 2.4 GHz GFSK Bridge",
        ["nrf24", "xn297", "ble-gatt"],
    ),
    "BW_TARGET_LWP3": ("LWP3 BLE Bridge", ["lwp3-ble", "ble-gatt"]),
}

_DEFINE_RE = re.compile(r"-D([A-Za-z_][A-Za-z0-9_]*)(?:=.*)?$")

# Deterministic ordering for file entries in the manifest.
ROLE_ORDER = ("merged", "app", "bootloader", "partitions", "boot_app0", "elf")


def infer_chip(board: str, env_id: str) -> str:
    """Resolve the Espressif chip family from a PlatformIO board or env name."""
    board_norm = board.strip().lower()
    if board_norm in BOARD_TO_CHIP:
        return BOARD_TO_CHIP[board_norm]
    for prefix, chip in (
        ("esp32-s3", "esp32s3"),
        ("esp32s3", "esp32s3"),
        ("esp32-c3", "esp32c3"),
        ("esp32c3", "esp32c3"),
        ("esp32-s2", "esp32s2"),
        ("esp32s2", "esp32s2"),
        ("esp32-c6", "esp32c6"),
        ("esp32c6", "esp32c6"),
        ("esp32", "esp32"),
    ):
        if board_norm.startswith(prefix) or env_id.lower().startswith(prefix):
            return chip
    raise ValueError(
        f"Unable to determine Espressif chip for env '{env_id}' (board='{board}')"
    )


def parse_build_defines(build_flags_raw: str) -> list[str]:
    """Extract macro names defined via -D<NAME>[=VAL] in PlatformIO build_flags."""
    defines: list[str] = []
    for token in build_flags_raw.split():
        match = _DEFINE_RE.match(token.strip())
        if match:
            defines.append(match.group(1))
    return defines


def parse_platformio_targets(ini_path: Path) -> list[dict[str, Any]]:
    """Parse and validate all ``[env:*]`` target definitions in ``platformio.ini``."""
    if not ini_path.is_file():
        raise FileNotFoundError(f"platformio.ini not found: {ini_path}")

    parser = configparser.ConfigParser(interpolation=None)
    parser.read(ini_path, encoding="utf-8")

    targets: list[dict[str, Any]] = []
    seen_ids: set[str] = set()

    for section in parser.sections():
        if not section.startswith("env:"):
            continue
        env_id = section[len("env:") :].strip()
        if not env_id:
            raise ValueError(f"Empty environment name in section [{section}]")
        if env_id in seen_ids:
            raise ValueError(f"Duplicate PlatformIO environment: {env_id}")
        seen_ids.add(env_id)

        board = parser.get(section, "board", fallback="").strip()
        if not board:
            raise ValueError(
                f"Environment '{env_id}' is missing required 'board' setting"
            )

        chip = infer_chip(board, env_id)
        if chip not in CHIP_FLASH_OFFSETS:
            raise ValueError(f"Unsupported chip '{chip}' for environment '{env_id}'")

        build_flags = parser.get(section, "build_flags", fallback="")
        defines = parse_build_defines(build_flags)

        matched_macros = [d for d in defines if d in TARGET_MACRO_META]
        if not matched_macros:
            raise ValueError(
                f"Environment '{env_id}' has no recognized BW_TARGET_* define in build_flags"
            )

        primary_macro = matched_macros[0]
        role_title, base_protocols = TARGET_MACRO_META[primary_macro]
        protocols: list[str] = []
        for macro in matched_macros:
            for proto in TARGET_MACRO_META[macro][1]:
                if proto not in protocols:
                    protocols.append(proto)
        if "BW_ENABLE_NRF24" in defines and "nrf24" not in protocols:
            protocols.append("nrf24")

        chip_label = CHIP_DISPLAY_NAME.get(chip, chip.upper())
        offsets = CHIP_FLASH_OFFSETS[chip]

        targets.append(
            {
                "id": env_id,
                "name": f"{chip_label} {role_title}",
                "chip": chip,
                "board": board,
                "protocols": protocols or list(base_protocols),
                "flashOffsets": dict(offsets),
            }
        )

    if not targets:
        raise ValueError(f"No [env:*] environments found in {ini_path}")

    return targets


def sha256_file(path: Path) -> str:
    """Compute the lowercase hex SHA-256 digest of a file."""
    h = hashlib.sha256()
    with path.open("rb") as fh:
        for chunk in iter(lambda: fh.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def discover_target_files(
    dist_dir: Path, target: dict[str, Any]
) -> list[dict[str, Any]]:
    """Discover built ``.bin`` and ``.elf`` files for a single target under ``dist_dir``.

    Supports both flat naming (``<id>.bin``, ``<id>-merged.bin``, ``<id>.elf``,
    ``<id>-bootloader.bin``, ``<id>-partitions.bin``) and per-target directory
    naming (``<id>/firmware.bin``, ``<id>/firmware-merged.bin``, ``<id>/firmware.elf``,
    ``<id>/bootloader.bin``, ``<id>/partitions.bin``).
    """
    env_id = target["id"]
    offsets = target["flashOffsets"]

    candidates_by_role: dict[str, list[Path]] = {
        "merged": [
            dist_dir / f"{env_id}-merged.bin",
            dist_dir / env_id / "firmware-merged.bin",
            dist_dir / env_id / f"{env_id}-merged.bin",
        ],
        "app": [
            dist_dir / f"{env_id}.bin",
            dist_dir / f"{env_id}-app.bin",
            dist_dir / env_id / "firmware.bin",
            dist_dir / env_id / f"{env_id}.bin",
        ],
        "bootloader": [
            dist_dir / f"{env_id}-bootloader.bin",
            dist_dir / env_id / "bootloader.bin",
        ],
        "partitions": [
            dist_dir / f"{env_id}-partitions.bin",
            dist_dir / env_id / "partitions.bin",
        ],
        "boot_app0": [
            dist_dir / f"{env_id}-boot_app0.bin",
            dist_dir / env_id / "boot_app0.bin",
        ],
        "elf": [
            dist_dir / f"{env_id}.elf",
            dist_dir / env_id / "firmware.elf",
            dist_dir / env_id / f"{env_id}.elf",
        ],
    }

    discovered: list[dict[str, Any]] = []
    for role in ROLE_ORDER:
        for candidate in candidates_by_role[role]:
            if candidate.is_file():
                rel_path = candidate.relative_to(dist_dir).as_posix()
                flash_offset = None if role == "elf" else offsets.get(role)
                discovered.append(
                    {
                        "role": role,
                        "path": rel_path,
                        "sha256": sha256_file(candidate),
                        "sizeBytes": candidate.stat().st_size,
                        "flashOffset": flash_offset,
                    }
                )
                break

    return discovered


def build_manifest(
    ini_path: Path,
    dist_dir: Path | None = None,
    version: str | None = None,
    strict: bool = False,
) -> dict[str, Any]:
    """Build the complete schemaVersion 1 firmware manifest dictionary."""
    raw_targets = parse_platformio_targets(ini_path)
    resolved_version = (
        version
        or os.environ.get("GITHUB_REF_NAME")
        or os.environ.get("GITHUB_SHA", "")[:12]
        or "dev"
    )

    manifest_targets: list[dict[str, Any]] = []
    missing_targets: list[str] = []

    for raw in raw_targets:
        files: list[dict[str, Any]] = []
        if dist_dir is not None:
            files = discover_target_files(dist_dir, raw)
            if not files:
                missing_targets.append(raw["id"])

        offsets = raw["flashOffsets"]
        manifest_targets.append(
            {
                "id": raw["id"],
                "name": raw["name"],
                "chip": raw["chip"],
                "board": raw["board"],
                "protocols": raw["protocols"],
                "defaultFlashOffset": offsets["app"],
                "mergedFlashOffset": offsets["merged"],
                "bootloaderFlashOffset": offsets["bootloader"],
                "partitionsFlashOffset": offsets["partitions"],
                "files": files,
            }
        )

    if strict and dist_dir is not None and missing_targets:
        raise FileNotFoundError(
            f"No firmware artifacts found in '{dist_dir}' for targets: "
            + ", ".join(missing_targets)
        )

    generated_at = (
        datetime.datetime.now(datetime.timezone.utc)
        .replace(microsecond=0)
        .isoformat()
        .replace("+00:00", "Z")
    )

    return {
        "schemaVersion": SCHEMA_VERSION,
        "generator": GENERATOR_ID,
        "generatedAt": generated_at,
        "version": resolved_version,
        "targets": manifest_targets,
    }


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(
        description=(
            "Validate ESP32 bridge PlatformIO targets and generate "
            "firmware-manifest.json for Web Serial SLIP & esp32sim.wasm."
        )
    )
    ap.add_argument(
        "--platformio-ini",
        type=Path,
        default=DEFAULT_PLATFORMIO_INI,
        help="Path to platformio.ini (default: esp32-bridges/firmware/platformio.ini)",
    )
    ap.add_argument(
        "--dist",
        type=Path,
        default=None,
        help="Directory containing compiled .bin and .elf firmware artifacts",
    )
    ap.add_argument(
        "--out",
        type=Path,
        default=None,
        help="Output path for firmware-manifest.json (use '-' for stdout)",
    )
    ap.add_argument(
        "--version",
        default=None,
        help="Firmware/release version string (default: GITHUB_REF_NAME or 'dev')",
    )
    ap.add_argument(
        "--validate",
        "--dry-run",
        dest="dry_run",
        action="store_true",
        help="Validate platformio.ini target definitions without requiring built artifacts",
    )
    ap.add_argument(
        "--strict",
        action="store_true",
        help="Fail if --dist is given and any declared target has no discovered artifacts",
    )
    ap.add_argument(
        "--list-envs",
        action="store_true",
        help="Print each declared PlatformIO environment ID and chip (tab-separated) and exit",
    )
    args = ap.parse_args(argv)

    if args.list_envs:
        targets = parse_platformio_targets(args.platformio_ini)
        for target in targets:
            print(
                f"{target['id']}\t{target['chip']}\t{target['flashOffsets']['bootloader']}"
            )
        return 0

    dist_dir = None if args.dry_run else args.dist
    if dist_dir is not None and not dist_dir.is_dir():
        print(f"error: --dist directory does not exist: {dist_dir}", file=sys.stderr)
        return 1

    manifest = build_manifest(
        ini_path=args.platformio_ini,
        dist_dir=dist_dir,
        version=args.version,
        strict=args.strict and not args.dry_run,
    )
    payload = json.dumps(manifest, indent=2) + "\n"

    if args.out is None:
        if args.dry_run:
            print(
                f"Validated {len(manifest['targets'])} ESP32 firmware targets from "
                f"{args.platformio_ini}"
            )
            return 0
        sys.stdout.write(payload)
        return 0

    if str(args.out) == "-":
        sys.stdout.write(payload)
        return 0

    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(payload, encoding="utf-8")
    print(
        f"Wrote {args.out} ({len(manifest['targets'])} targets, "
        f"{sum(len(t['files']) for t in manifest['targets'])} files)"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
