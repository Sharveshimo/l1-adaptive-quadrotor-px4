#!/usr/bin/env python3
from __future__ import annotations

import argparse
import hashlib
import json
import os
import subprocess
import sys
from datetime import datetime, timezone
from pathlib import Path
from typing import Any


REPO = Path.home() / "PX4-Autopilot"
ROOTFS = REPO / "build" / "px4_sitl_default" / "rootfs"

# POSIX SITL runs with ROOTFS as its working directory. PX4_STORAGEDIR resolves
# to that directory, so logger_topics.txt must be under ROOTFS/etc/logging.
LOGGER_TOPICS = ROOTFS / "etc" / "logging" / "logger_topics.txt"

EXPECTED_BRANCH = "l1-moment-active-phase2b"
EXPECTED_HEAD = "77ef9c0e84ed272efee6130a01b1aa85412d61e5"

STATE_DIR = (
    Path.home()
    / ".local"
    / "state"
    / "l1_phase2b_rootfs_debug_logging_v2"
)
METADATA = STATE_DIR / "metadata.json"
BACKUP = STATE_DIR / "logger_topics.txt.backup"

OLD_WRONG_STATE_DIR = (
    Path.home()
    / ".local"
    / "state"
    / "l1_phase2b_multi_debug_logging_v1"
)
OLD_WRONG_FILE = (
    ROOTFS
    / "fs"
    / "microsd"
    / "etc"
    / "logging"
    / "logger_topics.txt"
)

CONFIG_BYTES = (
    b"# Phase 2B L1 telemetry: log every debug_array instance at full rate\n"
    b"debug_array 0\n"
)


class ConfigError(RuntimeError):
    pass


def run(command: list[str]) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        command,
        cwd=str(REPO),
        text=True,
        capture_output=True,
        check=True,
    )


def sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def sha256_file(path: Path) -> str:
    return sha256_bytes(path.read_bytes())


def atomic_write(path: Path, data: bytes) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name + ".l1_logging_tmp")
    temporary.write_bytes(data)
    os.replace(temporary, path)


def verify_repository() -> None:
    if not (REPO / ".git").exists():
        raise ConfigError(f"PX4 repository not found at {REPO}")

    branch = run(["git", "branch", "--show-current"]).stdout.strip()
    head = run(["git", "rev-parse", "HEAD"]).stdout.strip()

    if branch != EXPECTED_BRANCH:
        raise ConfigError(
            f"Wrong branch: expected {EXPECTED_BRANCH}, got {branch}"
        )

    if head != EXPECTED_HEAD:
        raise ConfigError(
            f"Wrong HEAD: expected {EXPECTED_HEAD}, got {head}"
        )

    if not ROOTFS.is_dir():
        raise ConfigError(
            "PX4 SITL rootfs does not exist. Run make px4_sitl_default first."
        )

    # These are runtime-storage artifacts in this SITL layout.
    if not (ROOTFS / "log").is_dir():
        raise ConfigError(
            f"Expected SITL runtime log directory is missing: {ROOTFS / 'log'}"
        )


def load_metadata() -> dict[str, Any]:
    if not METADATA.is_file():
        raise ConfigError(f"Metadata missing: {METADATA}")

    try:
        return json.loads(METADATA.read_text())
    except (OSError, json.JSONDecodeError) as error:
        raise ConfigError("Metadata is unreadable") from error


def print_common_status() -> None:
    print(f"Repository: {REPO}")
    print(f"Runtime rootfs: {ROOTFS}")
    print(f"Correct logger topics file: {LOGGER_TOPICS}")
    print(f"Old wrong-path file: {OLD_WRONG_FILE}")
    print(f"Old wrong-path state exists: {int(OLD_WRONG_STATE_DIR.exists())}")
    print(f"Old wrong-path file exists: {int(OLD_WRONG_FILE.is_file())}")


def status() -> None:
    verify_repository()
    print_common_status()

    exists = LOGGER_TOPICS.is_file()
    configured = exists and LOGGER_TOPICS.read_bytes() == CONFIG_BYTES

    print(f"Correct file exists: {int(exists)}")
    print(f"Configured exactly: {int(configured)}")
    print(f"Backup exists: {int(BACKUP.is_file())}")
    print(f"Metadata exists: {int(METADATA.is_file())}")

    if exists:
        print(f"Correct file SHA256: {sha256_file(LOGGER_TOPICS)}")
        print("Correct file contents:")
        print(LOGGER_TOPICS.read_text(), end="")

    if (
        configured
        and METADATA.is_file()
        and (
            BACKUP.is_file()
            or load_metadata().get("original_file_existed") is False
        )
        and not OLD_WRONG_STATE_DIR.exists()
        and not OLD_WRONG_FILE.exists()
    ):
        print("STATE: ROOTFS_MULTI_INSTANCE_DEBUG_LOGGING_APPLIED")
    elif (
        not exists
        and not BACKUP.exists()
        and not METADATA.exists()
        and not OLD_WRONG_STATE_DIR.exists()
        and not OLD_WRONG_FILE.exists()
    ):
        print("STATE: CLEAN_NO_CUSTOM_LOGGER_TOPICS")
    elif OLD_WRONG_STATE_DIR.exists() or OLD_WRONG_FILE.exists():
        print("STATE: OLD_WRONG_PATH_CONFIGURATION_PRESENT")
    else:
        print("STATE: UNEXPECTED")


def apply() -> None:
    verify_repository()

    if OLD_WRONG_STATE_DIR.exists() or OLD_WRONG_FILE.exists():
        raise ConfigError(
            "Old wrong-path configuration still exists. Run:\n"
            "python3 ~/configure_l1_multi_instance_logging_fixed_v1.py restore"
        )

    if STATE_DIR.exists() or METADATA.exists() or BACKUP.exists():
        raise ConfigError(
            "Existing v2 configuration state found. Run status before continuing."
        )

    original_exists = LOGGER_TOPICS.is_file()
    original_bytes = LOGGER_TOPICS.read_bytes() if original_exists else b""

    if original_exists and original_bytes == CONFIG_BYTES:
        raise ConfigError(
            "The exact correct-path configuration already exists but has no "
            "managed v2 state."
        )

    STATE_DIR.mkdir(parents=True, exist_ok=False)

    try:
        if original_exists:
            atomic_write(BACKUP, original_bytes)

        metadata = {
            "schema_version": 2,
            "created_utc": datetime.now(timezone.utc).isoformat(),
            "repository": str(REPO),
            "runtime_rootfs": str(ROOTFS),
            "logger_topics_path": str(LOGGER_TOPICS),
            "original_file_existed": original_exists,
            "original_sha256": (
                sha256_bytes(original_bytes) if original_exists else None
            ),
            "configured_sha256": sha256_bytes(CONFIG_BYTES),
        }

        atomic_write(
            METADATA,
            (
                json.dumps(metadata, indent=2, sort_keys=True)
                + "\n"
            ).encode("utf-8"),
        )
        atomic_write(LOGGER_TOPICS, CONFIG_BYTES)

        if LOGGER_TOPICS.read_bytes() != CONFIG_BYTES:
            raise ConfigError("Post-write content verification failed")

    except Exception:
        if original_exists and BACKUP.is_file():
            atomic_write(LOGGER_TOPICS, BACKUP.read_bytes())
        elif LOGGER_TOPICS.exists():
            LOGGER_TOPICS.unlink()

        if METADATA.exists():
            METADATA.unlink()

        if BACKUP.exists():
            BACKUP.unlink()

        if STATE_DIR.exists():
            try:
                STATE_DIR.rmdir()
            except OSError:
                pass

        raise

    print_common_status()
    print(f"Correct file SHA256: {sha256_file(LOGGER_TOPICS)}")
    print("Configured contents:")
    print(LOGGER_TOPICS.read_text(), end="")
    print("APPLY: PASS")
    print(
        "IMPORTANT: Fully stop and restart the PX4 logger module after "
        "l1_quad_control is publishing."
    )


def restore() -> None:
    verify_repository()

    if not METADATA.is_file():
        raise ConfigError("No managed v2 logging configuration is installed")

    metadata = load_metadata()

    required = {
        "schema_version": 2,
        "repository": str(REPO),
        "runtime_rootfs": str(ROOTFS),
        "logger_topics_path": str(LOGGER_TOPICS),
        "configured_sha256": sha256_bytes(CONFIG_BYTES),
    }

    for key, expected in required.items():
        if metadata.get(key) != expected:
            raise ConfigError(
                f"Metadata mismatch for {key}: "
                f"expected {expected!r}, got {metadata.get(key)!r}"
            )

    if not LOGGER_TOPICS.is_file():
        raise ConfigError("Configured correct-path logger_topics.txt is missing")

    if LOGGER_TOPICS.read_bytes() != CONFIG_BYTES:
        raise ConfigError(
            "Current correct-path logger_topics.txt differs from the managed "
            "configuration"
        )

    original_existed = bool(metadata.get("original_file_existed"))

    if original_existed:
        if not BACKUP.is_file():
            raise ConfigError("Original logger_topics.txt backup is missing")

        backup_bytes = BACKUP.read_bytes()

        if sha256_bytes(backup_bytes) != metadata.get("original_sha256"):
            raise ConfigError("Backup hash does not match metadata")

        atomic_write(LOGGER_TOPICS, backup_bytes)
        BACKUP.unlink()
    else:
        LOGGER_TOPICS.unlink()

    METADATA.unlink()
    STATE_DIR.rmdir()

    print("Correct-path PX4 SITL logger_topics.txt restored.")
    print(f"Correct file exists: {int(LOGGER_TOPICS.is_file())}")
    print(f"Backup exists: {int(BACKUP.is_file())}")
    print(f"Metadata exists: {int(METADATA.is_file())}")
    print("RESTORE: PASS")


def main() -> int:
    parser = argparse.ArgumentParser(
        description=(
            "Manage the PX4 POSIX SITL logger_topics.txt at the actual "
            "PX4_STORAGEDIR path and enable all debug_array instances."
        )
    )
    parser.add_argument(
        "command",
        choices=("status", "apply", "restore"),
    )
    args = parser.parse_args()

    try:
        if args.command == "status":
            status()
        elif args.command == "apply":
            apply()
        else:
            restore()

        return 0

    except subprocess.CalledProcessError as error:
        print(
            f"ERROR: command failed: {' '.join(error.cmd)}",
            file=sys.stderr,
        )
        if error.stdout:
            print(error.stdout, file=sys.stderr)
        if error.stderr:
            print(error.stderr, file=sys.stderr)
        return 10

    except ConfigError as error:
        print(f"ERROR: {error}", file=sys.stderr)
        return 11

    except Exception as error:
        print(f"ERROR: unexpected failure: {error}", file=sys.stderr)
        return 12


if __name__ == "__main__":
    raise SystemExit(main())
