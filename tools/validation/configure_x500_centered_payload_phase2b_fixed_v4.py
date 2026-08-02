#!/usr/bin/env python3
from __future__ import annotations

import argparse
import hashlib
import json
import os
import re
import subprocess
import sys
from datetime import datetime, timezone
from pathlib import Path
from typing import Any


REPO = Path.home() / "PX4-Autopilot"
GZ_REL = Path("Tools/simulation/gz")
GZ = REPO / GZ_REL
MODEL_REL_GZ = Path("models/x500_base/model.sdf")
MODEL = GZ / MODEL_REL_GZ

EXPECTED_BRANCH = "l1-moment-active-phase2b"
EXPECTED_HEAD = "77ef9c0e84ed272efee6130a01b1aa85412d61e5"
EXPECTED_GZ_HEAD = "bb0b9cf974acf4f1bcb5f5fcf80b88841562dea9"
EXPECTED_NOMINAL_MODEL_SHA256 = (
    "e807dca3406f7cd5cb3d545898601c3ec17e0e5242e25cf467a69df1812cf436"
)

EXPECTED_PHASE2B_STATUS = sorted(
    [
        " M msg/L1MomentCorrection.msg",
        " M src/modules/l1_quad_control/L1FlightEnvelope.cpp",
        " M src/modules/l1_quad_control/L1FlightEnvelope.hpp",
        " M src/modules/l1_quad_control/L1QuadControl.cpp",
        " M src/modules/l1_quad_control/L1QuadControl.hpp",
        " M src/modules/mc_rate_control/CMakeLists.txt",
        " M src/modules/mc_rate_control/L1MomentHandoffDebug.hpp",
        " D src/modules/mc_rate_control/L1MomentShadowHandoff.cpp",
        " D src/modules/mc_rate_control/L1MomentShadowHandoff.hpp",
        " M src/modules/mc_rate_control/MulticopterRateControl.cpp",
        " M src/modules/mc_rate_control/MulticopterRateControl.hpp",
        "?? src/modules/mc_rate_control/L1MomentHandoff.cpp",
        "?? src/modules/mc_rate_control/L1MomentHandoff.hpp",
    ]
)

SUBMODULE_STATUS_LINE = f" M {GZ_REL.as_posix()}"
GZ_MODEL_STATUS_LINE = f" M {MODEL_REL_GZ.as_posix()}"

STATE_DIR = Path.home() / ".local" / "state" / "l1_quad_payload_phase2b_v4"
BACKUP = STATE_DIR / "x500_base_model.sdf.backup"
METADATA = STATE_DIR / "metadata.json"

BASE_LINK_PATTERN = re.compile(
    r'(<link\s+name=["\']base_link["\'][^>]*>.*?<mass>\s*)'
    r'([-+0-9.eE]+)'
    r'(\s*</mass>)',
    re.DOTALL,
)


class PayloadError(RuntimeError):
    pass


def run(
    command: list[str],
    *,
    cwd: Path,
    text: bool = True,
) -> subprocess.CompletedProcess:
    return subprocess.run(
        command,
        cwd=str(cwd),
        text=text,
        capture_output=True,
        check=True,
    )


def sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def sha256_file(path: Path) -> str:
    return sha256_bytes(path.read_bytes())


def parent_status() -> list[str]:
    result = run(
        [
            "git",
            "-c",
            "core.fsmonitor=false",
            "status",
            "--porcelain=v1",
            "--untracked-files=all",
            "--ignore-submodules=none",
        ],
        cwd=REPO,
    )
    return sorted(
        line for line in result.stdout.splitlines() if line.strip()
    )


def gz_status() -> list[str]:
    result = run(
        [
            "git",
            "-c",
            "core.fsmonitor=false",
            "status",
            "--porcelain=v1",
            "--untracked-files=all",
        ],
        cwd=GZ,
    )
    return sorted(
        line for line in result.stdout.splitlines() if line.strip()
    )


def branch_and_head() -> tuple[str, str]:
    branch = run(
        ["git", "branch", "--show-current"],
        cwd=REPO,
    ).stdout.strip()
    head = run(
        ["git", "rev-parse", "HEAD"],
        cwd=REPO,
    ).stdout.strip()
    return branch, head


def gz_head() -> str:
    return run(
        ["git", "rev-parse", "HEAD"],
        cwd=GZ,
    ).stdout.strip()


def verify_repository_identity() -> None:
    if not (REPO / ".git").exists():
        raise PayloadError(f"PX4 repository not found at {REPO}")

    if not GZ.is_dir():
        raise PayloadError(f"Gazebo submodule not found at {GZ}")

    branch, head = branch_and_head()
    submodule_head = gz_head()

    if branch != EXPECTED_BRANCH:
        raise PayloadError(
            f"Wrong branch: expected {EXPECTED_BRANCH}, got {branch}"
        )

    if head != EXPECTED_HEAD:
        raise PayloadError(
            f"Wrong HEAD: expected {EXPECTED_HEAD}, got {head}"
        )

    if submodule_head != EXPECTED_GZ_HEAD:
        raise PayloadError(
            "Wrong Tools/simulation/gz submodule HEAD: "
            f"expected {EXPECTED_GZ_HEAD}, got {submodule_head}"
        )

    tracked = run(
        ["git", "ls-files", "--error-unmatch", MODEL_REL_GZ.as_posix()],
        cwd=GZ,
    ).stdout.strip()

    if tracked != MODEL_REL_GZ.as_posix():
        raise PayloadError(
            f"Model is not tracked by the Gazebo submodule: {MODEL_REL_GZ}"
        )


def parse_base_mass(text: str) -> float:
    matches = list(BASE_LINK_PATTERN.finditer(text))

    if len(matches) != 1:
        raise PayloadError(
            "Expected exactly one base_link mass element, "
            f"found {len(matches)}"
        )

    try:
        return float(matches[0].group(2))
    except ValueError as error:
        raise PayloadError("base_link mass is not numeric") from error


def current_mass() -> float:
    if not MODEL.is_file():
        raise PayloadError(f"Model file not found: {MODEL}")

    return parse_base_mass(MODEL.read_text())


def replace_mass(text: str, expected_old: float, new_mass: float) -> str:
    match = BASE_LINK_PATTERN.search(text)

    if match is None:
        raise PayloadError("base_link mass element was not found")

    old_mass = float(match.group(2))

    if abs(old_mass - expected_old) > 1e-9:
        raise PayloadError(
            f"Expected base mass {expected_old:.9f} kg, "
            f"found {old_mass:.9f} kg"
        )

    replacement = (
        match.group(1)
        + f"{new_mass:.9f}"
        + match.group(3)
    )
    return text[: match.start()] + replacement + text[match.end() :]


def atomic_write(path: Path, data: bytes) -> None:
    temporary = path.with_name(path.name + ".payload_v4_tmp")
    temporary.write_bytes(data)
    os.replace(temporary, path)


def load_metadata() -> dict[str, Any]:
    if not METADATA.is_file():
        raise PayloadError(f"Metadata file not found: {METADATA}")

    try:
        return json.loads(METADATA.read_text())
    except (OSError, json.JSONDecodeError) as error:
        raise PayloadError("Payload metadata is unreadable") from error


def expected_parent_status(*, payload_applied: bool) -> list[str]:
    expected = list(EXPECTED_PHASE2B_STATUS)

    if payload_applied:
        expected.append(SUBMODULE_STATUS_LINE)

    return sorted(expected)


def expected_gz_status(*, payload_applied: bool) -> list[str]:
    return [GZ_MODEL_STATUS_LINE] if payload_applied else []


def verify_tree_state(*, payload_applied: bool) -> None:
    actual_parent = parent_status()
    actual_gz = gz_status()
    expected_parent = expected_parent_status(
        payload_applied=payload_applied
    )
    expected_submodule = expected_gz_status(
        payload_applied=payload_applied
    )

    errors: list[str] = []

    if actual_parent != expected_parent:
        errors.extend(
            [
                "Superproject working tree mismatch.",
                "Expected:",
                *[f"  {line}" for line in expected_parent],
                "Actual:",
                *[f"  {line}" for line in actual_parent],
            ]
        )

    if actual_gz != expected_submodule:
        errors.extend(
            [
                "Gazebo submodule working tree mismatch.",
                "Expected:",
                *(
                    [f"  {line}" for line in expected_submodule]
                    if expected_submodule
                    else ["  (clean)"]
                ),
                "Actual:",
                *(
                    [f"  {line}" for line in actual_gz]
                    if actual_gz
                    else ["  (clean)"]
                ),
            ]
        )

    if errors:
        raise PayloadError("\n".join(errors))


def verify_nominal_model() -> None:
    mass = current_mass()
    model_hash = sha256_file(MODEL)

    if abs(mass - 2.0) > 1e-9:
        raise PayloadError(
            f"Expected nominal mass 2.000000000 kg, found {mass:.9f} kg"
        )

    if model_hash != EXPECTED_NOMINAL_MODEL_SHA256:
        raise PayloadError(
            "Nominal model hash mismatch: "
            f"expected {EXPECTED_NOMINAL_MODEL_SHA256}, got {model_hash}"
        )


def run_diff_checks() -> None:
    run(["git", "diff", "--check"], cwd=REPO)
    run(["git", "diff", "--check"], cwd=GZ)


def print_status() -> None:
    verify_repository_identity()

    mass = current_mass()
    branch, head = branch_and_head()
    submodule_head = gz_head()
    current_parent_status = parent_status()
    current_gz_status = gz_status()

    print(f"Repository: {REPO}")
    print(f"Branch: {branch}")
    print(f"HEAD: {head}")
    print(f"Gazebo submodule HEAD: {submodule_head}")
    print(f"Model file: {MODEL}")
    print(f"Current base mass: {mass:.9f} kg")
    print(f"Model SHA256: {sha256_file(MODEL)}")
    print(f"Backup exists: {int(BACKUP.is_file())}")
    print(f"Metadata exists: {int(METADATA.is_file())}")

    print("Superproject status:")
    if current_parent_status:
        for line in current_parent_status:
            print(line)
    else:
        print("(clean)")

    print("Gazebo submodule status:")
    if current_gz_status:
        for line in current_gz_status:
            print(line)
    else:
        print("(clean)")

    nominal_ok = (
        abs(mass - 2.0) <= 1e-9
        and sha256_file(MODEL) == EXPECTED_NOMINAL_MODEL_SHA256
        and not BACKUP.exists()
        and not METADATA.exists()
        and current_parent_status
        == expected_parent_status(payload_applied=False)
        and current_gz_status
        == expected_gz_status(payload_applied=False)
    )

    payload_ok = False

    if (
        abs(mass - 2.2) <= 1e-9
        and BACKUP.is_file()
        and METADATA.is_file()
        and current_parent_status
        == expected_parent_status(payload_applied=True)
        and current_gz_status
        == expected_gz_status(payload_applied=True)
    ):
        metadata = load_metadata()
        payload_ok = (
            sha256_file(MODEL) == metadata.get("modified_sha256")
            and sha256_file(BACKUP)
            == metadata.get("original_sha256")
        )

    if nominal_ok:
        print("STATE: NOMINAL_PHASE2B_READY")
    elif payload_ok:
        print("STATE: CENTERED_PAYLOAD_APPLIED")
    else:
        print("STATE: UNEXPECTED")


def apply_payload() -> None:
    verify_repository_identity()
    verify_tree_state(payload_applied=False)
    verify_nominal_model()

    if BACKUP.exists() or METADATA.exists() or STATE_DIR.exists():
        raise PayloadError(
            "Payload state already exists. Run status and inspect "
            "before attempting another apply."
        )

    original = MODEL.read_bytes()
    original_text = original.decode("utf-8")
    modified_text = replace_mass(original_text, 2.0, 2.2)
    modified = modified_text.encode("utf-8")

    if modified == original:
        raise PayloadError("Payload edit produced no file change")

    STATE_DIR.mkdir(parents=True, exist_ok=False)

    try:
        atomic_write(BACKUP, original)

        metadata = {
            "schema_version": 4,
            "created_utc": datetime.now(timezone.utc).isoformat(),
            "repository": str(REPO),
            "branch": EXPECTED_BRANCH,
            "head": EXPECTED_HEAD,
            "gz_submodule_head": EXPECTED_GZ_HEAD,
            "model_relative_path_in_gz": MODEL_REL_GZ.as_posix(),
            "nominal_mass_kg": 2.0,
            "payload_mass_kg": 0.2,
            "modified_mass_kg": 2.2,
            "original_sha256": sha256_bytes(original),
            "modified_sha256": sha256_bytes(modified),
        }

        atomic_write(
            METADATA,
            (
                json.dumps(metadata, indent=2, sort_keys=True)
                + "\n"
            ).encode("utf-8"),
        )
        atomic_write(MODEL, modified)

        if abs(current_mass() - 2.2) > 1e-9:
            raise PayloadError("Post-write mass verification failed")

        if sha256_file(MODEL) != metadata["modified_sha256"]:
            raise PayloadError("Post-write model hash verification failed")

        if sha256_file(BACKUP) != metadata["original_sha256"]:
            raise PayloadError("Backup hash verification failed")

        verify_tree_state(payload_applied=True)
        run_diff_checks()

    except Exception:
        if BACKUP.is_file():
            atomic_write(MODEL, BACKUP.read_bytes())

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

    print("Centered +0.20 kg payload applied.")
    print(f"Current base mass: {current_mass():.9f} kg")
    print(f"Original model SHA256: {sha256_file(BACKUP)}")
    print(f"Modified model SHA256: {sha256_file(MODEL)}")
    print(f"Backup: {BACKUP}")
    print(f"Metadata: {METADATA}")
    print("Superproject git diff --check: PASS")
    print("Gazebo submodule git diff --check: PASS")
    print("PAYLOAD PREFLIGHT: PASS")


def restore_nominal() -> None:
    verify_repository_identity()
    verify_tree_state(payload_applied=True)

    if not BACKUP.is_file() or not METADATA.is_file():
        raise PayloadError(
            "Payload backup and metadata are both required for restore"
        )

    metadata = load_metadata()

    required = {
        "schema_version": 4,
        "repository": str(REPO),
        "branch": EXPECTED_BRANCH,
        "head": EXPECTED_HEAD,
        "gz_submodule_head": EXPECTED_GZ_HEAD,
        "model_relative_path_in_gz": MODEL_REL_GZ.as_posix(),
        "nominal_mass_kg": 2.0,
        "payload_mass_kg": 0.2,
        "modified_mass_kg": 2.2,
        "original_sha256": EXPECTED_NOMINAL_MODEL_SHA256,
    }

    for key, expected_value in required.items():
        if metadata.get(key) != expected_value:
            raise PayloadError(
                f"Metadata mismatch for {key}: "
                f"expected {expected_value!r}, "
                f"got {metadata.get(key)!r}"
            )

    backup_bytes = BACKUP.read_bytes()

    if sha256_bytes(backup_bytes) != metadata["original_sha256"]:
        raise PayloadError("Backup hash does not match metadata")

    if abs(current_mass() - 2.2) > 1e-9:
        raise PayloadError(
            f"Expected applied mass 2.200000000 kg, "
            f"found {current_mass():.9f} kg"
        )

    if sha256_file(MODEL) != metadata.get("modified_sha256"):
        raise PayloadError(
            "Current payload model hash does not match metadata"
        )

    atomic_write(MODEL, backup_bytes)

    if abs(current_mass() - 2.0) > 1e-9:
        raise PayloadError("Restored mass verification failed")

    if sha256_file(MODEL) != EXPECTED_NOMINAL_MODEL_SHA256:
        raise PayloadError("Restored model hash verification failed")

    METADATA.unlink()
    BACKUP.unlink()
    STATE_DIR.rmdir()

    verify_tree_state(payload_applied=False)
    verify_nominal_model()
    run_diff_checks()

    print("Nominal x500 model restored.")
    print(f"Current base mass: {current_mass():.9f} kg")
    print(f"Model SHA256: {sha256_file(MODEL)}")
    print(f"Backup exists: {int(BACKUP.exists())}")
    print(f"Metadata exists: {int(METADATA.exists())}")
    print("Superproject git diff --check: PASS")
    print("Gazebo submodule git diff --check: PASS")
    print("RESTORE: PASS")


def main() -> int:
    parser = argparse.ArgumentParser(
        description=(
            "Apply or restore a centered +0.20 kg x500 payload while "
            "preserving the exact reviewed dirty Phase 2B source tree "
            "and validating the nested Tools/simulation/gz submodule."
        )
    )
    parser.add_argument(
        "command",
        choices=("status", "apply", "restore"),
    )
    args = parser.parse_args()

    try:
        if args.command == "status":
            print_status()
        elif args.command == "apply":
            apply_payload()
        else:
            restore_nominal()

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

    except PayloadError as error:
        print(f"ERROR: {error}", file=sys.stderr)
        return 11

    except Exception as error:
        print(f"ERROR: unexpected failure: {error}", file=sys.stderr)
        return 12


if __name__ == "__main__":
    raise SystemExit(main())
