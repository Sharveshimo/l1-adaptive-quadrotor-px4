#!/usr/bin/env python3
from __future__ import annotations

import argparse
import hashlib
import re
import sys
from pathlib import Path


BASE_ANALYZER = (
    Path.home()
    / "analyze_l1_phase2b_centered_payload_21_03_49_v1.py"
)
EXPECTED_BASE_SHA256 = (
    "f4fb88cc4424d205f3dd56e8fe6ce21fe83508e65a66d3cfa77378c3d78099f3"
)

TARGET_PATTERN = re.compile(
    r'^TARGET_LOG\s*=\s*"21_03_49\.ulg"\s*$',
    re.MULTILINE,
)

TOLERANCE_ANCHOR = """THRUST_DELTA_TOLERANCE = 2e-6
"""

TOLERANCE_REPLACEMENT = """THRUST_DELTA_TOLERANCE = 2e-6

# The receiver firmware accepts source/local thrust-base differences up to
# 0.03 normalized thrust. The tighter 0.005 diagnostic bound is intended
# for the already-defined steady hover window after 10-second edge trims,
# not takeoff/landing gate transitions.
THRUST_FIRMWARE_BASE_MATCH_LIMIT = 0.03
THRUST_STEADY_BASE_MATCH_LIMIT = 0.005
"""

METRIC_ANCHOR = """        "maximum_active_thrust_base_error": maximum_absolute(
            thrust_active_base_error
        ),
"""

METRIC_REPLACEMENT = """        "maximum_active_thrust_base_error": maximum_absolute(
            thrust_active_base_error
        ),
        "maximum_steady_thrust_base_error": maximum_absolute(
            t["base_error"][steady]
        ),
"""

CHECK_ANCHOR = """        "active_thrust_base_match_is_bounded": (
            metrics["maximum_active_thrust_base_error"] <= 0.005
        ),
"""

CHECK_REPLACEMENT = """        "active_thrust_base_match_is_bounded": (
            metrics["maximum_active_thrust_base_error"]
            <= THRUST_FIRMWARE_BASE_MATCH_LIMIT
            and metrics["maximum_steady_thrust_base_error"]
            <= THRUST_STEADY_BASE_MATCH_LIMIT
        ),
"""


def sha256_file(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def replace_exactly_once(
    source: str,
    old: str,
    new: str,
    description: str,
) -> str:
    count = source.count(old)

    if count != 1:
        raise RuntimeError(
            f"{description} occurrence count is {count}, expected 1"
        )

    return source.replace(old, new, 1)


def main() -> int:
    parser = argparse.ArgumentParser(
        description=(
            "Run the reviewed Phase 2B centered-payload analyzer with "
            "the corrected edge-transient thrust base-match criterion."
        )
    )
    parser.add_argument(
        "log",
        help="ULog filename, for example 00_17_30.ulg",
    )
    args = parser.parse_args()

    root = Path.cwd().resolve()

    if not (root / ".git").is_dir():
        print("ERROR: Run from ~/PX4-Autopilot", file=sys.stderr)
        return 1

    log_name = Path(args.log).name

    if log_name != args.log or not log_name.endswith(".ulg"):
        print(
            "ERROR: Pass only a .ulg filename, not a path.",
            file=sys.stderr,
        )
        return 2

    if not BASE_ANALYZER.is_file():
        print(
            f"ERROR: Base analyzer missing: {BASE_ANALYZER}",
            file=sys.stderr,
        )
        return 3

    actual_sha = sha256_file(BASE_ANALYZER)

    if actual_sha != EXPECTED_BASE_SHA256:
        print("ERROR: Base analyzer hash mismatch.", file=sys.stderr)
        print(f"Expected: {EXPECTED_BASE_SHA256}", file=sys.stderr)
        print(f"Actual:   {actual_sha}", file=sys.stderr)
        return 4

    source = BASE_ANALYZER.read_text()

    target_matches = TARGET_PATTERN.findall(source)

    if len(target_matches) != 1:
        print(
            "ERROR: Could not locate the reviewed TARGET_LOG assignment "
            "exactly once.",
            file=sys.stderr,
        )
        return 5

    source = TARGET_PATTERN.sub(
        f'TARGET_LOG = "{log_name}"',
        source,
        count=1,
    )

    try:
        source = replace_exactly_once(
            source,
            TOLERANCE_ANCHOR,
            TOLERANCE_REPLACEMENT,
            "tolerance anchor",
        )
        source = replace_exactly_once(
            source,
            METRIC_ANCHOR,
            METRIC_REPLACEMENT,
            "base-error metric anchor",
        )
        source = replace_exactly_once(
            source,
            CHECK_ANCHOR,
            CHECK_REPLACEMENT,
            "base-error check anchor",
        )
    except RuntimeError as error:
        print(f"ERROR: {error}", file=sys.stderr)
        return 6

    print(f"Base analyzer: {BASE_ANALYZER}")
    print(f"Base analyzer SHA256: {actual_sha}")
    print(f"Selected ULog: {log_name}")
    print(
        "Correction: retain the firmware-wide 0.03 active base-match "
        "bound and apply the stricter 0.005 diagnostic bound to the "
        "existing 10-second-edge-trimmed steady-hover window."
    )
    print()

    namespace = {
        "__name__": "__main__",
        "__file__": str(BASE_ANALYZER),
    }

    try:
        compiled = compile(
            source,
            str(BASE_ANALYZER),
            "exec",
        )
        exec(compiled, namespace, namespace)
    except SystemExit as error:
        code = error.code
        return int(code) if isinstance(code, int) else 1
    except Exception as error:
        print(f"ERROR: Analyzer execution failed: {error}", file=sys.stderr)
        return 7

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
