#!/usr/bin/env python3
from __future__ import annotations

import argparse
from collections import Counter
from pathlib import Path
import sys

try:
    import numpy as np
    from pyulog import ULog
except ImportError as error:
    print("ERROR: numpy and pyulog are required.", file=sys.stderr)
    raise SystemExit(1) from error


REQUIRED = {
    5103: "l1prospect",
    5104: "l1handoff",
    5105: "l1moment",
}


def find_logs(root: Path) -> list[Path]:
    logs: list[Path] = []

    for base in (
        root / "build" / "px4_sitl_default" / "rootfs" / "log",
        root / "log",
    ):
        if base.exists():
            logs.extend(base.rglob("*.ulg"))

    return sorted(
        {path.resolve() for path in logs if path.is_file()},
        key=lambda path: path.stat().st_mtime,
        reverse=True,
    )


def resolve_log(root: Path, requested: str | None) -> Path:
    if requested:
        direct = Path(requested).expanduser()

        if direct.is_file():
            return direct.resolve()

        matches = [
            path for path in find_logs(root)
            if path.name == requested
        ]

        if matches:
            return matches[0]

        raise FileNotFoundError(requested)

    logs = find_logs(root)

    if not logs:
        raise FileNotFoundError("No ULog files found")

    return logs[0]


def decode_name_rows(data: dict[str, np.ndarray], count: int) -> list[str]:
    indexed: list[tuple[int, str]] = []

    for key in data:
        if key.startswith("name[") and key.endswith("]"):
            try:
                index = int(key[5:-1])
            except ValueError:
                continue

            indexed.append((index, key))

    indexed.sort()

    if not indexed:
        return [""] * count

    result: list[str] = []

    for row in range(count):
        chars: list[int] = []

        for _, key in indexed:
            value = int(np.asarray(data[key])[row]) & 0xFF

            if value == 0:
                break

            chars.append(value)

        result.append(bytes(chars).decode("utf-8", errors="replace"))

    return result


def main() -> int:
    parser = argparse.ArgumentParser(
        description=(
            "Verify that the latest PX4 ULog contains all three L1 "
            "debug_array streams required for Phase 2B analysis."
        )
    )
    parser.add_argument(
        "log",
        nargs="?",
        help="Optional ULog path or filename; defaults to newest ULog.",
    )
    args = parser.parse_args()

    root = Path.cwd().resolve()

    if not (root / ".git").exists():
        print("ERROR: Run from ~/PX4-Autopilot", file=sys.stderr)
        return 1

    try:
        log_path = resolve_log(root, args.log)
    except FileNotFoundError as error:
        print(f"ERROR: {error}", file=sys.stderr)
        return 2

    print(f"ULog: {log_path}")
    print(f"ULog size: {log_path.stat().st_size} bytes")

    try:
        ulog = ULog(str(log_path))
    except Exception as error:
        print(f"ERROR: ULog parse failed: {error}", file=sys.stderr)
        return 3

    start_us = float(getattr(ulog, "start_timestamp", 0.0))
    last_us = float(getattr(ulog, "last_timestamp", 0.0))
    duration_s = max(0.0, (last_us - start_us) * 1e-6)
    dropouts = list(getattr(ulog, "dropouts", []))

    print(f"Global duration: {duration_s:.3f} s")
    print(f"Recorded dropouts: {len(dropouts)}")

    totals: Counter[int] = Counter()
    names_by_id: dict[int, Counter[str]] = {}
    first_by_id: dict[int, float] = {}
    last_by_id: dict[int, float] = {}
    instances_by_id: dict[int, set[int]] = {}

    debug_instances = [
        dataset
        for dataset in ulog.data_list
        if dataset.name == "debug_array"
    ]

    print(f"debug_array dataset instances: {len(debug_instances)}")

    for dataset in debug_instances:
        data = dataset.data
        timestamps = np.asarray(data.get("timestamp", []), dtype=float)
        ids = np.asarray(data.get("id", []), dtype=int)

        if timestamps.size == 0 or ids.size != timestamps.size:
            continue

        names = decode_name_rows(data, int(timestamps.size))

        for debug_id in np.unique(ids):
            selected = ids == debug_id
            selected_timestamps = timestamps[selected]
            count = int(np.count_nonzero(selected))
            debug_id_int = int(debug_id)

            totals[debug_id_int] += count
            instances_by_id.setdefault(debug_id_int, set()).add(
                int(dataset.multi_id)
            )

            first_value = float(selected_timestamps[0])
            last_value = float(selected_timestamps[-1])

            first_by_id[debug_id_int] = min(
                first_by_id.get(debug_id_int, first_value),
                first_value,
            )
            last_by_id[debug_id_int] = max(
                last_by_id.get(debug_id_int, last_value),
                last_value,
            )

            counter = names_by_id.setdefault(debug_id_int, Counter())

            for index in np.flatnonzero(selected):
                if names[index]:
                    counter[names[index]] += 1

    print("\nL1 DEBUG STREAMS")

    checks: dict[str, bool] = {}

    for debug_id, expected_name in REQUIRED.items():
        count = totals.get(debug_id, 0)
        instances = sorted(instances_by_id.get(debug_id, set()))
        names = names_by_id.get(debug_id, Counter())
        first_s = (
            (first_by_id[debug_id] - start_us) * 1e-6
            if debug_id in first_by_id
            else float("nan")
        )
        last_s = (
            (last_by_id[debug_id] - start_us) * 1e-6
            if debug_id in last_by_id
            else float("nan")
        )
        gap_s = (
            max(0.0, (last_us - last_by_id[debug_id]) * 1e-6)
            if debug_id in last_by_id
            else float("nan")
        )

        decoded = ", ".join(
            f"{name!r}:{name_count}"
            for name, name_count in names.most_common()
        ) or "(none)"

        print(
            f"id={debug_id} expected_name={expected_name!r} "
            f"count={count} instances={instances} "
            f"first_s={first_s:.6f} last_s={last_s:.6f} "
            f"gap_to_log_end_s={gap_s:.6f} names={decoded}"
        )

        checks[f"{expected_name}_present"] = count >= 20
        checks[f"{expected_name}_name_matches"] = (
            names.get(expected_name, 0) >= 20
        )
        checks[f"{expected_name}_reaches_log_end"] = (
            np.isfinite(gap_s) and gap_s <= 0.20
        )

    checks["logger_has_no_dropouts"] = len(dropouts) == 0
    checks["log_is_long_enough"] = duration_s >= 5.0

    print("\nOBSERVABILITY CHECKS")

    for name, passed in checks.items():
        print(f"{name}: {int(bool(passed))}")

    passed = all(checks.values())

    print(f"\nRESULT: {'PASS' if passed else 'FAIL'}")

    if passed:
        print(
            "All Phase 2B L1 debug streams were advertised before the "
            "logger started and remained recorded through log closure."
        )
        return 0

    print(
        "Do not repeat the payload flight yet. Fix the logger/module "
        "startup ordering or investigate the missing stream first."
    )
    return 8


if __name__ == "__main__":
    raise SystemExit(main())
