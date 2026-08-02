#!/usr/bin/env python3
from __future__ import annotations

import argparse
from pathlib import Path
import sys
from typing import Any

try:
    import numpy as np
    from pyulog import ULog
except ImportError as error:
    print("ERROR: numpy and pyulog are required.", file=sys.stderr)
    raise SystemExit(1) from error


DEBUG_ID = 5104
THRESHOLD = 0.005

IDX = {
    "schema": 0,
    "request_schema": 1,
    "request_received": 2,
    "request_updated": 3,
    "fresh": 4,
    "sequence_valid": 5,
    "sample_valid": 6,
    "finite": 7,
    "source_flags_valid": 8,
    "bounds_valid": 9,
    "sign_valid": 10,
    "identity_valid": 11,
    "base_match": 12,
    "local_eligible": 13,
    "candidate_in_margin": 14,
    "accepted": 15,
    "application_enabled": 16,
    "apply_requested": 17,
    "correction_applied": 18,
    "armed": 19,
    "rates_control_enabled": 20,
    "landed": 21,
    "maybe_landed": 22,
    "request_ready": 23,
    "request_thrust_only": 24,
    "request_envelope_valid": 25,
    "request_observer_valid": 26,
    "request_timing_valid": 27,
    "request_authority_valid": 28,
    "request_age_ms": 29,
    "sample_skew_ms": 30,
    "base_error": 31,
    "requested_correction_n": 32,
    "requested_delta_z": 33,
    "source_thrust_z": 34,
    "local_thrust_z": 35,
    "source_proposed_thrust_z": 36,
    "local_candidate_thrust_z": 37,
    "output_thrust_z": 38,
    "applied_delta_z": 39,
    "request_maximum_correction_n": 40,
    "request_maximum_slew_n_s": 41,
    "request_sequence": 42,
    "last_accepted_sequence": 43,
    "request_cycles": 44,
    "accepted_cycles": 45,
    "rejected_cycles": 46,
    "local_gate_entry_events": 47,
    "local_gate_exit_events": 48,
    "receiver_reset_events": 49,
    "receiver_reset_this_cycle": 50,
    "reset_reason": 51,
    "tilt_rad": 52,
    "body_rate_norm_rad_s": 53,
    "receiver_limited_correction_n": 54,
    "receiver_target_delta_z": 55,
    "receiver_applied_correction_n": 56,
    "direct_application_cycles": 57,
}


def find_log(root: Path, filename: str) -> Path:
    matches: list[Path] = []

    for base in (
        root / "build" / "px4_sitl_default" / "rootfs" / "log",
        root / "log",
    ):
        if base.exists():
            matches.extend(base.rglob(filename))

    files = [path.resolve() for path in matches if path.is_file()]

    if not files:
        raise FileNotFoundError(filename)

    return max(files, key=lambda path: path.stat().st_mtime)


def debug_field(data: dict[str, Any], index: int) -> np.ndarray:
    for key in (f"data[{index}]", f"data_{index}", f"data{index}"):
        if key in data:
            return np.asarray(data[key], dtype=float)

    raise KeyError(f"debug_array data[{index}] not found")


def load_handoff(
    ulog: ULog,
) -> tuple[np.ndarray, dict[str, np.ndarray], list[int]]:
    timestamps: list[np.ndarray] = []
    values: dict[str, list[np.ndarray]] = {
        name: [] for name in IDX
    }
    instances: list[int] = []

    for dataset in ulog.data_list:
        if dataset.name != "debug_array":
            continue

        data = dataset.data
        timestamp = np.asarray(data.get("timestamp", []), dtype=float)
        ids = np.asarray(data.get("id", []), dtype=int)

        if timestamp.size == 0 or ids.size != timestamp.size:
            continue

        selected = ids == DEBUG_ID

        if not np.any(selected):
            continue

        instances.append(int(dataset.multi_id))
        timestamps.append(timestamp[selected])

        for name, index in IDX.items():
            values[name].append(debug_field(data, index)[selected])

    if not timestamps:
        raise RuntimeError("No debug_array id=5104 records found")

    timestamp = np.concatenate(timestamps)
    merged = {
        name: np.concatenate(parts)
        for name, parts in values.items()
    }

    order = np.argsort(timestamp, kind="stable")
    timestamp = timestamp[order]
    merged = {name: array[order] for name, array in merged.items()}

    keys = np.column_stack(
        (
            timestamp,
            merged["request_sequence"],
            merged["fresh"],
            merged["application_enabled"],
        )
    )
    _, unique_indices = np.unique(keys, axis=0, return_index=True)
    unique_indices.sort()

    return (
        timestamp[unique_indices],
        {
            name: array[unique_indices]
            for name, array in merged.items()
        },
        sorted(set(instances)),
    )


def true_runs(mask: np.ndarray) -> list[tuple[int, int]]:
    boolean = np.asarray(mask, dtype=bool)

    if boolean.size == 0:
        return []

    padded = np.concatenate(([False], boolean, [False]))
    changes = np.diff(padded.astype(np.int8))
    starts = np.flatnonzero(changes == 1)
    ends = np.flatnonzero(changes == -1) - 1

    return [
        (int(start), int(end))
        for start, end in zip(starts, ends)
    ]


def max_abs(values: np.ndarray) -> float:
    finite = np.abs(np.asarray(values, dtype=float))
    finite = finite[np.isfinite(finite)]
    return float(np.max(finite)) if finite.size else float("nan")


def percentile_abs(values: np.ndarray, q: float) -> float:
    finite = np.abs(np.asarray(values, dtype=float))
    finite = finite[np.isfinite(finite)]
    return float(np.percentile(finite, q)) if finite.size else float("nan")


def main() -> int:
    parser = argparse.ArgumentParser(
        description=(
            "Diagnose the single active-thrust base-error failure in a "
            "Phase 2B centered-payload ULog."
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

    filename = Path(args.log).name

    if filename != args.log or not filename.endswith(".ulg"):
        print("ERROR: Pass only the .ulg filename", file=sys.stderr)
        return 2

    try:
        log_path = find_log(root, filename)
    except FileNotFoundError:
        print(f"ERROR: Could not find {filename}", file=sys.stderr)
        return 3

    print(f"ULog: {log_path}")
    print(f"ULog size: {log_path.stat().st_size} bytes")

    try:
        ulog = ULog(str(log_path))
        timestamp, data, instances = load_handoff(ulog)
    except Exception as error:
        print(f"ERROR: {error}", file=sys.stderr)
        return 4

    start_us = float(getattr(ulog, "start_timestamp", timestamp[0]))
    relative_s = (timestamp - start_us) * 1e-6

    active = (
        (data["accepted"] > 0.5)
        & (data["apply_requested"] > 0.5)
        & (data["correction_applied"] > 0.5)
        & (data["local_eligible"] > 0.5)
    )

    active_indices = np.flatnonzero(active)

    if active_indices.size == 0:
        print("ERROR: No active samples", file=sys.stderr)
        return 5

    error = np.abs(data["base_error"])
    active_error = error[active]
    runs = true_runs(active)

    print(f"debug_array instances: {instances}")
    print(f"total samples: {timestamp.size}")
    print(f"active samples: {active_indices.size}")
    print(f"active runs: {len(runs)}")
    print()

    print("ACTIVE BASE-ERROR DISTRIBUTION")
    for q in (0, 50, 90, 95, 99, 99.5, 99.9, 100):
        print(
            f"abs_base_error_p{q:g}: "
            f"{percentile_abs(active_error, q):.9f}"
        )

    for limit in (0.004, 0.005, 0.0055, 0.006, 0.010, 0.030):
        count = int(np.count_nonzero(active_error > limit))
        fraction = count / float(active_error.size)
        print(
            f"samples_above_{limit:.4f}: {count} "
            f"fraction={fraction:.9f}"
        )

    print(
        "all_active_firmware_base_match_flags_true: "
        f"{int(np.all(data['base_match'][active] > 0.5))}"
    )
    print()

    print("PER-RUN MAXIMUMS")
    for run_number, (start, end) in enumerate(runs, start=1):
        run_duration = (
            timestamp[end] - timestamp[start]
        ) * 1e-6
        print(
            f"run={run_number} "
            f"start_s={relative_s[start]:.6f} "
            f"end_s={relative_s[end]:.6f} "
            f"duration_s={run_duration:.6f} "
            f"samples={end - start + 1} "
            f"max_abs_base_error={max_abs(error[start:end + 1]):.9f}"
        )

        for trim_s in (0.25, 0.5, 1.0, 2.0, 5.0, 10.0):
            trimmed = (
                active
                & (timestamp >= timestamp[start] + trim_s * 1e6)
                & (timestamp <= timestamp[end] - trim_s * 1e6)
            )
            count = int(np.count_nonzero(trimmed))

            if count:
                print(
                    f"  trim_each_edge_s={trim_s:.2f} "
                    f"samples={count} "
                    f"max_abs_base_error="
                    f"{max_abs(error[trimmed]):.9f} "
                    f"p99_abs_base_error="
                    f"{percentile_abs(error[trimmed], 99):.9f}"
                )
            else:
                print(
                    f"  trim_each_edge_s={trim_s:.2f} "
                    "samples=0"
                )

    ranked = active_indices[
        np.argsort(error[active_indices], kind="stable")[::-1]
    ][:20]

    run_lookup: dict[int, tuple[int, float, float]] = {}

    for run_number, (start, end) in enumerate(runs, start=1):
        for index in range(start, end + 1):
            edge_distance_s = min(
                (timestamp[index] - timestamp[start]) * 1e-6,
                (timestamp[end] - timestamp[index]) * 1e-6,
            )
            run_lookup[index] = (
                run_number,
                edge_distance_s,
                (timestamp[index] - timestamp[start]) * 1e-6,
            )

    print()
    print("TOP 20 ACTIVE BASE-ERROR SAMPLES")
    print(
        "rank log_s run run_elapsed_s nearest_edge_s base_error "
        "source_z local_z source_minus_local age_ms skew_ms "
        "sequence base_match"
    )

    for rank, index in enumerate(ranked, start=1):
        run_number, edge_distance_s, run_elapsed_s = run_lookup[index]
        source_minus_local = (
            data["source_thrust_z"][index]
            - data["local_thrust_z"][index]
        )
        print(
            f"{rank:02d} "
            f"{relative_s[index]:.6f} "
            f"{run_number} "
            f"{run_elapsed_s:.6f} "
            f"{edge_distance_s:.6f} "
            f"{data['base_error'][index]:.9f} "
            f"{data['source_thrust_z'][index]:.9f} "
            f"{data['local_thrust_z'][index]:.9f} "
            f"{source_minus_local:.9f} "
            f"{data['request_age_ms'][index]:.3f} "
            f"{data['sample_skew_ms'][index]:.3f} "
            f"{int(round(data['request_sequence'][index]))} "
            f"{int(data['base_match'][index] > 0.5)}"
        )

    max_index = ranked[0]
    max_run, max_edge_distance, max_run_elapsed = run_lookup[max_index]

    trimmed_longest_mask = np.zeros(active.shape, dtype=bool)

    if runs:
        longest = max(
            runs,
            key=lambda run: timestamp[run[1]] - timestamp[run[0]],
        )
        trimmed_longest_mask = (
            active
            & (timestamp >= timestamp[longest[0]] + 10.0e6)
            & (timestamp <= timestamp[longest[1]] - 10.0e6)
        )

    max_steady = (
        max_abs(error[trimmed_longest_mask])
        if np.any(trimmed_longest_mask)
        else float("nan")
    )

    print()
    print("CLASSIFICATION INPUTS")
    print(f"analyzer_threshold: {THRESHOLD:.9f}")
    print(f"observed_maximum: {error[max_index]:.9f}")
    print(
        f"excess_over_threshold: "
        f"{error[max_index] - THRESHOLD:.9f}"
    )
    print(f"maximum_run: {max_run}")
    print(f"maximum_run_elapsed_s: {max_run_elapsed:.6f}")
    print(f"maximum_nearest_run_edge_s: {max_edge_distance:.6f}")
    print(
        "maximum_after_10s_trims_of_longest_run: "
        f"{max_steady:.9f}"
    )

    if (
        np.all(data["base_match"][active] > 0.5)
        and np.isfinite(max_steady)
        and max_steady <= THRESHOLD
    ):
        print("DIAGNOSTIC_RESULT: EDGE_TRANSIENT_ANALYZER_MAXIMUM")
        print(
            "The firmware accepted every active base match, and the "
            "strict 0.005 bound is satisfied in the central steady window."
        )
    elif (
        np.all(data["base_match"][active] > 0.5)
        and max_abs(active_error) <= 0.006
    ):
        print("DIAGNOSTIC_RESULT: SMALL_ANALYZER_THRESHOLD_OVERRUN")
        print(
            "The only failure is a sub-0.006 base error while every "
            "firmware base-match flag remains valid. Review the analyzer "
            "threshold and the event timing before changing firmware."
        )
    else:
        print("DIAGNOSTIC_RESULT: NEEDS_FIRMWARE_TIMING_REVIEW")
        print(
            "The base error is not confined to a small analyzer-only "
            "overrun. Do not relax the threshold."
        )

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
