#!/usr/bin/env python3
from __future__ import annotations

import argparse
import math
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any

try:
    import numpy as np
    from pyulog import ULog
except ImportError as error:
    print("ERROR: numpy and pyulog are required.", file=sys.stderr)
    raise SystemExit(1) from error


PROSPECT_DEBUG_ID = 5103
THRUST_DEBUG_ID = 5104
MOMENT_DEBUG_ID = 5105

EXPECTED_MOMENT_CAP_NM = 0.00025
EXPECTED_NORMALIZED_CAP = 0.00008
EXPECTED_THRUST_CAP_N = 0.050

ZERO_TOLERANCE = 1e-8
IDENTITY_TOLERANCE = 3e-7
MAPPING_TOLERANCE = 3e-7
CAP_TOLERANCE = 2e-7

MANUAL_THRESHOLD = 0.04
MANUAL_AXIS_DOMINANCE = 1.20
MIN_DIRECTION_RUN_S = 0.50
MIN_PHYSICAL_ANGLE_RAD = math.radians(0.35)
MIN_AXIS_RATE_RAD_S = 0.02
MAX_TILT_RAD = math.radians(10.0)
MAX_BODY_RATE_RAD_S = 1.0

MOMENT_TO_NORMALIZED = np.array(
    [
        [0.289309867, 0.001824125],
        [-0.001275864, 0.174125476],
    ],
    dtype=float,
)

T = {
    "schema": 0,
    "local_eligible": 13,
    "accepted": 15,
    "application_enabled": 16,
    "apply_requested": 17,
    "correction_applied": 18,
    "request_age_ms": 29,
    "sample_skew_ms": 30,
    "base_error": 31,
    "receiver_applied_correction_n": 56,
}

M = {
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
    "clamp_identity_valid": 10,
    "proposal_identity_valid": 11,
    "base_match": 12,
    "attitude_valid": 13,
    "tilt_valid": 14,
    "body_rate_valid": 15,
    "local_eligible": 16,
    "accepted": 17,
    "application_enabled": 18,
    "apply_requested": 19,
    "correction_applied": 20,
    "request_ready": 21,
    "request_shadow_only": 22,
    "request_envelope_valid": 23,
    "request_observer_valid": 24,
    "request_timing_valid": 25,
    "request_authority_valid": 26,
    "request_body_frame_frd": 27,
    "request_units_nm": 28,
    "request_age_ms": 29,
    "sample_skew_ms": 30,
    "base_error": 31,
    "tilt_rad": 32,
    "body_rate_norm_rad_s": 33,
    "raw_roll_nm": 34,
    "raw_pitch_nm": 35,
    "raw_yaw_nm": 36,
    "transport_roll_nm": 37,
    "transport_pitch_nm": 38,
    "transport_yaw_nm": 39,
    "applied_roll_nm": 40,
    "applied_pitch_nm": 41,
    "applied_yaw_nm": 42,
    "normalized_roll": 43,
    "normalized_pitch": 44,
    "normalized_yaw": 45,
    "local_x": 46,
    "local_y": 47,
    "local_z": 48,
    "output_x": 49,
    "output_y": 50,
    "output_z": 51,
    "output_error": 52,
    "maximum_applied_roll_pitch_nm": 53,
    "maximum_applied_normalized": 54,
    "request_sequence": 55,
    "accepted_cycles": 56,
    "rejected_cycles": 57,
}


@dataclass(frozen=True)
class DirectionRun:
    label: str
    start_us: float
    end_us: float
    duration_s: float
    samples: int
    peak_command: float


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


def dataset_for(ulog: ULog, name: str) -> Any:
    datasets = [
        dataset for dataset in ulog.data_list
        if dataset.name == name
    ]

    if not datasets:
        raise RuntimeError(f"Required topic is missing: {name}")

    return min(datasets, key=lambda dataset: int(dataset.multi_id))


def direct_field(data: dict[str, Any], name: str) -> np.ndarray:
    if name not in data:
        raise KeyError(f"Field {name!r} is missing")
    return np.asarray(data[name], dtype=float)


def array_field(
    data: dict[str, Any],
    base: str,
    index: int,
) -> np.ndarray:
    candidates = (
        f"{base}[{index}]",
        f"{base}_{index}",
        f"{base}{index}",
    )

    for key in candidates:
        if key in data:
            return np.asarray(data[key], dtype=float)

    raise KeyError(
        f"Array field {base}[{index}] is missing; "
        f"available keys include {sorted(data)[:30]}"
    )


def debug_field(data: dict[str, Any], index: int) -> np.ndarray:
    return array_field(data, "data", index)


def load_debug(
    ulog: ULog,
    debug_id: int,
    mapping: dict[str, int],
    *,
    sequence_field: str | None = None,
) -> tuple[np.ndarray, dict[str, np.ndarray], list[int]]:
    timestamps: list[np.ndarray] = []
    values: dict[str, list[np.ndarray]] = {
        name: [] for name in mapping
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

        selected = ids == debug_id

        if not np.any(selected):
            continue

        instances.append(int(dataset.multi_id))
        timestamps.append(timestamp[selected])

        for name, index in mapping.items():
            values[name].append(debug_field(data, index)[selected])

    if not timestamps:
        raise RuntimeError(
            f"No debug_array id={debug_id} records found"
        )

    timestamp = np.concatenate(timestamps)
    merged = {
        name: np.concatenate(parts)
        for name, parts in values.items()
    }

    order = np.argsort(timestamp, kind="stable")
    timestamp = timestamp[order]
    merged = {
        name: array[order]
        for name, array in merged.items()
    }

    key_columns = [timestamp]

    if sequence_field is not None:
        key_columns.extend(
            [
                merged[sequence_field],
                merged.get("fresh", np.zeros(timestamp.shape)),
                merged.get(
                    "application_enabled",
                    np.zeros(timestamp.shape),
                ),
            ]
        )

    keys = np.column_stack(key_columns)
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


def debug_presence(
    ulog: ULog,
    debug_id: int,
) -> tuple[int, list[int], float]:
    count = 0
    instances: set[int] = set()
    last_timestamp = float("nan")

    for dataset in ulog.data_list:
        if dataset.name != "debug_array":
            continue

        data = dataset.data
        timestamps = np.asarray(data.get("timestamp", []), dtype=float)
        ids = np.asarray(data.get("id", []), dtype=int)

        if timestamps.size == 0 or ids.size != timestamps.size:
            continue

        selected = ids == debug_id
        selected_count = int(np.count_nonzero(selected))

        if selected_count:
            count += selected_count
            instances.add(int(dataset.multi_id))
            candidate = float(timestamps[selected][-1])
            last_timestamp = (
                candidate
                if not np.isfinite(last_timestamp)
                else max(last_timestamp, candidate)
            )

    return count, sorted(instances), last_timestamp


def previous_values(
    source_timestamp: np.ndarray,
    source_values: np.ndarray,
    target_timestamp: np.ndarray,
    *,
    default: float = 0.0,
) -> np.ndarray:
    indices = np.searchsorted(
        source_timestamp,
        target_timestamp,
        side="right",
    ) - 1

    result = np.full(target_timestamp.shape, default, dtype=float)
    valid = indices >= 0
    result[valid] = source_values[indices[valid]]
    return result


def all_true_runs(mask: np.ndarray) -> list[tuple[int, int]]:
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


def command_labels(
    roll: np.ndarray,
    pitch: np.ndarray,
    valid: np.ndarray,
    armed: np.ndarray,
) -> np.ndarray:
    labels = np.zeros(roll.shape, dtype=np.int8)
    eligible = valid & armed

    roll_dominant = (
        np.abs(roll)
        >= MANUAL_AXIS_DOMINANCE * np.maximum(np.abs(pitch), 1e-6)
    )
    pitch_dominant = (
        np.abs(pitch)
        >= MANUAL_AXIS_DOMINANCE * np.maximum(np.abs(roll), 1e-6)
    )

    labels[
        eligible
        & roll_dominant
        & (roll >= MANUAL_THRESHOLD)
    ] = 1
    labels[
        eligible
        & roll_dominant
        & (roll <= -MANUAL_THRESHOLD)
    ] = -1
    labels[
        eligible
        & pitch_dominant
        & (pitch >= MANUAL_THRESHOLD)
    ] = 2
    labels[
        eligible
        & pitch_dominant
        & (pitch <= -MANUAL_THRESHOLD)
    ] = -2
    return labels


def extract_direction_runs(
    timestamp: np.ndarray,
    labels: np.ndarray,
    roll: np.ndarray,
    pitch: np.ndarray,
) -> list[DirectionRun]:
    names = {
        1: "+roll",
        -1: "-roll",
        2: "+pitch",
        -2: "-pitch",
    }
    runs: list[DirectionRun] = []

    start = 0

    while start < labels.size:
        label = int(labels[start])

        if label == 0:
            start += 1
            continue

        end = start

        while (
            end + 1 < labels.size
            and int(labels[end + 1]) == label
            and timestamp[end + 1] - timestamp[end] <= 300_000.0
        ):
            end += 1

        duration = float(timestamp[end] - timestamp[start]) * 1e-6

        if duration >= MIN_DIRECTION_RUN_S:
            values = (
                roll[start:end + 1]
                if abs(label) == 1
                else pitch[start:end + 1]
            )
            peak = float(np.max(np.abs(values)))
            runs.append(
                DirectionRun(
                    label=names[label],
                    start_us=float(timestamp[start]),
                    end_us=float(timestamp[end]),
                    duration_s=duration,
                    samples=end - start + 1,
                    peak_command=peak,
                )
            )

        start = end + 1

    return runs


def quaternion_to_roll_pitch(
    q0: np.ndarray,
    q1: np.ndarray,
    q2: np.ndarray,
    q3: np.ndarray,
) -> tuple[np.ndarray, np.ndarray]:
    norm = np.sqrt(q0*q0 + q1*q1 + q2*q2 + q3*q3)
    valid = np.isfinite(norm) & (norm > 1e-9)

    w = np.full(norm.shape, np.nan)
    x = np.full(norm.shape, np.nan)
    y = np.full(norm.shape, np.nan)
    z = np.full(norm.shape, np.nan)

    w[valid] = q0[valid] / norm[valid]
    x[valid] = q1[valid] / norm[valid]
    y[valid] = q2[valid] / norm[valid]
    z[valid] = q3[valid] / norm[valid]

    sin_roll_cos_pitch = 2.0 * (w*x + y*z)
    cos_roll_cos_pitch = 1.0 - 2.0 * (x*x + y*y)
    roll = np.arctan2(sin_roll_cos_pitch, cos_roll_cos_pitch)

    sin_pitch = 2.0 * (w*y - z*x)
    pitch = np.arcsin(np.clip(sin_pitch, -1.0, 1.0))

    return roll, pitch


def interval_mask(
    timestamp: np.ndarray,
    runs: list[DirectionRun],
    *,
    expansion_s: float = 0.0,
) -> np.ndarray:
    mask = np.zeros(timestamp.shape, dtype=bool)
    expansion_us = expansion_s * 1e6

    for run in runs:
        mask |= (
            (timestamp >= run.start_us - expansion_us)
            & (timestamp <= run.end_us + expansion_us)
        )

    return mask


def maximum_absolute(values: np.ndarray) -> float:
    finite = np.abs(np.asarray(values, dtype=float))
    finite = finite[np.isfinite(finite)]
    return float(np.max(finite)) if finite.size else float("nan")


def minimum(values: np.ndarray) -> float:
    finite = np.asarray(values, dtype=float)
    finite = finite[np.isfinite(finite)]
    return float(np.min(finite)) if finite.size else float("nan")


def maximum(values: np.ndarray) -> float:
    finite = np.asarray(values, dtype=float)
    finite = finite[np.isfinite(finite)]
    return float(np.max(finite)) if finite.size else float("nan")


def fraction_true(values: np.ndarray) -> float:
    array = np.asarray(values, dtype=float)
    valid = np.isfinite(array)

    if not np.any(valid):
        return float("nan")

    return float(np.count_nonzero(array[valid] > 0.5)) / float(
        np.count_nonzero(valid)
    )


def monotonic_non_decreasing(values: np.ndarray) -> bool:
    finite = np.asarray(values, dtype=float)
    finite = finite[np.isfinite(finite)]

    return finite.size > 0 and bool(np.all(np.diff(finite) >= -0.5))


def continuous_component_slew(
    timestamp: np.ndarray,
    first: np.ndarray,
    second: np.ndarray,
    active: np.ndarray,
) -> float:
    maxima: list[float] = []

    for start, end in all_true_runs(active):
        if end - start < 1:
            continue

        dt = np.diff(timestamp[start:end + 1]) * 1e-6
        valid = dt > 0.0

        if not np.any(valid):
            continue

        first_rate = (
            np.abs(np.diff(first[start:end + 1])[valid])
            / dt[valid]
        )
        second_rate = (
            np.abs(np.diff(second[start:end + 1])[valid])
            / dt[valid]
        )

        if first_rate.size:
            maxima.append(float(np.max(first_rate)))

        if second_rate.size:
            maxima.append(float(np.max(second_rate)))

    return max(maxima) if maxima else float("nan")


def count_arm_cycles(arming_state: np.ndarray) -> int:
    armed = arming_state == 2
    starts = armed & np.concatenate(([True], ~armed[:-1]))
    return int(np.count_nonzero(starts))


def print_metric(name: str, value: float) -> None:
    if np.isfinite(value):
        print(f"{name}: {value:.9f}")
    else:
        print(f"{name}: nan")


def main() -> int:
    parser = argparse.ArgumentParser(
        description=(
            "Analyze the final Phase 2B active four-direction roll/pitch "
            "excitation flight."
        )
    )
    parser.add_argument(
        "log",
        help="ULog filename, for example 00_34_15.ulg",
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

        prospect_count, prospect_instances, prospect_last = debug_presence(
            ulog,
            PROSPECT_DEBUG_ID,
        )
        thrust_ts, thrust, thrust_instances = load_debug(
            ulog,
            THRUST_DEBUG_ID,
            T,
        )
        moment_ts, moment, moment_instances = load_debug(
            ulog,
            MOMENT_DEBUG_ID,
            M,
            sequence_field="request_sequence",
        )

        status_dataset = dataset_for(ulog, "vehicle_status")
        status_data = status_dataset.data
        status_ts = direct_field(status_data, "timestamp")
        arming_state = direct_field(status_data, "arming_state")
        failsafe = direct_field(status_data, "failsafe")
        gcs_lost = direct_field(
            status_data,
            "gcs_connection_lost",
        )
        nav_state = direct_field(status_data, "nav_state")

        manual_dataset = dataset_for(
            ulog,
            "manual_control_setpoint",
        )
        manual_data = manual_dataset.data
        manual_ts = direct_field(manual_data, "timestamp")
        manual_roll = direct_field(manual_data, "roll")
        manual_pitch = direct_field(manual_data, "pitch")
        manual_yaw = direct_field(manual_data, "yaw")
        manual_valid = (
            direct_field(manual_data, "valid") > 0.5
            if "valid" in manual_data
            else np.ones(manual_ts.shape, dtype=bool)
        )
        manual_source = (
            direct_field(manual_data, "data_source")
            if "data_source" in manual_data
            else np.full(manual_ts.shape, np.nan)
        )

        attitude_dataset = dataset_for(ulog, "vehicle_attitude")
        attitude_data = attitude_dataset.data
        attitude_ts = direct_field(attitude_data, "timestamp")
        attitude_roll, attitude_pitch = quaternion_to_roll_pitch(
            array_field(attitude_data, "q", 0),
            array_field(attitude_data, "q", 1),
            array_field(attitude_data, "q", 2),
            array_field(attitude_data, "q", 3),
        )

        rate_dataset = dataset_for(
            ulog,
            "vehicle_angular_velocity",
        )
        rate_data = rate_dataset.data
        rate_ts = direct_field(rate_data, "timestamp")
        rate_x = array_field(rate_data, "xyz", 0)
        rate_y = array_field(rate_data, "xyz", 1)
        rate_z = array_field(rate_data, "xyz", 2)

    except Exception as error:
        print(f"ERROR: ULog loading failed: {error}", file=sys.stderr)
        return 4

    start_us = float(getattr(ulog, "start_timestamp", 0.0))
    last_us = float(getattr(ulog, "last_timestamp", 0.0))
    global_duration_s = max(0.0, (last_us - start_us) * 1e-6)
    dropouts = list(getattr(ulog, "dropouts", []))

    status_armed = arming_state == 2
    manual_armed = previous_values(
        status_ts,
        status_armed.astype(float),
        manual_ts,
    ) > 0.5

    labels = command_labels(
        manual_roll,
        manual_pitch,
        manual_valid,
        manual_armed,
    )
    direction_runs = extract_direction_runs(
        manual_ts,
        labels,
        manual_roll,
        manual_pitch,
    )

    direction_counts = {
        name: sum(run.label == name for run in direction_runs)
        for name in ("+roll", "-roll", "+pitch", "-pitch")
    }

    directional_manual = labels != 0
    max_directional_yaw = maximum_absolute(
        manual_yaw[directional_manual]
    )

    attitude_excitation = interval_mask(
        attitude_ts,
        direction_runs,
        expansion_s=0.50,
    )
    rate_excitation = interval_mask(
        rate_ts,
        direction_runs,
        expansion_s=0.50,
    )

    roll_min = minimum(attitude_roll[attitude_excitation])
    roll_max = maximum(attitude_roll[attitude_excitation])
    pitch_min = minimum(attitude_pitch[attitude_excitation])
    pitch_max = maximum(attitude_pitch[attitude_excitation])

    rate_x_min = minimum(rate_x[rate_excitation])
    rate_x_max = maximum(rate_x[rate_excitation])
    rate_y_min = minimum(rate_y[rate_excitation])
    rate_y_max = maximum(rate_y[rate_excitation])
    rate_norm = np.sqrt(rate_x*rate_x + rate_y*rate_y + rate_z*rate_z)
    excitation_rate_norm_max = maximum(rate_norm[rate_excitation])

    moment_active = moment["correction_applied"] > 0.5
    moment_apply_requested = moment["apply_requested"] > 0.5
    moment_accepted = moment["accepted"] > 0.5
    moment_local_eligible = moment["local_eligible"] > 0.5

    thrust_active = thrust["correction_applied"] > 0.5

    active_flag_names = (
        "request_received",
        "fresh",
        "sequence_valid",
        "sample_valid",
        "finite",
        "source_flags_valid",
        "bounds_valid",
        "clamp_identity_valid",
        "proposal_identity_valid",
        "base_match",
        "attitude_valid",
        "tilt_valid",
        "body_rate_valid",
        "local_eligible",
        "accepted",
        "application_enabled",
        "apply_requested",
        "request_ready",
        "request_envelope_valid",
        "request_observer_valid",
        "request_timing_valid",
        "request_authority_valid",
        "request_body_frame_frd",
        "request_units_nm",
    )

    active_flags_valid = bool(
        np.count_nonzero(moment_active) > 0
        and all(
            np.all(moment[name][moment_active] > 0.5)
            for name in active_flag_names
        )
        and np.all(moment["request_shadow_only"][moment_active] < 0.5)
    )

    applied_physical = np.column_stack(
        (
            moment["applied_roll_nm"],
            moment["applied_pitch_nm"],
        )
    )
    normalized = np.column_stack(
        (
            moment["normalized_roll"],
            moment["normalized_pitch"],
        )
    )
    mapped_normalized = applied_physical @ MOMENT_TO_NORMALIZED.T

    output = np.column_stack(
        (
            moment["output_x"],
            moment["output_y"],
            moment["output_z"],
        )
    )
    local = np.column_stack(
        (
            moment["local_x"],
            moment["local_y"],
            moment["local_z"],
        )
    )
    normalized_3 = np.column_stack(
        (
            moment["normalized_roll"],
            moment["normalized_pitch"],
            moment["normalized_yaw"],
        )
    )

    output_identity_error = np.max(
        np.abs(output - (local + normalized_3)),
        axis=1,
    )
    mapping_error = np.max(
        np.abs(normalized - mapped_normalized),
        axis=1,
    )

    ineligible = ~moment_active

    moment_slew = continuous_component_slew(
        moment_ts,
        moment["applied_roll_nm"],
        moment["applied_pitch_nm"],
        moment_active,
    )

    direction_active_fractions: list[float] = []
    direction_thrust_active_fractions: list[float] = []

    for run in direction_runs:
        moment_in_run = (
            (moment_ts >= run.start_us)
            & (moment_ts <= run.end_us)
        )
        thrust_in_run = (
            (thrust_ts >= run.start_us)
            & (thrust_ts <= run.end_us)
        )

        direction_active_fractions.append(
            fraction_true(moment_active[moment_in_run])
            if np.any(moment_in_run)
            else 0.0
        )
        direction_thrust_active_fractions.append(
            fraction_true(thrust_active[thrust_in_run])
            if np.any(thrust_in_run)
            else 0.0
        )

    minimum_direction_moment_active_fraction = (
        min(direction_active_fractions)
        if direction_active_fractions
        else 0.0
    )
    minimum_direction_thrust_active_fraction = (
        min(direction_thrust_active_fractions)
        if direction_thrust_active_fractions
        else 0.0
    )

    status_armed_failsafe = status_armed & (failsafe > 0.5)
    status_armed_gcs_loss = status_armed & (gcs_lost > 0.5)

    telemetry_gap_s = maximum(
        np.array(
            [
                max(0.0, (last_us - prospect_last) * 1e-6),
                max(0.0, (last_us - thrust_ts[-1]) * 1e-6),
                max(0.0, (last_us - moment_ts[-1]) * 1e-6),
            ]
        )
    )

    metrics = {
        "global_duration_s": global_duration_s,
        "dropout_count": float(len(dropouts)),
        "prospective_debug_samples": float(prospect_count),
        "thrust_debug_samples": float(thrust_ts.size),
        "moment_debug_samples": float(moment_ts.size),
        "arm_cycles": float(count_arm_cycles(arming_state)),
        "armed_status_samples": float(np.count_nonzero(status_armed)),
        "armed_failsafe_samples": float(
            np.count_nonzero(status_armed_failsafe)
        ),
        "armed_gcs_loss_samples": float(
            np.count_nonzero(status_armed_gcs_loss)
        ),
        "armed_posctl_status_samples": float(
            np.count_nonzero(status_armed & (nav_state == 4))
        ),
        "manual_samples": float(manual_ts.size),
        "manual_valid_fraction": fraction_true(manual_valid),
        "manual_data_source_2_fraction": fraction_true(
            np.abs(manual_source - 2.0) <= 1e-6
        ),
        "direction_runs_total": float(len(direction_runs)),
        "positive_roll_runs": float(direction_counts["+roll"]),
        "negative_roll_runs": float(direction_counts["-roll"]),
        "positive_pitch_runs": float(direction_counts["+pitch"]),
        "negative_pitch_runs": float(direction_counts["-pitch"]),
        "maximum_directional_manual_yaw": max_directional_yaw,
        "excitation_roll_min_deg": math.degrees(roll_min),
        "excitation_roll_max_deg": math.degrees(roll_max),
        "excitation_pitch_min_deg": math.degrees(pitch_min),
        "excitation_pitch_max_deg": math.degrees(pitch_max),
        "excitation_roll_rate_min_rad_s": rate_x_min,
        "excitation_roll_rate_max_rad_s": rate_x_max,
        "excitation_pitch_rate_min_rad_s": rate_y_min,
        "excitation_pitch_rate_max_rad_s": rate_y_max,
        "excitation_body_rate_norm_max_rad_s":
            excitation_rate_norm_max,
        "moment_active_samples": float(
            np.count_nonzero(moment_active)
        ),
        "minimum_direction_moment_active_fraction":
            minimum_direction_moment_active_fraction,
        "minimum_direction_thrust_active_fraction":
            minimum_direction_thrust_active_fraction,
        "maximum_active_tilt_deg": math.degrees(
            maximum(moment["tilt_rad"][moment_active])
        ),
        "maximum_active_body_rate_norm_rad_s": maximum(
            moment["body_rate_norm_rad_s"][moment_active]
        ),
        "minimum_applied_roll_Nm": minimum(
            moment["applied_roll_nm"][moment_active]
        ),
        "maximum_applied_roll_Nm": maximum(
            moment["applied_roll_nm"][moment_active]
        ),
        "minimum_applied_pitch_Nm": minimum(
            moment["applied_pitch_nm"][moment_active]
        ),
        "maximum_applied_pitch_Nm": maximum(
            moment["applied_pitch_nm"][moment_active]
        ),
        "maximum_applied_roll_pitch_Nm": maximum_absolute(
            applied_physical[moment_active]
        ),
        "maximum_normalized_roll_pitch": maximum_absolute(
            normalized[moment_active]
        ),
        "maximum_transport_yaw_Nm": maximum_absolute(
            moment["transport_yaw_nm"]
        ),
        "maximum_applied_yaw_Nm": maximum_absolute(
            moment["applied_yaw_nm"]
        ),
        "maximum_normalized_yaw": maximum_absolute(
            moment["normalized_yaw"]
        ),
        "maximum_ineligible_applied_moment_Nm": maximum_absolute(
            applied_physical[ineligible]
        ),
        "maximum_ineligible_normalized_moment_delta":
            maximum_absolute(normalized_3[ineligible]),
        "maximum_moment_output_identity_error": maximum(
            output_identity_error
        ),
        "maximum_reported_moment_output_error": maximum_absolute(
            moment["output_error"]
        ),
        "maximum_moment_mapping_error": maximum(mapping_error),
        "maximum_active_moment_request_age_ms": maximum(
            moment["request_age_ms"][moment_active]
        ),
        "maximum_active_moment_sample_skew_ms": maximum(
            moment["sample_skew_ms"][moment_active]
        ),
        "maximum_active_moment_base_error": maximum_absolute(
            moment["base_error"][moment_active]
        ),
        "maximum_continuous_physical_moment_slew_Nm_s":
            moment_slew,
        "moment_physical_cap_min_Nm": minimum(
            moment["maximum_applied_roll_pitch_nm"]
        ),
        "moment_physical_cap_max_Nm": maximum(
            moment["maximum_applied_roll_pitch_nm"]
        ),
        "moment_normalized_cap_min": minimum(
            moment["maximum_applied_normalized"]
        ),
        "moment_normalized_cap_max": maximum(
            moment["maximum_applied_normalized"]
        ),
        "maximum_thrust_receiver_application_N": maximum_absolute(
            thrust["receiver_applied_correction_n"]
        ),
        "telemetry_gap_to_log_end_s": telemetry_gap_s,
    }

    print(f"Global recorded duration: {global_duration_s:.3f}s")
    print(f"Prospective debug instances: {prospect_instances}")
    print(f"Thrust debug instances: {thrust_instances}")
    print(f"Moment debug instances: {moment_instances}")

    print("\nQUALIFYING MANUAL DIRECTION RUNS")

    if direction_runs:
        for index, run in enumerate(direction_runs, start=1):
            relative_start = (run.start_us - start_us) * 1e-6
            relative_end = (run.end_us - start_us) * 1e-6
            moment_fraction = direction_active_fractions[index - 1]
            thrust_fraction = direction_thrust_active_fractions[index - 1]
            print(
                f"{index:02d} {run.label:>6s} "
                f"start_s={relative_start:.3f} "
                f"end_s={relative_end:.3f} "
                f"duration_s={run.duration_s:.3f} "
                f"samples={run.samples} "
                f"peak={run.peak_command:.6f} "
                f"moment_active_fraction={moment_fraction:.6f} "
                f"thrust_active_fraction={thrust_fraction:.6f}"
            )
    else:
        print("(none)")

    print("\nPHASE 2B FOUR-DIRECTION ACTIVE METRICS")

    for name, value in metrics.items():
        print_metric(name, float(value))

    checks = {
        "ulog_has_all_three_l1_debug_streams": (
            prospect_count >= 100
            and thrust_ts.size >= 100
            and moment_ts.size >= 100
        ),
        "logger_has_no_recorded_dropouts": len(dropouts) == 0,
        "vehicle_completed_one_armed_flight": (
            count_arm_cycles(arming_state) == 1
            and np.count_nonzero(status_armed) > 0
        ),
        "vehicle_never_entered_failsafe": (
            np.count_nonzero(status_armed_failsafe) == 0
        ),
        "no_gcs_link_loss_during_armed_flight": (
            np.count_nonzero(status_armed_gcs_loss) == 0
        ),
        "position_control_was_used_while_armed": (
            np.count_nonzero(status_armed & (nav_state == 4)) >= 5
        ),
        "manual_input_is_valid_qgc_source": (
            fraction_true(manual_valid) >= 0.99
            and (
                np.all(~np.isfinite(manual_source))
                or fraction_true(
                    np.abs(manual_source - 2.0) <= 1e-6
                ) >= 0.99
            )
        ),
        "four_direction_manual_coverage_is_present": (
            all(count >= 1 for count in direction_counts.values())
            and len(direction_runs) >= 4
        ),
        "manual_yaw_remained_centered": (
            np.isfinite(max_directional_yaw)
            and max_directional_yaw <= 0.05
        ),
        "physical_roll_pitch_excitation_is_bidirectional": (
            roll_min <= -MIN_PHYSICAL_ANGLE_RAD
            and roll_max >= MIN_PHYSICAL_ANGLE_RAD
            and pitch_min <= -MIN_PHYSICAL_ANGLE_RAD
            and pitch_max >= MIN_PHYSICAL_ANGLE_RAD
        ),
        "roll_pitch_rate_excitation_is_sufficient": (
            max(abs(rate_x_min), abs(rate_x_max))
            >= MIN_AXIS_RATE_RAD_S
            and max(abs(rate_y_min), abs(rate_y_max))
            >= MIN_AXIS_RATE_RAD_S
        ),
        "excitation_remained_inside_rate_safety_envelope": (
            np.isfinite(excitation_rate_norm_max)
            and excitation_rate_norm_max <= MAX_BODY_RATE_RAD_S
        ),
        "debug_schemas_are_expected": (
            np.all(np.abs(thrust["schema"] - 3.0) <= 1e-6)
            and np.all(np.abs(moment["schema"] - 2.0) <= 1e-6)
        ),
        "moment_receiver_application_is_enabled": (
            np.all(moment["application_enabled"] > 0.5)
        ),
        "moment_path_was_active_during_every_direction": (
            len(direction_active_fractions) >= 4
            and minimum_direction_moment_active_fraction >= 0.80
        ),
        "thrust_path_remained_active_during_every_direction": (
            len(direction_thrust_active_fractions) >= 4
            and minimum_direction_thrust_active_fraction >= 0.80
        ),
        "all_active_moment_validation_flags_are_valid":
            active_flags_valid,
        "moment_application_occurs_only_when_requested_accepted_and_eligible": (
            np.all(~moment_active | moment_apply_requested)
            and np.all(~moment_active | moment_accepted)
            and np.all(~moment_active | moment_local_eligible)
        ),
        "active_moment_correction_is_bidirectional_on_both_axes": (
            minimum(moment["applied_roll_nm"][moment_active]) < -1e-6
            and maximum(moment["applied_roll_nm"][moment_active]) > 1e-6
            and minimum(moment["applied_pitch_nm"][moment_active]) < -1e-6
            and maximum(moment["applied_pitch_nm"][moment_active]) > 1e-6
        ),
        "physical_roll_pitch_moment_cap_is_respected": (
            metrics["maximum_applied_roll_pitch_Nm"]
            <= EXPECTED_MOMENT_CAP_NM + CAP_TOLERANCE
        ),
        "normalized_roll_pitch_moment_cap_is_respected": (
            metrics["maximum_normalized_roll_pitch"]
            <= EXPECTED_NORMALIZED_CAP + CAP_TOLERANCE
        ),
        "yaw_moment_authority_is_exactly_zero": (
            metrics["maximum_transport_yaw_Nm"] <= ZERO_TOLERANCE
            and metrics["maximum_applied_yaw_Nm"] <= ZERO_TOLERANCE
            and metrics["maximum_normalized_yaw"] <= ZERO_TOLERANCE
        ),
        "moment_ineligible_fallback_is_exactly_stock": (
            metrics["maximum_ineligible_applied_moment_Nm"]
            <= ZERO_TOLERANCE
            and metrics[
                "maximum_ineligible_normalized_moment_delta"
            ] <= ZERO_TOLERANCE
        ),
        "moment_output_identity_and_mapping_are_correct": (
            metrics["maximum_moment_output_identity_error"]
            <= IDENTITY_TOLERANCE
            and metrics["maximum_reported_moment_output_error"]
            <= IDENTITY_TOLERANCE
            and metrics["maximum_moment_mapping_error"]
            <= MAPPING_TOLERANCE
        ),
        "active_moment_transport_timing_is_bounded": (
            metrics["maximum_active_moment_request_age_ms"] <= 20.0
            and metrics["maximum_active_moment_sample_skew_ms"] <= 20.0
        ),
        "active_moment_base_match_is_firmware_valid": (
            np.all(moment["base_match"][moment_active] > 0.5)
            and metrics["maximum_active_moment_base_error"] <= 0.05
        ),
        "continuous_physical_moment_slew_is_bounded": (
            np.isfinite(moment_slew)
            and moment_slew <= 0.00035
        ),
        "moment_caps_are_configured_correctly": (
            abs(
                metrics["moment_physical_cap_min_Nm"]
                - EXPECTED_MOMENT_CAP_NM
            ) <= CAP_TOLERANCE
            and abs(
                metrics["moment_physical_cap_max_Nm"]
                - EXPECTED_MOMENT_CAP_NM
            ) <= CAP_TOLERANCE
            and abs(
                metrics["moment_normalized_cap_min"]
                - EXPECTED_NORMALIZED_CAP
            ) <= CAP_TOLERANCE
            and abs(
                metrics["moment_normalized_cap_max"]
                - EXPECTED_NORMALIZED_CAP
            ) <= CAP_TOLERANCE
        ),
        "active_attitude_and_body_rate_remained_inside_firmware_envelope": (
            metrics["maximum_active_tilt_deg"] <= 10.0
            and metrics["maximum_active_body_rate_norm_rad_s"]
            <= MAX_BODY_RATE_RAD_S
        ),
        "thrust_receiver_authority_remained_bounded": (
            metrics["maximum_thrust_receiver_application_N"]
            <= EXPECTED_THRUST_CAP_N + 2e-5
        ),
        "lifecycle_counters_are_monotonic": (
            monotonic_non_decreasing(moment["accepted_cycles"])
            and monotonic_non_decreasing(moment["rejected_cycles"])
        ),
        "all_l1_telemetry_reaches_log_end": telemetry_gap_s <= 0.10,
    }

    print("\nPHASE 2B FOUR-DIRECTION ACTIVE CHECKS")

    for name, passed in checks.items():
        print(f"{name}: {int(bool(passed))}")

    passed = all(bool(value) for value in checks.values())

    print(f"\nRESULT: {'PASS' if passed else 'FAIL'}")

    if passed:
        print(
            "The final Phase 2B four-direction active roll/pitch gate "
            "passed. The log contains separate positive and negative "
            "manual roll and pitch commands with physical attitude/rate "
            "excitation, continuous active thrust and moment handoffs, "
            "bounded tiny roll/pitch authority, zero yaw authority, exact "
            "stock fallback, and no flight or logging safety event."
        )
    else:
        print(
            "Do not commit Phase 2B yet. Classify each failed check from "
            "this log before repeating the flight or changing authority."
        )

    return 0 if passed else 8


if __name__ == "__main__":
    raise SystemExit(main())
