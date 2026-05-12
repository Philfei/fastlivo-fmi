#!/usr/bin/env python3
"""
Export the state trajectory and continue IMU integration from its last row.

Usage:
  python script/integrate_imu_from_state.py \
      --state build/logs/state.txt \
      --data-dir /home/lrs/Data/a13/data/data_control_260413_1 \
      --output build/logs/state_imu_integrated_tum.txt
"""

import argparse
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, List, Optional, Sequence

import numpy as np

try:
    from script.export_imu_raw_data import ensure_proto_modules, iter_imu_messages, load_imu_files
except ModuleNotFoundError:
    from export_imu_raw_data import ensure_proto_modules, iter_imu_messages, load_imu_files


@dataclass
class StateSnapshot:
    timestamp: float
    quat: np.ndarray
    pos: np.ndarray
    vel: np.ndarray
    bias_g: np.ndarray
    bias_a: np.ndarray
    gravity: np.ndarray


@dataclass
class ImuSample:
    timestamp: float
    acc: np.ndarray
    gyr: np.ndarray


@dataclass
class IntegratedRecord:
    timestamp: float
    pos: np.ndarray
    vel: np.ndarray
    quat: np.ndarray
    acc_unbiased: np.ndarray
    gyr_unbiased: np.ndarray


DEFAULT_STATE_HEADER = [
    "timestamp",
    "qx",
    "qy",
    "qz",
    "qw",
    "px",
    "py",
    "pz",
    "vx",
    "vy",
    "vz",
    "bg_x",
    "bg_y",
    "bg_z",
    "ba_x",
    "ba_y",
    "ba_z",
    "gx",
    "gy",
    "gz",
]


def _index_by_name(header: Sequence[str]) -> dict:
    return {name: idx for idx, name in enumerate(header)}


def _find_first(index: dict, names: Sequence[str]) -> int:
    for name in names:
        if name in index:
            return index[name]
    raise ValueError(f"Missing required state column, tried: {', '.join(names)}")


def _read_vector(values: Sequence[float], index: dict, candidates: Sequence[Sequence[str]]) -> np.ndarray:
    return np.array([values[_find_first(index, names)] for names in candidates], dtype=float)


def state_from_values(values: Sequence[float], header: Sequence[str]) -> StateSnapshot:
    if len(values) < len(header):
        raise ValueError(f"State row has {len(values)} values, but header has {len(header)} columns")

    index = _index_by_name(header)
    timestamp = values[_find_first(index, ("timestamp", "time", "ts"))]
    quat = _read_vector(values, index, (("qx", "q_x"), ("qy", "q_y"), ("qz", "q_z"), ("qw", "q_w")))
    pos = _read_vector(values, index, (("px", "p_x"), ("py", "p_y"), ("pz", "p_z")))
    vel = _read_vector(values, index, (("vx", "v_x"), ("vy", "v_y"), ("vz", "v_z")))
    bias_g = _read_vector(
        values,
        index,
        (("bg_x", "bias_g_x"), ("bg_y", "bias_g_y"), ("bg_z", "bias_g_z")),
    )
    bias_a = _read_vector(
        values,
        index,
        (("ba_x", "bias_a_x"), ("ba_y", "bias_a_y"), ("ba_z", "bias_a_z")),
    )
    gravity = _read_vector(
        values,
        index,
        (("gx", "g_x", "gravity_x"), ("gy", "g_y", "gravity_y"), ("gz", "g_z", "gravity_z")),
    )
    return StateSnapshot(timestamp, quat, pos, vel, bias_g, bias_a, gravity)


def quaternion_to_rotation_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    return np.array(
        [
            [1 - 2 * y * y - 2 * z * z, 2 * x * y - 2 * w * z, 2 * x * z + 2 * w * y],
            [2 * x * y + 2 * w * z, 1 - 2 * x * x - 2 * z * z, 2 * y * z - 2 * w * x],
            [2 * x * z - 2 * w * y, 2 * y * z + 2 * w * x, 1 - 2 * x * x - 2 * y * y],
        ]
    )


def so3_skew(axis: np.ndarray) -> np.ndarray:
    return np.array(
        [
            [0, -axis[2], axis[1]],
            [axis[2], 0, -axis[0]],
            [-axis[1], axis[0], 0],
        ]
    )


def so3_exp(omega: np.ndarray) -> np.ndarray:
    theta = np.linalg.norm(omega)
    if theta < 1e-8:
        return np.eye(3)
    axis = omega / theta
    sin_theta = np.sin(theta)
    cos_theta = np.cos(theta)
    return cos_theta * np.eye(3) + (1 - cos_theta) * np.outer(axis, axis) + sin_theta * so3_skew(axis)


def quaternion_from_rotation_matrix(matrix: np.ndarray) -> np.ndarray:
    trace = matrix[0, 0] + matrix[1, 1] + matrix[2, 2]
    if trace > 0:
        scale = np.sqrt(trace + 1.0) * 2
        qw = 0.25 * scale
        qx = (matrix[2, 1] - matrix[1, 2]) / scale
        qy = (matrix[0, 2] - matrix[2, 0]) / scale
        qz = (matrix[1, 0] - matrix[0, 1]) / scale
    elif matrix[0, 0] > matrix[1, 1] and matrix[0, 0] > matrix[2, 2]:
        scale = np.sqrt(1.0 + matrix[0, 0] - matrix[1, 1] - matrix[2, 2]) * 2
        qw = (matrix[2, 1] - matrix[1, 2]) / scale
        qx = 0.25 * scale
        qy = (matrix[0, 1] + matrix[1, 0]) / scale
        qz = (matrix[0, 2] + matrix[2, 0]) / scale
    elif matrix[1, 1] > matrix[2, 2]:
        scale = np.sqrt(1.0 + matrix[1, 1] - matrix[0, 0] - matrix[2, 2]) * 2
        qw = (matrix[0, 2] - matrix[2, 0]) / scale
        qx = (matrix[0, 1] + matrix[1, 0]) / scale
        qy = 0.25 * scale
        qz = (matrix[1, 2] + matrix[2, 1]) / scale
    else:
        scale = np.sqrt(1.0 + matrix[2, 2] - matrix[0, 0] - matrix[1, 1]) * 2
        qw = (matrix[1, 0] - matrix[0, 1]) / scale
        qx = (matrix[0, 2] + matrix[2, 0]) / scale
        qy = (matrix[1, 2] + matrix[2, 1]) / scale
        qz = 0.25 * scale
    quat = np.array([qx, qy, qz, qw], dtype=float)
    return quat / np.linalg.norm(quat)


def read_states(path: Path) -> List[StateSnapshot]:
    header: Optional[List[str]] = None
    states: List[StateSnapshot] = []
    with path.open("r", encoding="utf-8", errors="ignore") as handle:
        for line in handle:
            stripped = line.strip()
            if not stripped:
                continue
            if stripped.startswith("#"):
                tokens = stripped.lstrip("#").strip().split()
                if tokens:
                    header = tokens
                continue
            try:
                values = [float(value) for value in stripped.split()]
            except ValueError:
                continue
            states.append(state_from_values(values, header or DEFAULT_STATE_HEADER))

    if not states:
        raise ValueError(f"No valid state rows found in {path}")
    return states


def read_last_state(path: Path) -> StateSnapshot:
    return read_states(path)[-1]


def iter_dataset_imu_samples(data_dir: Path) -> Iterable[ImuSample]:
    imu_module = ensure_proto_modules()
    imu_files = load_imu_files(data_dir)
    if not imu_files:
        raise ValueError(f"No imu pb files found in {data_dir}/imu")
    for timestamp, msg, _ in iter_imu_messages(imu_files, imu_module):
        acc = msg.linear_acceleration
        gyr = msg.angular_velocity
        yield ImuSample(
            timestamp=timestamp,
            acc=np.array([acc.x, acc.y, acc.z], dtype=float),
            gyr=np.array([gyr.x, gyr.y, gyr.z], dtype=float),
        )


def integrate_samples_from_state(
    state: StateSnapshot,
    samples: Iterable[ImuSample],
    max_duration: Optional[float] = None,
) -> List[IntegratedRecord]:
    pos = state.pos.astype(float).copy()
    vel = state.vel.astype(float).copy()
    quat = state.quat.astype(float).copy()
    gravity = state.gravity.astype(float)
    current_time = state.timestamp
    dtheta0 = np.zeros(3)
    dvel0 = np.zeros(3)
    records = [
        IntegratedRecord(
            timestamp=current_time,
            pos=pos.copy(),
            vel=vel.copy(),
            quat=quat.copy(),
            acc_unbiased=np.zeros(3),
            gyr_unbiased=np.zeros(3),
        )
    ]

    for sample in samples:
        if sample.timestamp <= state.timestamp:
            continue
        if max_duration is not None and sample.timestamp - state.timestamp > max_duration:
            break

        dt = sample.timestamp - current_time
        if dt <= 0.0:
            continue

        acc_imu = sample.acc - state.bias_a
        angvel = sample.gyr - state.bias_g
        rot = quaternion_to_rotation_matrix(*quat)

        dtheta1 = angvel * dt
        dvel1 = acc_imu * dt
        dvfb = dvel1 + np.cross(dtheta1, dvel1) / 2.0
        dvfb += (np.cross(dtheta0, dvel1) + np.cross(dvel0, dtheta1)) / 12.0
        theta_temp = dtheta1 + np.cross(dtheta0, dtheta1) / 12.0

        vel_new = vel + rot @ dvfb + gravity * dt
        pos_new = pos + (vel + vel_new) * dt / 2.0
        rot_new = rot @ so3_exp(theta_temp)
        quat_new = quaternion_from_rotation_matrix(rot_new)

        current_time = sample.timestamp
        pos = pos_new
        vel = vel_new
        quat = quat_new
        dtheta0 = dtheta1
        dvel0 = dvel1
        records.append(
            IntegratedRecord(
                timestamp=current_time,
                pos=pos.copy(),
                vel=vel.copy(),
                quat=quat.copy(),
                acc_unbiased=acc_imu.copy(),
                gyr_unbiased=angvel.copy(),
            )
        )

    return records


def record_from_state(state: StateSnapshot) -> IntegratedRecord:
    return IntegratedRecord(
        timestamp=state.timestamp,
        pos=state.pos.copy(),
        vel=state.vel.copy(),
        quat=state.quat.copy(),
        acc_unbiased=np.zeros(3),
        gyr_unbiased=np.zeros(3),
    )


def build_output_records(
    state_path: Path,
    samples: Iterable[ImuSample],
    max_duration: Optional[float] = None,
) -> List[IntegratedRecord]:
    states = read_states(state_path)
    state_records = [record_from_state(state) for state in states]
    integrated_records = integrate_samples_from_state(
        states[-1],
        samples,
        max_duration=max_duration,
    )
    return state_records + integrated_records[1:]


def write_records(path: Path, records: Sequence[IntegratedRecord]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as handle:
        handle.write("# timestamp tx ty tz qx qy qz qw\n")
        for record in records:
            values = [
                record.timestamp,
                *record.pos,
                *record.quat,
            ]
            handle.write(" ".join(f"{value:.9f}" for value in values) + "\n")


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Continue IMU integration from the last row in state.txt."
    )
    parser.add_argument(
        "--state",
        type=Path,
        default=Path("build/logs/state.txt"),
        help="State file produced by fastlivo-fmi.",
    )
    parser.add_argument(
        "--data-dir",
        type=Path,
        required=True,
        help="Dataset root containing imu/*.pb.",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("build/logs/state_imu_integrated_tum.txt"),
        help="Output TUM trajectory text file.",
    )
    parser.add_argument(
        "--max-duration",
        type=float,
        default=None,
        help="Optional integration duration limit in seconds from the state timestamp.",
    )
    args = parser.parse_args()

    states = read_states(args.state)
    integrated_records = integrate_samples_from_state(
        states[-1],
        iter_dataset_imu_samples(args.data_dir),
        max_duration=args.max_duration,
    )
    records = [record_from_state(state) for state in states] + integrated_records[1:]
    write_records(args.output, records)
    print(
        f"Wrote {len(states)} state trajectory rows and "
        f"{max(len(integrated_records) - 1, 0)} integrated IMU rows from "
        f"{states[-1].timestamp:.6f}; wrote {args.output}"
    )


if __name__ == "__main__":
    main()
