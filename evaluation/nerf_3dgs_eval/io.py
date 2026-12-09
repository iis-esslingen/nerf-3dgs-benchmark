"""Trajectory I/O and format conversion utilities for NeRF & 3DGS SLAM methods.

Supports:
- Standard TUM files (``timestamp tx ty tz qx qy qz qw``)
- Frame-indexed TUM files (e.g., GO-SLAM, GlORIE-SLAM, Splat-SLAM) paired with
  an RGB timestamp file (``rgb.txt``)
- MonoGS JSON trajectories (``trj_final.json`` with ``trj_id`` and 4x4 ``trj_est``)
- GS-ICP-SLAM NumPy position trajectories (``trajectory_estimated.npy``)
- Position-only ground truth (``timestamp tx ty tz``) and EuRoC CSV files
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Optional, Union

import numpy as np
from scipy.spatial.transform import Rotation

PathLike = Union[str, Path]


def load_rgb_timestamps(rgb_txt_path: PathLike) -> np.ndarray:
    """Load frame timestamps (first column) from a TUM-style ``rgb.txt`` file."""
    path = Path(rgb_txt_path)
    if not path.is_file():
        raise FileNotFoundError(f"RGB timestamp file not found: {path}")

    timestamps: list[float] = []
    with path.open("r", encoding="utf-8") as handle:
        for raw_line in handle:
            line = raw_line.strip()
            if not line or line.startswith("#"):
                continue
            token = line.replace(",", " ").split()[0]
            try:
                timestamps.append(float(token))
            except ValueError:
                continue

    if not timestamps:
        raise ValueError(f"No valid timestamps found in {path}")
    return _normalize_timestamps(np.asarray(timestamps, dtype=np.float64))


def _parse_numeric_rows(filepath: Path) -> np.ndarray:
    """Read numeric trajectory rows, skipping comments and header lines."""
    rows: list[list[float]] = []
    with filepath.open("r", encoding="utf-8") as handle:
        for raw_line in handle:
            line = raw_line.strip()
            if not line or line.startswith("#"):
                continue
            parts = line.replace(",", " ").split()
            try:
                values = [float(p) for p in parts]
            except ValueError:
                continue
            rows.append(values)

    if not rows:
        raise ValueError(f"No valid trajectory rows found in {filepath}")

    n_cols = len(rows[0])
    if any(len(r) != n_cols for r in rows):
        raise ValueError(f"Inconsistent column counts in trajectory file {filepath}")

    return np.asarray(rows, dtype=np.float64)


def _normalize_timestamps(timestamps: np.ndarray) -> np.ndarray:
    """Convert nanosecond timestamps (e.g. EuRoC) to seconds if detected."""
    ts = np.asarray(timestamps, dtype=np.float64).copy()
    if ts.size > 0 and np.median(np.abs(ts)) > 1e14:
        ts *= 1e-9
    return ts


def _sanitize_quats_wxyz(quats_wxyz: np.ndarray) -> np.ndarray:
    """Ensure finite, unit-norm wxyz quaternions (fallback to identity)."""
    quats = np.asarray(quats_wxyz, dtype=np.float64).copy()
    norms = np.linalg.norm(quats, axis=1)
    bad = ~np.isfinite(norms) | (norms == 0.0) | ~np.all(np.isfinite(quats), axis=1)
    if np.any(bad):
        quats[bad] = np.array([1.0, 0.0, 0.0, 0.0])
        norms[bad] = 1.0
    return quats / norms[:, np.newaxis]


def _load_monogs_json(path: Path, rgb_timestamps_path: Optional[PathLike]):
    """Load a MonoGS ``trj_final.json`` file into a PoseTrajectory3D."""
    from evo.core.trajectory import PoseTrajectory3D

    if rgb_timestamps_path is None:
        raise ValueError(
            f"rgb_timestamps_path (rgb.txt) is required to load MonoGS JSON trajectory: {path}"
        )

    with path.open("r", encoding="utf-8") as handle:
        data = json.load(handle)

    if "trj_id" not in data or "trj_est" not in data:
        raise ValueError(f"Invalid MonoGS trajectory JSON (expected 'trj_id' and 'trj_est'): {path}")

    rgb_ts = load_rgb_timestamps(rgb_timestamps_path)
    trj_ids = data["trj_id"]
    trj_est = data["trj_est"]

    timestamps: list[float] = []
    positions: list[np.ndarray] = []
    quats_wxyz: list[np.ndarray] = []

    for frame_id, pose_raw in zip(trj_ids, trj_est):
        idx = int(frame_id)
        if idx < 0 or idx >= len(rgb_ts):
            break
        pose = np.asarray(pose_raw, dtype=np.float64)
        if pose.shape != (4, 4) or not np.all(np.isfinite(pose)):
            continue
        quat_xyzw = Rotation.from_matrix(pose[:3, :3]).as_quat()
        timestamps.append(float(rgb_ts[idx]))
        positions.append(pose[:3, 3])
        quats_wxyz.append(quat_xyzw[[3, 0, 1, 2]])

    if not timestamps:
        raise ValueError(f"No valid poses extracted from MonoGS trajectory: {path}")

    return PoseTrajectory3D(
        positions_xyz=np.asarray(positions, dtype=np.float64),
        orientations_quat_wxyz=_sanitize_quats_wxyz(np.asarray(quats_wxyz, dtype=np.float64)),
        timestamps=np.asarray(timestamps, dtype=np.float64),
    )


def _load_gs_icp_npy(path: Path, rgb_timestamps_path: Optional[PathLike]):
    """Load a GS-ICP-SLAM ``trajectory_estimated.npy`` file into a PoseTrajectory3D."""
    from evo.core.trajectory import PoseTrajectory3D

    if rgb_timestamps_path is None:
        raise ValueError(
            f"rgb_timestamps_path (rgb.txt) is required to load GS-ICP-SLAM .npy trajectory: {path}"
        )

    arr = np.load(str(path))
    if arr.ndim != 2:
        raise ValueError(f"Expected 2D array in {path}, got shape {arr.shape}")

    # GS-ICP-SLAM saves positions with shape (3, N); transpose to (N, 3)
    if arr.shape[0] == 3 and arr.shape[1] != 3:
        positions = arr.T.astype(np.float64)
    elif arr.shape[1] == 3:
        positions = arr.astype(np.float64)
    else:
        raise ValueError(f"Expected shape (3, N) or (N, 3) in {path}, got {arr.shape}")

    rgb_ts = load_rgb_timestamps(rgb_timestamps_path)
    n = min(len(positions), len(rgb_ts))
    if n == 0:
        raise ValueError(f"Empty trajectory or RGB timestamps for {path}")

    positions = positions[:n]
    timestamps = rgb_ts[:n]
    quats_wxyz = np.zeros((n, 4), dtype=np.float64)
    quats_wxyz[:, 0] = 1.0  # identity quaternion (position-only)

    return PoseTrajectory3D(
        positions_xyz=positions,
        orientations_quat_wxyz=quats_wxyz,
        timestamps=timestamps,
    )


def load_trajectory(
    filepath: PathLike,
    file_format: str = "auto",
    rgb_timestamps_path: Optional[PathLike] = None,
):
    """Load a trajectory file into an ``evo.core.trajectory.PoseTrajectory3D``.

    Args:
        filepath: Path to the trajectory file (`.txt`, `.csv`, `.json`, or `.npy`).
        file_format: One of ``"auto"``, ``"tum"``, ``"euroc"``, ``"xyz"``,
            ``"monogs_json"``, or ``"gs_icp_npy"``.
        rgb_timestamps_path: Optional path to ``rgb.txt``. Required for MonoGS
            JSON and GS-ICP-SLAM ``.npy`` trajectories; when provided for TUM
            files (e.g. GO-SLAM, GlORIE-SLAM, Splat-SLAM), replaces the
            timestamp column with the corresponding ``rgb.txt`` timestamps.

    Returns:
        An ``evo.core.trajectory.PoseTrajectory3D`` instance.
    """
    from evo.core.trajectory import PoseTrajectory3D
    from evo.tools import file_interface

    path = Path(filepath)
    if not path.is_file():
        raise FileNotFoundError(f"Trajectory file not found: {path}")

    fmt = file_format.strip().lower()
    if fmt == "auto":
        suffix = path.suffix.lower()
        if suffix == ".json":
            fmt = "monogs_json"
        elif suffix == ".npy":
            fmt = "gs_icp_npy"

    if fmt == "monogs_json":
        return _load_monogs_json(path, rgb_timestamps_path)
    if fmt == "gs_icp_npy":
        return _load_gs_icp_npy(path, rgb_timestamps_path)
    if fmt == "tum" and rgb_timestamps_path is None:
        return file_interface.read_tum_trajectory_file(str(path))
    if fmt == "euroc":
        return file_interface.read_euroc_csv_trajectory(str(path))
    if fmt not in {"auto", "tum", "xyz"}:
        raise ValueError(
            f"Unsupported file_format '{file_format}'. "
            "Use 'auto', 'tum', 'euroc', 'xyz', 'monogs_json', or 'gs_icp_npy'."
        )

    data = _parse_numeric_rows(path)
    timestamps = _normalize_timestamps(data[:, 0])
    positions = data[:, 1:4]
    n_cols = data.shape[1]

    if rgb_timestamps_path is not None:
        rgb_ts = load_rgb_timestamps(rgb_timestamps_path)
        n = min(len(data), len(rgb_ts))
        timestamps = rgb_ts[:n]
        positions = positions[:n]
        data = data[:n]

    if fmt == "xyz" or n_cols == 4:
        quats_wxyz = np.zeros((len(timestamps), 4), dtype=np.float64)
        quats_wxyz[:, 0] = 1.0
    elif n_cols == 8:
        quats_xyzw = data[:, 4:8]
        quats_wxyz = quats_xyzw[:, [3, 0, 1, 2]]
    elif n_cols >= 8:
        quats_wxyz = data[:, 4:8]
    else:
        raise ValueError(
            f"Unsupported column count ({n_cols}) in {path}. Expected 4 (xyz), 8 (TUM), or >=8 (EuRoC)."
        )

    return PoseTrajectory3D(
        positions_xyz=positions,
        orientations_quat_wxyz=_sanitize_quats_wxyz(quats_wxyz),
        timestamps=timestamps,
    )


def save_tum_trajectory(trajectory, filepath: PathLike) -> Path:
    """Write an ``evo`` PoseTrajectory3D to disk in TUM format."""
    from evo.tools import file_interface

    path = Path(filepath)
    path.parent.mkdir(parents=True, exist_ok=True)
    file_interface.write_tum_trajectory_file(str(path), trajectory)
    return path


def interpolate_ground_truth_positions(
    gt_trajectory,
    target_timestamps: np.ndarray,
):
    """Linearly interpolate position-only ground truth onto ``target_timestamps``."""
    from evo.core.trajectory import PoseTrajectory3D

    gt_ts = np.asarray(gt_trajectory.timestamps, dtype=np.float64)
    gt_xyz = np.asarray(gt_trajectory.positions_xyz, dtype=np.float64)
    order = np.argsort(gt_ts)
    gt_ts = gt_ts[order]
    gt_xyz = gt_xyz[order]

    query_ts = np.asarray(target_timestamps, dtype=np.float64)
    in_bounds = (query_ts >= gt_ts[0]) & (query_ts <= gt_ts[-1])
    query_ts = query_ts[in_bounds]
    if query_ts.size == 0:
        raise ValueError("No overlap between estimated timestamps and ground-truth time range.")

    interp_xyz = np.column_stack(
        [np.interp(query_ts, gt_ts, gt_xyz[:, axis]) for axis in range(3)]
    )
    quats_wxyz = np.zeros((len(query_ts), 4), dtype=np.float64)
    quats_wxyz[:, 0] = 1.0

    return PoseTrajectory3D(
        positions_xyz=interp_xyz,
        orientations_quat_wxyz=quats_wxyz,
        timestamps=query_ts,
    )
