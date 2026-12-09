"""Core trajectory evaluation using the ``evo`` Python API.

Evaluates NeRF, 3DGS, and baseline SLAM trajectories against ROVER position-only
ground truth using ``PoseRelation.point_distance`` (ignoring ground-truth
orientation) with camera-to-UGV-rotation-axis calibration and modality-aware
SE(3) / Sim(3) alignment.
"""

from __future__ import annotations

import copy
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Iterable, Optional, Union

import numpy as np

from nerf_3dgs_eval.algorithms import (
    get_algorithm,
    normalize_modality,
    requires_scale_alignment,
)
from nerf_3dgs_eval.calibration import (
    DEFAULT_CAMERA,
    DEFAULT_YAW_OFFSET_DEG,
    normalize_camera_name,
    transform_trajectory,
)
from nerf_3dgs_eval.io import (
    PathLike,
    interpolate_ground_truth_positions,
    load_trajectory,
    save_tum_trajectory,
)


@dataclass
class EvaluationResult:
    """Structured result for a single trajectory evaluation."""

    alignment: str
    num_gt_poses: int
    num_est_poses: int
    num_matched_poses: int
    ape_stats: dict[str, float]
    rpe_stats: Optional[dict[str, float]] = None
    algorithm: Optional[str] = None
    modality: Optional[str] = None
    camera: Optional[str] = None
    calibration_applied: bool = False
    ape_result: Any = field(default=None, repr=False)
    rpe_result: Any = field(default=None, repr=False)

    @property
    def ape_rmse(self) -> float:
        return float(self.ape_stats["rmse"])

    @property
    def rpe_rmse(self) -> Optional[float]:
        if self.rpe_stats is None:
            return None
        return float(self.rpe_stats["rmse"])

    def to_dict(self) -> dict[str, Any]:
        """Return a JSON-serializable summary dictionary."""
        return {
            "algorithm": self.algorithm,
            "modality": self.modality,
            "camera": self.camera,
            "alignment": self.alignment,
            "calibration_applied": self.calibration_applied,
            "num_gt_poses": self.num_gt_poses,
            "num_est_poses": self.num_est_poses,
            "num_matched_poses": self.num_matched_poses,
            "ape": {k: float(v) for k, v in self.ape_stats.items()},
            "rpe": (
                {k: float(v) for k, v in self.rpe_stats.items()}
                if self.rpe_stats is not None
                else None
            ),
        }


def _resolve_delta_unit(delta_unit: Union[str, Any]):
    """Convert a string delta unit ('m', 'f', 's') to ``evo.core.metrics.Unit``."""
    from evo.core.metrics import Unit

    if isinstance(delta_unit, Unit):
        return delta_unit

    mapping = {
        "m": Unit.meters,
        "meter": Unit.meters,
        "meters": Unit.meters,
        "f": Unit.frames,
        "frame": Unit.frames,
        "frames": Unit.frames,
        "s": Unit.seconds,
        "sec": Unit.seconds,
        "seconds": Unit.seconds,
    }
    key = str(delta_unit).strip().lower()
    if key not in mapping:
        raise ValueError(f"Unsupported rpe_delta_unit '{delta_unit}'. Use 'm', 'f', or 's'.")
    return mapping[key]


def _save_ape_plot(
    traj_ref,
    traj_est_aligned,
    ape_result,
    plot_path: PathLike,
) -> Path:
    """Save a 2D XY trajectory plot colored by APE point distance error."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from evo.tools import plot as evo_plot

    out_path = Path(plot_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)

    fig = plt.figure(figsize=(8, 6))
    ax = evo_plot.prepare_axis(fig, evo_plot.PlotMode.xy)
    evo_plot.traj(ax, evo_plot.PlotMode.xy, traj_ref, style="--", color="gray", label="ground truth")
    evo_plot.traj_colormap(
        ax,
        traj_est_aligned,
        ape_result.np_arrays["error_array"],
        evo_plot.PlotMode.xy,
        min_map=ape_result.stats["min"],
        max_map=ape_result.stats["max"],
        title="APE (point_distance) [m]",
    )
    ax.legend()
    fig.tight_layout()
    fig.savefig(str(out_path), dpi=150)
    plt.close(fig)
    return out_path


def evaluate_trajectory(
    gt: Union[PathLike, Any],
    est: Union[PathLike, Any],
    *,
    camera: Optional[Union[str, np.ndarray]] = DEFAULT_CAMERA,
    algorithm: Optional[str] = None,
    modality: Optional[str] = None,
    rgb_timestamps_path: Optional[PathLike] = None,
    correct_scale: Optional[bool] = None,
    apply_calibration: Optional[bool] = None,
    yaw_offset_deg: float = DEFAULT_YAW_OFFSET_DEG,
    t_max_diff: float = 0.01,
    t_offset: float = 0.0,
    interpolate_gt: bool = False,
    compute_rpe: bool = False,
    rpe_delta: float = 1.0,
    rpe_delta_unit: Union[str, Any] = "m",
    rpe_all_pairs: bool = True,
    gt_format: str = "auto",
    est_format: str = "auto",
    save_transformed_path: Optional[PathLike] = None,
    save_ape_zip: Optional[PathLike] = None,
    save_rpe_zip: Optional[PathLike] = None,
    plot_path: Optional[PathLike] = None,
) -> EvaluationResult:
    """Evaluate a SLAM trajectory against position-only ROVER ground truth using ``evo``.

    Args:
        gt: Ground-truth trajectory file path or ``PoseTrajectory3D``.
        est: Estimated SLAM trajectory file path (`.txt`, `.csv`, `.json`, `.npy`)
            or ``PoseTrajectory3D``.
        camera: Camera sensor (default ``"d435i"``) or custom 4x4 calibration matrix.
        algorithm: Optional SLAM algorithm name (e.g. ``"monogs"``, ``"photo-slam"``,
            ``"glorie-slam"``, ``"splat-slam"``, ``"go-slam"``, ``"orbeez-slam"``,
            ``"co-slam"``, ``"gs-icp-slam"``, ``"orb-slam3"``, ``"droid-slam"``,
            ``"dpv-slam"``).
        modality: Sensor modality (``"mono"``, ``"rgbd"``, ``"stereo"``). Selects
            Sim(3) for ``"mono"`` and SE(3) for metric modalities unless
            ``correct_scale`` is explicitly set.
        rgb_timestamps_path: Optional path to ``rgb.txt``. Required for MonoGS
            ``trj_final.json`` and GS-ICP-SLAM ``trajectory_estimated.npy``, and
            used to replace frame-index timestamps for GO-SLAM, GlORIE-SLAM, and
            Splat-SLAM.
        correct_scale: Explicit override for Sim(3) (``True``) vs SE(3) (``False``).
        apply_calibration: If ``True``, transforms ``est`` from the front-mounted
            camera frame to the UGV's rotation axis. Defaults to ``True`` for
            6-DoF trajectories and ``False`` for position-only outputs (such as
            GS-ICP-SLAM ``.npy`` files without orientation).
        yaw_offset_deg: Calibration yaw offset in degrees around z (default ``90.0``).
        t_max_diff: Maximum timestamp difference (seconds) for ``evo`` association.
        t_offset: Constant timestamp offset (seconds) added to ``est`` during association.
        interpolate_gt: If ``True``, linearly interpolates ground-truth positions at
            the estimated timestamps before association.
        compute_rpe: If ``True``, also computes Relative Pose Error (RPE).
        rpe_delta: RPE delta value (default ``1.0``).
        rpe_delta_unit: RPE delta unit (``"m"``, ``"f"``, or ``"s"``; default ``"m"``).
        rpe_all_pairs: Whether to evaluate all overlapping pairs for RPE (default ``True``).
        gt_format: Ground-truth file format (default ``"auto"``).
        est_format: Estimated trajectory file format (default ``"auto"``).
        save_transformed_path: Optional path to export the prepared/calibrated trajectory in TUM format.
        save_ape_zip: Optional output path for the ``evo`` APE result ``.zip``.
        save_rpe_zip: Optional output path for the ``evo`` RPE result ``.zip``.
        plot_path: Optional output path for a 2D XY trajectory APE plot.

    Returns:
        An :class:`EvaluationResult` containing APE (and optional RPE) statistics.
    """
    from evo import main_ape, main_rpe
    from evo.core import metrics, sync
    from evo.tools import file_interface

    spec = get_algorithm(algorithm) if algorithm is not None else None
    algo_name = spec.name if spec is not None else None

    norm_modality = normalize_modality(modality) if modality is not None else None

    if correct_scale is None:
        use_scale = requires_scale_alignment(norm_modality) if norm_modality else False
    else:
        use_scale = bool(correct_scale)

    is_npy = isinstance(est, (str, Path)) and Path(est).suffix.lower() == ".npy"
    has_orientation = not is_npy and (spec.has_orientation if spec is not None else True)

    if apply_calibration is None:
        do_calibration = has_orientation and camera is not None
    else:
        do_calibration = bool(apply_calibration)

    camera_label: Optional[str] = None
    if isinstance(camera, str):
        camera_label = normalize_camera_name(camera)
    elif isinstance(camera, np.ndarray):
        camera_label = "custom"

    traj_ref = (
        load_trajectory(gt, file_format=gt_format)
        if isinstance(gt, (str, Path))
        else copy.deepcopy(gt)
    )
    traj_est = (
        load_trajectory(est, file_format=est_format, rgb_timestamps_path=rgb_timestamps_path)
        if isinstance(est, (str, Path))
        else copy.deepcopy(est)
    )

    num_gt_poses = traj_ref.num_poses
    num_est_poses = traj_est.num_poses

    if do_calibration:
        if camera is None:
            raise ValueError(
                "camera must be specified when apply_calibration=True "
                "(e.g. 'd435i', 't265', 'pi_cam_02', or a 4x4 numpy array)."
            )
        traj_est = transform_trajectory(traj_est, camera=camera, yaw_offset_deg=yaw_offset_deg)

    if save_transformed_path is not None:
        save_tum_trajectory(traj_est, save_transformed_path)

    if interpolate_gt:
        traj_ref = interpolate_ground_truth_positions(
            traj_ref, np.asarray(traj_est.timestamps, dtype=np.float64) + t_offset
        )

    traj_ref_sync, traj_est_sync = sync.associate_trajectories(
        traj_ref,
        traj_est,
        max_diff=t_max_diff,
        offset_2=t_offset,
    )

    ape_res = main_ape.ape(
        traj_ref=traj_ref_sync,
        traj_est=copy.deepcopy(traj_est_sync),
        pose_relation=metrics.PoseRelation.point_distance,
        align=True,
        correct_scale=use_scale,
    )

    if save_ape_zip is not None:
        out_zip = Path(save_ape_zip)
        out_zip.parent.mkdir(parents=True, exist_ok=True)
        file_interface.save_res_file(str(out_zip), ape_res, confirm_overwrite=False)

    if plot_path is not None:
        traj_est_aligned = copy.deepcopy(traj_est_sync)
        traj_est_aligned.align(traj_ref_sync, correct_scale=use_scale)
        _save_ape_plot(traj_ref_sync, traj_est_aligned, ape_res, plot_path)

    rpe_res = None
    rpe_stats = None
    if compute_rpe:
        unit = _resolve_delta_unit(rpe_delta_unit)
        rpe_res = main_rpe.rpe(
            traj_ref=traj_ref_sync,
            traj_est=copy.deepcopy(traj_est_sync),
            pose_relation=metrics.PoseRelation.point_distance,
            delta=rpe_delta,
            delta_unit=unit,
            all_pairs=rpe_all_pairs,
            align=True,
            correct_scale=use_scale,
        )
        rpe_stats = {k: float(v) for k, v in rpe_res.stats.items()}
        if save_rpe_zip is not None:
            out_rpe_zip = Path(save_rpe_zip)
            out_rpe_zip.parent.mkdir(parents=True, exist_ok=True)
            file_interface.save_res_file(str(out_rpe_zip), rpe_res, confirm_overwrite=False)

    return EvaluationResult(
        algorithm=algo_name,
        modality=norm_modality,
        camera=camera_label,
        alignment="sim3" if use_scale else "se3",
        calibration_applied=do_calibration,
        num_gt_poses=num_gt_poses,
        num_est_poses=num_est_poses,
        num_matched_poses=traj_ref_sync.num_poses,
        ape_stats={k: float(v) for k, v in ape_res.stats.items()},
        rpe_stats=rpe_stats,
        ape_result=ape_res,
        rpe_result=rpe_res,
    )


def evaluate_trials(
    gt: PathLike,
    est_paths: Iterable[PathLike],
    **eval_kwargs,
) -> dict[str, Any]:
    """Evaluate multiple trials of a SLAM method on one sequence and aggregate metrics."""
    paths = list(est_paths)
    trial_results: list[dict[str, Any]] = []
    ape_rmses: list[float] = []
    rpe_rmses: list[float] = []

    for idx, est_path in enumerate(paths):
        path_obj = Path(est_path)
        if not path_obj.is_file():
            trial_results.append({"trial": idx, "path": str(path_obj), "status": "missing"})
            continue

        try:
            res = evaluate_trajectory(gt=gt, est=path_obj, **eval_kwargs)
            entry = {"trial": idx, "path": str(path_obj), "status": "ok", **res.to_dict()}
            trial_results.append(entry)
            if np.isfinite(res.ape_rmse):
                ape_rmses.append(res.ape_rmse)
            if res.rpe_rmse is not None and np.isfinite(res.rpe_rmse):
                rpe_rmses.append(res.rpe_rmse)
        except Exception as exc:
            trial_results.append(
                {"trial": idx, "path": str(path_obj), "status": "failed", "error": str(exc)}
            )

    return {
        "total_trials": len(paths),
        "successful_trials": len(ape_rmses),
        "ape_rmse_mean": float(np.mean(ape_rmses)) if ape_rmses else None,
        "ape_rmse_std": float(np.std(ape_rmses)) if ape_rmses else None,
        "rpe_rmse_mean": float(np.mean(rpe_rmses)) if rpe_rmses else None,
        "rpe_rmse_std": float(np.std(rpe_rmses)) if rpe_rmses else None,
        "trials": trial_results,
    }
