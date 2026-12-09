# nerf-3dgs-eval

Lightweight Python utility library and CLI for evaluating NeRF, 3D Gaussian Splatting (3DGS), and baseline SLAM trajectories on the [NeRF and Gaussian Splatting SLAM in the Wild](https://github.com/iis-esslingen/nerf-3dgs-benchmark) benchmark using the [`evo`](https://github.com/michaelgrupp/evo) Python API (no subprocess calls).

## Features

- **Position-only ground truth**: Uses `evo.core.metrics.PoseRelation.point_distance` for both APE and RPE because the ROVER total-station ground truth provides 3D positions (at the tracking prism aligned with the UGV's rotation axis) without orientation.
- **Camera-to-rotation-axis calibration**: Transforms estimated 6-DoF trajectories from the front-mounted camera frames (`d435i` by default, plus `t265` and `pi_cam_02`) to the UGV's rotation axis, compensating for the lever-arm offset during in-place rotations.
- **Native multi-format trajectory loading**: Automatically handles the different output formats across all 11 benchmarked SLAM methods:
  - Standard TUM `.txt`/`.csv` (**ORB-SLAM3**, **DROID-SLAM**, **DPV-SLAM**, **Orbeez-SLAM**, **Photo-SLAM**, **Co-SLAM**)
  - Frame-indexed TUM `.txt` + `rgb.txt` (**GO-SLAM**, **GlORIE-SLAM**, **Splat-SLAM**)
  - MonoGS `trj_final.json` + `rgb.txt` (**MonoGS**)
  - GS-ICP-SLAM `trajectory_estimated.npy` + `rgb.txt` (**GS-ICP-SLAM**)
- **Modality-aware alignment**: Automatically selects **Sim(3)** (`align=True, correct_scale=True`) for `mono` and **SE(3)** (`align=True, correct_scale=False`) for `rgbd` / `stereo`.

## Installation

```bash
pip install -e .
# With plotting support:
pip install -e ".[plot]"
```

## Quick Start (Python API)

### Standard TUM trajectory (e.g. Photo-SLAM, DROID-SLAM, ORB-SLAM3)

```python
from nerf_3dgs_eval import evaluate_trajectory

res = evaluate_trajectory(
    gt="/path/to/groundtruth.txt",
    est="/path/to/slam_trajectory.txt",
    algorithm="photo-slam",
    modality="rgbd",
    camera="d435i",
    compute_rpe=True,
    save_ape_zip="ape.zip",
    plot_path="ape_xy.png",
)
print(f"APE RMSE: {res.ape_rmse:.4f} m | RPE RMSE: {res.rpe_rmse:.4f} m")
```

### MonoGS (`trj_final.json`), GS-ICP-SLAM (`.npy`), or frame-indexed outputs (GO-SLAM / GlORIE-SLAM / Splat-SLAM)

Pass `rgb_timestamps_path` pointing to the sequence's `rgb.txt`:

```python
# MonoGS (RGB-D)
res = evaluate_trajectory(
    gt="/path/to/groundtruth.txt",
    est="/path/to/plot/trj_final.json",
    rgb_timestamps_path="/path/to/d435i/rgb.txt",
    algorithm="monogs",
    modality="rgbd",
    compute_rpe=True,
)

# GS-ICP-SLAM (position-only .npy -> calibration automatically skipped)
res = evaluate_trajectory(
    gt="/path/to/groundtruth.txt",
    est="/path/to/trajectory_estimated.npy",
    rgb_timestamps_path="/path/to/d435i/rgb.txt",
    algorithm="gs-icp-slam",
    modality="rgbd",
)
```

### Multi-trial aggregation (e.g. 5 runs per sequence)

```python
from nerf_3dgs_eval import evaluate_trials

summary = evaluate_trials(
    gt="/path/to/groundtruth.txt",
    est_paths=[f"/path/to/trial_{i}/trajectory_estimated.txt" for i in range(5)],
    rgb_timestamps_path="/path/to/d435i/rgb.txt",
    algorithm="glorie-slam",
    modality="rgbd",
    compute_rpe=True,
)
print(summary["ape_rmse_mean"], summary["successful_trials"], "/", summary["total_trials"])
```

## CLI Usage

```bash
# Single trajectory (MonoGS JSON)
nerf-3dgs-eval \
  --gt /path/to/groundtruth.txt \
  --est /path/to/plot/trj_final.json \
  --rgb-timestamps /path/to/d435i/rgb.txt \
  --algorithm monogs \
  --modality rgbd \
  --rpe \
  --plot ape_xy.png

# Multi-trial aggregation (DROID-SLAM mono)
nerf-3dgs-eval \
  --gt /path/to/groundtruth.txt \
  --est trial_0.txt trial_1.txt trial_2.txt trial_3.txt trial_4.txt \
  --algorithm droid_slam \
  --modality mono \
  --rpe \
  --output-json results.json
```
