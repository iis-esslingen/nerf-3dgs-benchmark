"""Unit tests for nerf_3dgs_eval."""

from __future__ import annotations

import importlib.util
import json
import sys
import tempfile
import unittest
from pathlib import Path

HAS_NUMPY = importlib.util.find_spec("numpy") is not None
HAS_SCIPY = importlib.util.find_spec("scipy") is not None
HAS_EVO = importlib.util.find_spec("evo") is not None


def _load_algorithms_module():
    if HAS_NUMPY and HAS_SCIPY:
        import nerf_3dgs_eval.algorithms as mod
        return mod
    spec = importlib.util.spec_from_file_location(
        "nerf_3dgs_eval_algorithms",
        Path(__file__).resolve().parents[1] / "nerf_3dgs_eval" / "algorithms.py",
    )
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    assert spec.loader is not None
    spec.loader.exec_module(mod)
    return mod


_alg = _load_algorithms_module()
SLAM_ALGORITHMS = _alg.SLAM_ALGORITHMS
get_algorithm = _alg.get_algorithm
requires_scale_alignment = _alg.requires_scale_alignment


class TestAlgorithms(unittest.TestCase):
    def test_all_eleven_algorithms_registered(self):
        expected = {
            "orb_slam3",
            "droid_slam",
            "dpv_slam",
            "orbeez_slam",
            "go_slam",
            "glorie_slam",
            "co_slam",
            "monogs",
            "photo_slam",
            "splat_slam",
            "gs_icp_slam",
        }
        self.assertEqual(set(SLAM_ALGORITHMS.keys()), expected)

    def test_aliases_resolve(self):
        self.assertEqual(get_algorithm("ORB-SLAM3").name, "orb_slam3")
        self.assertEqual(get_algorithm("DROID-SLAM").name, "droid_slam")
        self.assertEqual(get_algorithm("DPV-SLAM").name, "dpv_slam")
        self.assertEqual(get_algorithm("Orbeez-SLAM").name, "orbeez_slam")
        self.assertEqual(get_algorithm("GO-SLAM").name, "go_slam")
        self.assertEqual(get_algorithm("GlORIE-SLAM").name, "glorie_slam")
        self.assertEqual(get_algorithm("Co-SLAM").name, "co_slam")
        self.assertEqual(get_algorithm("MonoGS").name, "monogs")
        self.assertEqual(get_algorithm("Photo-SLAM").name, "photo_slam")
        self.assertEqual(get_algorithm("Splat-SLAM").name, "splat_slam")
        self.assertEqual(get_algorithm("GS-ICP-SLAM").name, "gs_icp_slam")

    def test_scale_alignment_policy(self):
        self.assertTrue(requires_scale_alignment("mono"))
        self.assertFalse(requires_scale_alignment("rgbd"))
        self.assertFalse(requires_scale_alignment("RGB-D"))
        self.assertFalse(requires_scale_alignment("stereo"))

    def test_gs_icp_slam_is_position_only(self):
        self.assertFalse(get_algorithm("gs-icp-slam").has_orientation)
        self.assertTrue(get_algorithm("monogs").has_orientation)


@unittest.skipUnless(HAS_NUMPY and HAS_SCIPY and HAS_EVO, "requires numpy, scipy, and evo")
class TestEvaluatorEndToEnd(unittest.TestCase):
    def test_tum_monogs_and_gs_icp_formats(self):
        import numpy as np
        from scipy.spatial.transform import Rotation

        from nerf_3dgs_eval import (
            CALIB_D435I,
            evaluate_trajectory,
            evaluate_trials,
            transform_poses,
        )

        ts = np.linspace(1000.0, 1010.0, 51)
        cam_pos = np.column_stack([np.linspace(0, 5, len(ts)), np.sin(ts - 1000.0), np.zeros_like(ts)])
        cam_quat = np.tile([0.0, 0.0, 0.0, 1.0], (len(ts), 1))

        prism_pos, _ = transform_poses(cam_pos, cam_quat, CALIB_D435I, yaw_offset_deg=90.0)
        rot_world = Rotation.from_euler("z", 25.0, degrees=True)
        gt_pos = rot_world.apply(prism_pos) + np.array([3.0, -2.0, 1.0])

        with tempfile.TemporaryDirectory() as tmpdir:
            tmp = Path(tmpdir)
            gt_file = tmp / "groundtruth.txt"
            rgb_file = tmp / "rgb.txt"
            np.savetxt(gt_file, np.column_stack([ts, gt_pos]))
            with rgb_file.open("w", encoding="utf-8") as f:
                for i, t in enumerate(ts):
                    f.write(f"{t:.6f} rgb/{i:06d}.png\n")

            # 1. Frame-indexed TUM (GO-SLAM / GlORIE-SLAM / Splat-SLAM)
            frame_tum = tmp / "trajectory_estimated.txt"
            np.savetxt(frame_tum, np.column_stack([np.arange(len(ts)), cam_pos, cam_quat]))
            res_frame = evaluate_trajectory(
                gt=gt_file,
                est=frame_tum,
                rgb_timestamps_path=rgb_file,
                algorithm="glorie-slam",
                modality="rgbd",
                compute_rpe=True,
            )
            self.assertEqual(res_frame.alignment, "se3")
            self.assertLess(res_frame.ape_rmse, 1e-6)

            # 2. MonoGS trj_final.json
            monogs_json = tmp / "trj_final.json"
            poses_4x4 = []
            for p in cam_pos:
                m = np.eye(4)
                m[:3, 3] = p
                poses_4x4.append(m.tolist())
            monogs_json.write_text(
                json.dumps({"trj_id": list(range(len(ts))), "trj_est": poses_4x4}),
                encoding="utf-8",
            )
            res_monogs = evaluate_trajectory(
                gt=gt_file,
                est=monogs_json,
                rgb_timestamps_path=rgb_file,
                algorithm="monogs",
                modality="rgbd",
            )
            self.assertLess(res_monogs.ape_rmse, 1e-6)

            # 3. GS-ICP-SLAM trajectory_estimated.npy (shape 3 x N)
            gs_npy = tmp / "trajectory_estimated.npy"
            np.save(gs_npy, cam_pos.T)
            res_gs = evaluate_trajectory(
                gt=gt_file,
                est=gs_npy,
                rgb_timestamps_path=rgb_file,
                algorithm="gs-icp-slam",
                modality="rgbd",
            )
            self.assertFalse(res_gs.calibration_applied)
            self.assertEqual(res_gs.num_matched_poses, len(ts))

            # 4. Multi-trial aggregation
            summary = evaluate_trials(
                gt=gt_file,
                est_paths=[monogs_json, tmp / "missing.json"],
                rgb_timestamps_path=rgb_file,
                algorithm="monogs",
                modality="rgbd",
            )
            self.assertEqual(summary["total_trials"], 2)
            self.assertEqual(summary["successful_trials"], 1)


if __name__ == "__main__":
    unittest.main()
