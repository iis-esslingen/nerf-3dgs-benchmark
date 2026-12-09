"""SLAM algorithm registry and alignment policies for the NeRF & 3DGS SLAM benchmark.

Covers all 11 SLAM methods included in ``iis-esslingen/nerf-3dgs-benchmark``:
- Baselines: ORB-SLAM3, DROID-SLAM, DPV-SLAM
- NeRF-based SLAM: Orbeez-SLAM, GO-SLAM, GlORIE-SLAM, Co-SLAM
- 3DGS-based SLAM: MonoGS, Photo-SLAM, Splat-SLAM, GS-ICP-SLAM
"""

from __future__ import annotations

from dataclasses import dataclass

MONOCULAR_MODALITIES: frozenset[str] = frozenset({"mono"})
METRIC_MODALITIES: frozenset[str] = frozenset({"rgbd", "stereo"})
ALL_MODALITIES: frozenset[str] = MONOCULAR_MODALITIES | METRIC_MODALITIES

_MODALITY_ALIASES: dict[str, str] = {
    "mono": "mono",
    "monocular": "mono",
    "rgbd": "rgbd",
    "rgb-d": "rgbd",
    "rgb_d": "rgbd",
    "stereo": "stereo",
}


@dataclass(frozen=True)
class SlamAlgorithmSpec:
    """Configuration metadata for a SLAM method in the NeRF & 3DGS benchmark."""

    name: str
    display_name: str
    category: str  # "baseline", "nerf", or "3dgs"
    aliases: tuple[str, ...]
    modalities: tuple[str, ...]
    default_format: str = "tum"  # "tum", "monogs_json", or "gs_icp_npy"
    needs_rgb_timestamps: bool = False
    has_orientation: bool = True

    def requires_scale_alignment(self, modality: str) -> bool:
        """Return True if Sim(3) scale alignment is needed for this modality."""
        return normalize_modality(modality) in MONOCULAR_MODALITIES


SLAM_ALGORITHMS: dict[str, SlamAlgorithmSpec] = {
    "orb_slam3": SlamAlgorithmSpec(
        name="orb_slam3",
        display_name="ORB-SLAM3",
        category="baseline",
        aliases=("orb-slam3", "orb_slam3", "orbslam3", "orb_slam3_ros"),
        modalities=("mono", "rgbd"),
    ),
    "droid_slam": SlamAlgorithmSpec(
        name="droid_slam",
        display_name="DROID-SLAM",
        category="baseline",
        aliases=("droid-slam", "droid_slam", "droidslam"),
        modalities=("mono", "rgbd", "stereo"),
    ),
    "dpv_slam": SlamAlgorithmSpec(
        name="dpv_slam",
        display_name="DPV-SLAM",
        category="baseline",
        aliases=("dpv-slam", "dpv_slam", "dpvslam", "dpvo"),
        modalities=("mono",),
    ),
    "orbeez_slam": SlamAlgorithmSpec(
        name="orbeez_slam",
        display_name="Orbeez-SLAM",
        category="nerf",
        aliases=("orbeez-slam", "orbeez_slam", "orbeezslam"),
        modalities=("mono", "rgbd"),
    ),
    "go_slam": SlamAlgorithmSpec(
        name="go_slam",
        display_name="GO-SLAM",
        category="nerf",
        aliases=("go-slam", "go_slam", "goslam"),
        modalities=("mono", "rgbd", "stereo"),
        needs_rgb_timestamps=True,
    ),
    "glorie_slam": SlamAlgorithmSpec(
        name="glorie_slam",
        display_name="GlORIE-SLAM",
        category="nerf",
        aliases=("glorie-slam", "glorie_slam", "glorieslam"),
        modalities=("mono", "rgbd"),
        needs_rgb_timestamps=True,
    ),
    "co_slam": SlamAlgorithmSpec(
        name="co_slam",
        display_name="Co-SLAM",
        category="nerf",
        aliases=("co-slam", "co_slam", "coslam"),
        modalities=("rgbd",),
    ),
    "monogs": SlamAlgorithmSpec(
        name="monogs",
        display_name="MonoGS",
        category="3dgs",
        aliases=("monogs", "mono-gs", "mono_gs"),
        modalities=("mono", "rgbd"),
        default_format="monogs_json",
        needs_rgb_timestamps=True,
    ),
    "photo_slam": SlamAlgorithmSpec(
        name="photo_slam",
        display_name="Photo-SLAM",
        category="3dgs",
        aliases=("photo-slam", "photo_slam", "photoslam"),
        modalities=("mono", "rgbd"),
    ),
    "splat_slam": SlamAlgorithmSpec(
        name="splat_slam",
        display_name="Splat-SLAM",
        category="3dgs",
        aliases=("splat-slam", "splat_slam", "splatslam"),
        modalities=("mono", "rgbd"),
        needs_rgb_timestamps=True,
    ),
    "gs_icp_slam": SlamAlgorithmSpec(
        name="gs_icp_slam",
        display_name="GS-ICP-SLAM",
        category="3dgs",
        aliases=("gs-icp-slam", "gs_icp_slam", "gsicpslam"),
        modalities=("rgbd",),
        default_format="gs_icp_npy",
        needs_rgb_timestamps=True,
        has_orientation=False,
    ),
}

_ALGORITHM_ALIAS_MAP: dict[str, str] = {
    alias: spec.name
    for spec in SLAM_ALGORITHMS.values()
    for alias in spec.aliases
}


def normalize_modality(modality: str) -> str:
    """Normalize a sensor modality name (e.g. 'RGB-D' -> 'rgbd')."""
    key = modality.strip().lower()
    if key not in _MODALITY_ALIASES:
        supported = ", ".join(sorted(ALL_MODALITIES))
        raise ValueError(f"Unknown modality '{modality}'. Supported modalities: {supported}")
    return _MODALITY_ALIASES[key]


def get_algorithm(name: str) -> SlamAlgorithmSpec:
    """Look up a NeRF & 3DGS SLAM algorithm specification by name or alias."""
    key = name.strip().lower()
    if key not in _ALGORITHM_ALIAS_MAP:
        supported = ", ".join(spec.display_name for spec in SLAM_ALGORITHMS.values())
        raise ValueError(f"Unknown SLAM algorithm '{name}'. Supported algorithms: {supported}")
    return SLAM_ALGORITHMS[_ALGORITHM_ALIAS_MAP[key]]


def requires_scale_alignment(modality: str) -> bool:
    """Return True for monocular visual-only modalities (Sim(3)), False for metric (SE(3))."""
    return normalize_modality(modality) in MONOCULAR_MODALITIES
