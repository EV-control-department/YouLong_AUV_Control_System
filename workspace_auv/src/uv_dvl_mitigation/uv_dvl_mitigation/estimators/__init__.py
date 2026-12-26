"""Estimator registry for controlled ablation runs."""

from __future__ import annotations

from uv_dvl_mitigation.estimators.base import CameraIntrinsics, Estimate, EstimatorBase, Observation
from uv_dvl_mitigation.estimators.pool_floor_map import PoolFloorMap
from uv_dvl_mitigation.estimators.s0_baseline import S0Baseline
from uv_dvl_mitigation.estimators.s1_gating_only import S1GatingOnly
from uv_dvl_mitigation.estimators.s2_optical_flow import S2OpticalFlow
from uv_dvl_mitigation.estimators.s3_stereo_vio import S3StereoVio
from uv_dvl_mitigation.estimators.s4_hybrid_fusion import S4HybridFusion
from uv_dvl_mitigation.estimators.s5_light_guard import S5LightGuard


def build_estimators() -> list[EstimatorBase]:
    """Return fresh instances of all 6 controlled-experiment estimators."""
    return [
        S0Baseline(),
        S1GatingOnly(),
        S2OpticalFlow(method="lk"),
        S3StereoVio(),
        S4HybridFusion(),
        S5LightGuard(),
    ]


__all__ = [
    "CameraIntrinsics",
    "Estimate",
    "EstimatorBase",
    "Observation",
    "PoolFloorMap",
    "S0Baseline",
    "S1GatingOnly",
    "S2OpticalFlow",
    "S3StereoVio",
    "S4HybridFusion",
    "S5LightGuard",
    "build_estimators",
]
