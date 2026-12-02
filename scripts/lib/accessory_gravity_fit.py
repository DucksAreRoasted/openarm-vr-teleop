"""Differential identification of a removable rigid camera assembly."""

from dataclasses import dataclass
from pathlib import Path

import numpy as np

from lib.calibration_coverage import validation_mask
from lib.paired_gravity_id import regressors, PairedPoses
from lib.runtime_gravity_fit import collect_holds, hold_target
from lib.urdf_arm_gravity import load_arm_model


@dataclass(frozen=True)
class AccessoryFit:
    mass: float
    com: tuple[float, float, float]
    pairs: int
    held_out: int
    before: float
    after: float


def _holds(data, side):
    if not np.all(np.asarray(data.get("plan_size", [0])) == 18):
        raise ValueError("请选择 18 姿态附件采样")
    q = np.column_stack([data[f"q_meas{j}"] for j in range(1, 8)])
    baseline = np.column_stack([data[f"g_model{j}"] for j in range(1, 8)])
    result = {}
    for key, groups in collect_holds(data, side).items():
        if not {1, -1}.issubset(groups):
            continue
        plus, minus = groups[1], groups[-1]
        residual = 0.5 * sum(
            hold_target(data, rows) - np.median(baseline[rows], axis=0)
            for rows in (plus, minus)
        )
        result[key] = (np.median(q[plus], axis=0), np.median(q[minus], axis=0), residual)
    return result


def fit_accessory(bare: dict, mounted: dict, side: str, urdf: Path) -> AccessoryFit:
    """Both runs use the same camera-free baseline; regress the difference."""
    if side not in ("left", "right"):
        raise ValueError("请选择左臂或右臂")
    off, on = _holds(bare, side), _holds(mounted, side)
    keys = sorted(off.keys() & on.keys())
    traj = np.array([key[0] for key in keys], dtype=int)
    validation = validation_mask(traj)
    if len(keys) < 9 or set(traj // 100) != {1, 2, 3} or validation.sum() < 3:
        raise ValueError("两次采样共有的双向姿态不足，至少需 9 个，覆盖腕、肘、肩及 3 个留出姿态")
    if set(traj[~validation] // 100) != {1, 2, 3}:
        raise ValueError("拟合姿态缺少腕、肘或肩阶段")
    q_plus, q_minus, on_residual = map(np.asarray, zip(*(on[key] for key in keys)))
    target = on_residual - np.array([off[key][2] for key in keys])
    arm = load_arm_model(str(urdf), side)
    y, _ = regressors(arm, PairedPoses(traj, q_plus, q_minus, target), [])
    x = y[:, :, 24:28]
    if not np.isfinite(x).all() or not np.isfinite(target).all():
        raise ValueError("采样含无效数据")

    def solve(mask):
        theta, _, rank, singular = np.linalg.lstsq(x[mask].reshape(-1, 4), target[mask].ravel(), rcond=None)
        if rank != 4 or singular[-1] / singular[0] < 0.02:
            raise ValueError("姿态激励不足，无法区分质量和质心")
        mass = float(theta[0])
        if not 0.015 <= mass <= 1.0:
            raise ValueError(f"拟合质量 {mass:.3f} kg 超出相机辨识范围（0.015–1 kg）")
        com = tuple(float(n) for n in theta[1:] / mass)
        if np.linalg.norm(com) > 0.35:
            raise ValueError("拟合质心离第 7 连杆原点超过 0.35 m")
        return theta, mass, com

    theta, mass, com = solve(~validation)
    residual = target[validation] - x[validation] @ theta
    before = float(np.sqrt(np.mean(target[validation] ** 2)))
    after = float(np.sqrt(np.mean(residual ** 2)))
    if after > 0.07 or before - after < max(0.003, 0.20 * before):
        raise ValueError(f"留出姿态未通过，力矩 RMS {before:.3f} → {after:.3f} N·m")
    return AccessoryFit(mass, com, len(keys), int(validation.sum()), before, after)
