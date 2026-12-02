"""Capture provenance and configuration I/O for wrist accessories."""

from dataclasses import dataclass, field
import json
from pathlib import Path
import os
import shutil
import tempfile

from .gravity_knobs import load_params, write_params


@dataclass(frozen=True)
class AccessorySetup:
    config: Path
    original: bytes = field(compare=False)
    urdf: Path
    urdf_bytes: bytes
    can: str
    bitrate: str
    dbitrate: str
    model_key: str

    @classmethod
    def read(cls, config: Path, urdf: Path, side: str, can: str, bitrate: str, dbitrate: str):
        original = config.read_bytes()
        params = load_params(config)
        other = "right" if side == "left" else "left"
        baseline = {k: v for k, v in params.items()
                    if "wrist_camera" not in k and k != "distal_cam_gain" and not k.startswith(other + "_")}
        if original != config.read_bytes():
            raise ValueError("读取时重力配置已变化，请重试")
        return cls(config, original, urdf, urdf.read_bytes(), can, bitrate, dbitrate,
                   json.dumps(baseline, sort_keys=True))


    def check_current(self) -> None:
        if self.config.read_bytes() != self.original or self.urdf.read_bytes() != self.urdf_bytes:
            raise ValueError("重力配置或 URDF 已变化，请重新采集装、拆两组数据")


def save_accessory_settings(path: Path, previous: bytes, updates: dict) -> None:
    with tempfile.TemporaryDirectory(prefix=".gravity_accessory_", dir=path.parent) as folder:
        staged = Path(folder) / path.name
        staged.write_bytes(previous)
        write_params(staged, updates)
        shutil.copymode(path, staged)
        if path.read_bytes() != previous:
            raise ValueError("重力配置已被修改，请重新预览")
        os.replace(staged, path)


def stage_accessory_config(path: Path, setup: AccessorySetup, side: str) -> None:
    path.write_bytes(setup.original)
    write_params(path, {f"{side}_wrist_camera_present": False})


def prepare_accessory_refinement(setup: AccessorySetup, bare_log: Path, mounted_log: Path, side: str):
    """Fit both stages offline and return one candidate for review."""
    import numpy as np
    from lib.accessory_gravity_fit import fit_accessory
    from lib.runtime_gravity_fit import fit_runtime, runtime_gravity
    from tune_gravity_comp import load_csv

    bare = load_csv(bare_log)
    mounted = load_csv(mounted_log)
    with tempfile.TemporaryDirectory(prefix="openarm-accessory-fit-") as folder:
        staged = Path(folder) / "gravity.yaml"
        stage_accessory_config(staged, setup, side)
        columns = ["_side", *(f"q_meas{j}" for j in range(1, 8))]
        samples = {key: np.concatenate((bare[key], mounted[key])) for key in columns}
        baseline = runtime_gravity(samples, setup.urdf, staged)
        bare_count = len(bare["_side"])
        bare_logged = np.column_stack([bare[f"g_model{j}"] for j in range(1, 8)])
        if not np.allclose(baseline[:bare_count], bare_logged, rtol=2e-4, atol=0.002):
            raise ValueError("无相机日志与采集模型不一致，请重新采集")

        camera = fit_accessory(bare, mounted, side, setup.urdf)
        updates = {
            f"{side}_wrist_camera_kg": camera.mass,
            f"wrist_camera_offset_{side}": list(camera.com),
            f"{side}_wrist_camera_present": True,
        }
        write_params(staged, updates)
        gravity = runtime_gravity(mounted, setup.urdf, staged)
        tuning, report = fit_runtime(
            mounted, gravity, load_params(staged), sides=(side,),
            collection_gravity=baseline[bare_count:],
        )
        if any(row["accepted"] for row in report):
            updates.update(tuning)
    return camera, updates, report
