#!/usr/bin/python3
"""Joint friction identification from constant-speed forward/backward sweeps.

The sweep (openarm_gravity_calib --friction) hard-tracks one joint at a time at
0.05 / 0.15 / 0.30 rad/s in both directions with gravity-only feedforward. At the
same position, gravity and model error are the same in both directions, so

    (tau(+v) - tau(-v)) / 2 ≈ Fc + Fv*|v|

New arm scans validate the Coulomb plateau and viscous slope on held-out
round trips, cross-checking requested torque against drive feedback. The saved coefficients are derated, with a gentle zero crossing (k=8).

Usage:
  ./scripts/identify_friction.py --collect --dry-run       # move arms, preview
  ./scripts/identify_friction.py recordings/gravity/friction_X.csv --write config/gravity_comp.yaml
"""

from __future__ import annotations

import argparse
import csv
import os
import re
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))

from lib.gravity_yaml_io import load_params, write_params  # noqa: E402

DEFAULT_YAML = ROOT / "config" / "gravity_comp.yaml"
DEFAULT_LOG_DIR = ROOT / "recordings" / "gravity"
RUN_CALIB = ROOT / "scripts" / "run_gravity_calib.sh"

DERATE = 0.85
# Gentle zero-crossing. k=20 applies most of Fc on encoder noise and chatters.
WRITE_K = 8.0
FC_CAP = [1.2, 1.2, 0.8, 0.8, 0.35, 0.35, 0.35]
FV_CAP = [0.08, 0.08, 0.05, 0.05, 0.03, 0.03, 0.03]
BIN_WIDTH = 0.02
MIN_BIN_SAMPLES = 3
MIN_BINS = 8
SIDES = ("left", "right")
GRIPPER_JOINT = 8
# DM4310. The measured plateau is several tenths of a Nm, above the old 0.08 default.
GRIPPER_FC_CAP = 1.0
GRIPPER_FV_CAP = 0.08
# Runtime crossover. The sweep is fit as a plateau, independent of this value.
# k=25 applies the full Coulomb torque on encoder noise and the gripper chatters.
GRIPPER_K = 8.0


def latest_friction_log(log_dir: Path = DEFAULT_LOG_DIR) -> Path | None:
    logs = sorted(log_dir.glob("friction_*.csv"), reverse=True)
    return logs[0] if logs else None


def load_log(path: Path) -> dict[str, np.ndarray]:
    with path.open(newline="") as handle:
        rows = list(csv.DictReader(handle))
    if not rows:
        raise ValueError(f"{path.name} 没有采样")
    required = {"side", "joint", "speed", "dir", "q", "dq", "tau_g", "tau_cmd"}
    if not required.issubset(rows[0]):
        raise ValueError(f"{path.name} 不是摩擦扫描日志")
    data = {"side": np.array([row["side"] for row in rows])}
    for key in ("t", "joint", "speed", "dir", "q", "dq", "tau_g", "tau_cmd", "mtau", "cycle"):
        if key in rows[0]:
            data[key] = np.array([float(row[key]) for row in rows])
    return data


def sweep_velocity(t, q, dq, direction, speed):
    """Average encoder displacement over ~0.2 s inside each contiguous pass."""
    if t is None or not np.all(np.diff(t) > 0):
        return dq  # Legacy logs without usable timing.
    velocity = np.full(q.shape, np.nan)
    boundaries = np.flatnonzero(
        (np.diff(t) > 0.08) | (np.diff(direction) != 0) | (np.diff(speed) != 0)
    ) + 1
    for indices in np.split(np.arange(len(t)), boundaries):
        time = t[indices]
        old = np.searchsorted(time, time - 0.10)
        new = np.searchsorted(time, time + 0.10).clip(max=len(time) - 1)
        dt = time[new] - time[old]
        valid = dt >= 0.16
        velocity[indices[valid]] = (q[indices[new[valid]]] - q[indices[old[valid]]]) / dt[valid]
    return velocity


def speed_points(q, dq, direction, tau, tau_g, speed, t=None):
    """Pair forward and reverse motion at the same positions and scan speeds."""
    dq = sweep_velocity(t, q, dq, direction, speed)
    ratio = dq * direction / np.maximum(speed, 1e-6)
    valid = (np.isfinite(q) & np.isfinite(tau) & np.isfinite(tau_g)
             & (speed > 0) & (ratio >= 0.5) & (ratio <= 1.5))
    points = []
    speed_groups = np.round(speed, 5)
    for nominal in np.unique(speed_groups[valid]):
        at = valid & (speed_groups == nominal)
        position = np.floor(q[at] / BIN_WIDTH).astype(int)
        # Remove modeled torque per sample before pairing to reduce bin-centre bias.
        effort = (tau - tau_g)[at]
        signs = direction[at]
        velocity = np.abs(dq[at])
        pairs = []
        for index in np.unique(position):
            forward = (position == index) & (signs > 0)
            backward = (position == index) & (signs < 0)
            if forward.sum() < MIN_BIN_SAMPLES or backward.sum() < MIN_BIN_SAMPLES:
                continue
            fwd, rev = np.median(effort[forward]), np.median(effort[backward])
            vf, vr = np.median(velocity[forward]), np.median(velocity[backward])
            if abs(vf - vr) > 0.25 * nominal:
                continue
            pairs.append((0.5 * (vf + vr), 0.5 * (fwd - rev), 0.5 * (fwd + rev)))
        if len(pairs) < MIN_BINS:
            continue
        pairs = np.asarray(pairs)
        q25, q75 = np.percentile(pairs[:, 1], [25, 75])
        points.append(dict(
            nominal=float(nominal), pairs=pairs[:, :2],
            train=np.median(pairs[::2, :2], axis=0),
            validation=pairs[1::2, :2],
            y=float(np.median(pairs[:, 1])),
            spread=float(q75 - q25),
            residual=float(np.median(pairs[:, 2])),
            bins=len(pairs),
        ))
    return points


def fit_model(train, validation, fc_cap, fv_cap, *, smooth, fixed_fv=None):
    def design(v):
        coulomb = np.tanh(WRITE_K * v) if smooth else np.ones_like(v)
        return np.column_stack([coulomb, v])

    x = design(train[:, 0])
    y = train[:, 1]

    def rms(error):
        return float(np.sqrt(np.mean(error ** 2)))

    caps = np.array([fc_cap, fv_cap]) / DERATE
    if fixed_fv is None:
        # A two-variable box-constrained optimum is either inside or on an edge.
        unconstrained = np.linalg.lstsq(x, y, rcond=None)[0]
        candidates = []
        if np.all((unconstrained >= 0) & (unconstrained <= caps)):
            candidates.append(unconstrained)
        for fixed in (0, 1):
            free = 1 - fixed
            column = x[:, free]
            for value in (0.0, caps[fixed]):
                candidate = np.zeros(2)
                candidate[fixed] = value
                candidate[free] = np.clip(column @ (y - value * x[:, fixed]) / (column @ column),
                                          0.0, caps[free])
                candidates.append(candidate)
        coef = min(candidates, key=lambda c: rms(y - x @ c))
    else:
        column = x[:, 0]
        remaining = y - fixed_fv * x[:, 1]
        raw_fc = column @ remaining / (column @ column)
        unconstrained = np.array([raw_fc, fixed_fv])
        coef = np.array([np.clip(raw_fc, 0.0, caps[0]), fixed_fv])
    # Give every speed equal weight even when the slower pass has more bins.
    errors = [np.mean((rows[:, 1] - design(rows[:, 0]) @ coef) ** 2) for rows in validation]
    return coef, rms(y - x @ coef), float(np.sqrt(np.mean(errors))), unconstrained


def fit_round_trips(data, mask, row, fc_cap, fv_cap):
    """Three independent repetitions, each containing all cruise speeds in both directions."""
    cycles = data["cycle"][mask]
    if set(cycles) != {1, 2, 3}:
        row["reason"] = "三轮独立往返未采全"
        return row
    timestamps = data.get("t")
    if (timestamps is None or not np.all(np.isfinite(timestamps[mask]))
            or not np.all(np.diff(timestamps[mask]) > 0)):
        row["reason"] = "采样时间不连续，无法用编码器位移验证恒速"
        return row
    channels = {}
    for channel in ("tau_cmd", "mtau"):
        if channel not in data:
            continue
        repetitions = []
        for cycle in (1, 2, 3):
            take = mask & (data["cycle"] == cycle)
            points = speed_points(data["q"][take], data["dq"][take], data["dir"][take],
                                  data[channel][take], data["tau_g"][take], data["speed"][take],
                                  timestamps[take])
            repetitions.append({p["nominal"]: p for p in points})
        channels[channel] = repetitions

    command = channels["tau_cmd"]
    speeds = sorted(set.intersection(*(set(rep) for rep in command)))
    if len(speeds) < 2:
        row["reason"] = "跨轮有效恒速配对不足两档"
        return row

    def matrices(reps):
        return np.array([[[np.median(rep[v]["pairs"][:, 0]), rep[v]["y"]]
                          for v in speeds] for rep in reps])

    cmd = matrices(command)
    pts = [rep[v] for rep in command for v in speeds]
    mean_y = np.mean(cmd[:, :, 1])
    if np.any(cmd[:, :, 1] <= 0) or max(p["spread"] for p in pts) > max(.10, .6 * mean_y):
        row["reason"] = "往返力矩符号或位置分箱一致性不足"
        return row
    span = np.min(np.ptp(cmd[:, :, 0], axis=1))
    if span < .06:
        row["reason"] = "跨轮实测速差不足"
        return row

    def coefficients(samples):
        x, y = samples.reshape(-1, 2).T
        return np.linalg.lstsq(np.column_stack((np.ones_like(x), x)), y, rcond=None)[0]

    def validation_error(rep, intercept, slope):
        errors = []
        for speed in speeds:
            v, y = rep[speed]["pairs"].T
            errors.append(np.mean((y - intercept - slope*v)**2))
        return np.sqrt(np.mean(errors))

    fc, fv = coefficients(cmd)
    slopes = np.array([coefficients(rep)[1] for rep in cmd])
    noise = np.max(np.std(cmd[:, :, 1], axis=0, ddof=1))
    cmd_slopes_ok = (len(speeds) >= 3 and 0 < DERATE*fv <= fv_cap
                     and np.all(slopes > 0) and np.ptp(slopes) <= fv
                     and fv*span > 2*noise)
    feedback = channels.get("mtau", [])
    feedback_ok = len(feedback) == 3 and all(set(speeds).issubset(rep) for rep in feedback)
    if feedback_ok:
        fb = matrices(feedback)
        delta = np.max(np.abs(fb[:, :, 1] - cmd[:, :, 1]))
        row["feedback_delta"] = delta
        if delta > max(.05, .25*mean_y):
            row["reason"] = f"指令与反馈摩擦力矩差 {delta:.3f} Nm 过大"
            return row
        fb_slopes = np.array([coefficients(rep)[1] for rep in fb])
        feedback_ok = np.all(fb_slopes > 0) and np.max(np.abs(fb_slopes-slopes)) <= .5*abs(fv)

    full_errors, constant_errors, retained_errors = [], [], []
    prior = row["fv_old"] / DERATE
    for i, held in enumerate(command):
        train = np.delete(cmd, i, axis=0).reshape(-1, 2)
        c, b = coefficients(train)
        full_errors.append(validation_error(held, c, b))
        constant_errors.append(validation_error(held, np.mean(train[:, 1]), 0.))
        retained_fc = np.mean(train[:, 1] - prior*train[:, 0])
        retained_errors.append(validation_error(held, retained_fc, prior))
    improved = np.all(np.array(full_errors) < .95*np.array(constant_errors))
    use_fv = cmd_slopes_ok and feedback_ok and improved
    if not use_fv:
        fc = np.mean(cmd[:, :, 1] - prior*cmd[:, :, 0])
    rms = max(full_errors if use_fv else retained_errors)
    if not 0 < DERATE*fc <= fc_cap or rms > max(.035, .15*mean_y):
        row["reason"] = f"Fc 越界或整轮验证误差过大（最差 RMS {rms:.4f} Nm）"
        return row
    if not cmd_slopes_ok:
        reason = "速度档、跨轮斜率或力矩信噪比不足，或斜率越界"
    elif not feedback_ok:
        reason = "反馈数据不足或两路斜率不一致"
    else:
        reason = "双参数模型未在每个留出轮都降低至少 5% 的 RMS"
    row.update(accepted=True, fc_new=DERATE*fc, fv_new=DERATE*fv if use_fv else row["fv_old"],
               cycle_report=True, speed_count=len(speeds), fv_reason="" if use_fv else reason,
               rms=rms, constant_rms=max(constant_errors), full_rms=max(full_errors),
               slope=fv, repeat_noise=noise)
    return row


def _fit_channel(data, params, side, joint, fc_cap, fv_cap, fc_key, fv_key, *, plateau=False):
    fc = float(params[fc_key]) if not isinstance(params[fc_key], list) else float(params[fc_key][joint - 1])
    fv = float(params[fv_key]) if not isinstance(params[fv_key], list) else float(params[fv_key][joint - 1])
    row = dict(side=side, joint=joint, accepted=False, fc_old=fc, fv_old=fv, fc_new=fc, fv_new=fv, reason="")
    mask = (data["side"] == side) & (data["joint"] == joint)
    if not np.any(mask):
        row["reason"] = "没有扫描数据"
        return row
    if not plateau and "cycle" in data:
        return fit_round_trips(data, mask, row, fc_cap, fv_cap)
    time = data.get("t")
    points = speed_points(data["q"][mask], data["dq"][mask], data["dir"][mask],
                          data["tau_cmd"][mask], data["tau_g"][mask], data["speed"][mask],
                          None if time is None else time[mask])
    row["points"] = points
    if len(points) < 2:
        row["reason"] = "有效恒速的正反向配对不足（至少需要两档）"
        return row
    train = np.array([p["train"] for p in points])
    validation = [p["validation"] for p in points]
    if np.ptp(train[:, 0]) < 0.06:
        row["reason"] = "实测速度跨度不足，无法区分库仑和黏性摩擦"
        return row
    mean_y = float(np.mean([abs(p["y"]) for p in points]))
    worst_spread = max(p["spread"] for p in points)
    if worst_spread > max(0.10, 0.6 * mean_y):
        row["reason"] = f"同速度不同位置差异 {worst_spread:.3f} Nm 过大，检查跟踪与机械阻力"
        return row
    if any(np.median(rows[:, 1]) <= 0 for rows in validation):
        row["reason"] = "留出位置未能测到一致的正摩擦力矩"
        return row

    model = "库仑平台"
    coef, train_rms, rms, raw = fit_model(train, validation, fc_cap, fv_cap, smooth=False)
    if not plateau and len(points) >= 3:
        smooth_coef, smooth_train_rms, smooth_rms, smooth_raw = fit_model(
            train, validation, fc_cap, fv_cap, smooth=True)
        if train_rms - smooth_train_rms > 0.01:
            model, coef, rms, raw = "平滑模型", smooth_coef, smooth_rms, smooth_raw
    row.update(rms=rms, spread=worst_spread,
               model=model, bins=sum(p["bins"] for p in points),
               residual=float(np.median([p["residual"] for p in points])))
    if not plateau or DERATE * raw[1] > fv_cap:
        # The measured slope cannot support a usable Fv. Revalidate a fit
        # with the previous Fv instead of saving a coefficient at its limit.
        previous_fv = fv / DERATE
        coef, _, rms, raw = fit_model(
            train, validation, fc_cap, fv_cap,
            smooth=model == "平滑模型", fixed_fv=previous_fv,
        )
        row.update(rms=rms, fv_preserved=True)
    if rms > max(0.035, 0.15 * mean_y):
        row["reason"] = f"留出位置误差 {rms:.3f} Nm 过大"
    elif DERATE * raw[0] > fc_cap:
        row["reason"] = f"库仑摩擦估计 {DERATE * raw[0]:.3f} Nm 超过上限 {fc_cap:.2f}"
    else:
        row.update(accepted=True, fc_new=DERATE * float(coef[0]), fv_new=fv if row.get("fv_preserved") else DERATE * float(coef[1]))
    return row

def fit_gripper(data: dict[str, np.ndarray], params: dict) -> tuple[dict, list[dict]]:
    """Use the conservative shared value once each installed gripper passes."""
    reports = [_fit_channel(data, params, side, GRIPPER_JOINT, GRIPPER_FC_CAP, GRIPPER_FV_CAP,
                            "gripper_friction_fc", "gripper_friction_fv", plateau=True)
               for side in SIDES]
    installed = []
    for row in reports:
        if params.get(f"{row['side']}_gripper_present", True):
            installed.append(row)
        else:
            row.update(accepted=False, reason="配置未安装该侧夹爪")
    accepted = [row for row in installed if row["accepted"]]
    updates: dict = {}
    if accepted and len(accepted) != len(installed):
        for row in accepted:
            row.update(accepted=False, fc_new=row["fc_old"], fv_new=row["fv_old"],
                       reason="两侧共用夹爪配置，另一侧未通过验证")
    elif accepted:
        updates = {
            "gripper_friction_fc": min(row["fc_new"] for row in accepted),
            "gripper_friction_fv": min(row["fv_new"] for row in accepted),
            "gripper_friction_k": GRIPPER_K,
        }
        for row in reports:
            row["written_fc"] = updates["gripper_friction_fc"]
            row["written_fv"] = updates["gripper_friction_fv"]
    return updates, reports


def identify(data: dict[str, np.ndarray], params: dict) -> tuple[dict, list[dict]]:
    joints = {int(value) for value in data["joint"]}
    updates: dict = {}
    reports: list[dict] = []
    if GRIPPER_JOINT in joints:
        grip_updates, grip_reports = fit_gripper(data, params)
        updates.update(grip_updates)
        reports.extend(grip_reports)
    if not (joints & set(range(1, 8))):
        return updates, reports
    for side in SIDES:
        fc = [float(x) for x in params[f"{side}_friction_fc"]]
        fv = [float(x) for x in params[f"{side}_friction_fv"]]
        new_fc, new_fv = fc[:], fv[:]
        new_fk = [float(x) for x in params[f"{side}_friction_k"]]
        for joint in range(7):
            row = _fit_channel(data, params, side, joint + 1, FC_CAP[joint], FV_CAP[joint],
                               f"{side}_friction_fc", f"{side}_friction_fv")
            if row["accepted"]:
                new_fc[joint] = row["fc_new"]
                new_fv[joint] = row["fv_new"]
                new_fk[joint] = WRITE_K
            reports.append(row)
        updates[f"{side}_friction_fc"] = new_fc
        updates[f"{side}_friction_fv"] = new_fv
        updates[f"{side}_friction_k"] = new_fk
    return updates, reports


def format_report(reports: list[dict]) -> str:
    lines = [f"摩擦辨识：写入值 = 拟合 × {DERATE}；通过的关节换向陡度写成 {WRITE_K:.0f}；拟合按系数上限约束，并验证留出数据"]
    for row in reports:
        name = "夹爪" if row["joint"] == GRIPPER_JOINT else f"J{row['joint']}"
        head = f"[{row['side']}] {name}: "
        if row.get("cycle_report"):
            fv = (f"Fv 保留 {row['fv_old']:.4f}（{row['fv_reason']}）" if row["fv_reason"] else
                  f"Fv {row['fv_old']:.4f} → {row['fv_new']:.4f}")
            delta = row.get("feedback_delta")
            feedback = "反馈配对不足" if delta is None else f"两路最大力矩差 {delta:.4f} Nm"
            lines.append(head + f"Fc {row['fc_old']:.3f} → {row['fc_new']:.3f}　{fv}；"
                         f"{row['speed_count']} 档 × 3 轮，最差留轮 RMS 单项/双项 "
                         f"{row['constant_rms']:.4f}/{row['full_rms']:.4f} Nm，{feedback}")
        elif row["accepted"]:
            lines.append(
                head + f"Fc {row['fc_old']:.3f} → {row['fc_new']:.3f}  "
                f"Fv {row['fv_old']:.4f} → {row['fv_new']:.4f}  "
                f"({row['model']}，{len(row['points'])} 档/{row['bins']} 对位置，留出 RMS {row['rms']:.3f} Nm，"
                f"正反平均偏离重力 {row['residual']:+.3f} Nm)"
                + ("；旧日志无独立往返，保留 Fv" if row["joint"] != GRIPPER_JOINT else
                   "；黏性斜率超限，保留 Fv" if row.get("fv_preserved") else ""))
        else:
            lines.append(head + f"保留 Fc {row['fc_old']:.3f} Fv {row['fv_old']:.4f}  [warn] {row['reason']}")
    written = next((row for row in reports if "written_fc" in row), None)
    if written is not None:
        lines.append(
            f"夹爪写入 Fc {written['written_fc']:.3f} Fv {written['written_fv']:.4f}"
            f"（通过的侧里取较小值），换向陡度 {GRIPPER_K:.0f}")
    return "\n".join(lines)


def write_atomic(target: Path, updates: dict) -> None:
    base = load_params(target)
    handle, temp = tempfile.mkstemp(prefix=".gravity_comp_", suffix=".yaml", dir=target.parent)
    os.close(handle)
    try:
        write_params(Path(temp), updates, base=base)
        os.replace(temp, target)
    finally:
        if os.path.exists(temp):
            os.unlink(temp)


def collect(*, gripper: bool = False, j5_only: bool = False, yaml_path: Path = DEFAULT_YAML) -> Path:
    flag = "--friction-gripper" if gripper else "--friction-j5" if j5_only else "--friction"
    print(f"+ bash scripts/run_gravity_calib.sh {flag}", flush=True)
    env = os.environ.copy()
    env.setdefault("OPENARM_ROOT", str(ROOT))
    env["OPENARM_GRAVITY_YAML"] = str(yaml_path)
    log_path = None
    with subprocess.Popen(["bash", str(RUN_CALIB), flag], cwd=ROOT, env=env,
                          stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                          bufsize=1) as process:
        assert process.stdout is not None
        for line in process.stdout:
            sys.stdout.write(line)
            sys.stdout.flush()
            match = re.search(r"FRICTION_LOG_PATH=(\S+)", line)
            if match:
                log_path = Path(match.group(1))
        code = process.wait()
    if code != 0:
        raise RuntimeError(f"摩擦扫描未完成（退出码 {code}），不写入")
    if log_path is None or not log_path.is_file():
        raise RuntimeError("摩擦扫描没有生成日志")
    return log_path


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("log", nargs="?", type=Path, help="friction_*.csv（缺省用最新）")
    parser.add_argument("--collect", action="store_true", help="先驱动扫描采数")
    scope = parser.add_mutually_exclusive_group()
    scope.add_argument("--j5-only", action="store_true", help="仅对两侧 J5 采集三轮往返")
    scope.add_argument("--gripper", action="store_true", help="采夹爪摩擦，不扫手臂关节")
    parser.add_argument("--write", type=Path, default=Path(os.environ.get("OPENARM_GRAVITY_YAML", DEFAULT_YAML)))
    parser.add_argument("--dry-run", action="store_true", help="只预览，不写入")
    args = parser.parse_args(argv)
    try:
        target = args.write.resolve()
        if not target.is_file():
            raise ValueError(f"找不到重力配置 {target}")
        log_path = collect(gripper=args.gripper, j5_only=args.j5_only, yaml_path=target) if args.collect else (args.log or latest_friction_log())
        if log_path is None:
            raise ValueError("没有摩擦扫描日志，请先运行摩擦辨识采数")
        updates, reports = identify(load_log(log_path), load_params(target))
    except (OSError, ValueError, RuntimeError) as error:
        print(f"[error] {error}", file=sys.stderr)
        return 1
    print(f"FRICTION_LOG_PATH={log_path}")
    print(format_report(reports))
    accepted = sum(row["accepted"] for row in reports)
    if accepted == 0:
        print("[warn] 没有关节通过检查，配置未改动")
        return 0
    if args.dry_run:
        print(f"预览完成：{accepted} 项可更新，未写入")
        return 0
    write_atomic(target, updates)
    print(f"已写入 {target}：{accepted} 项摩擦更新，下次启动生效")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
