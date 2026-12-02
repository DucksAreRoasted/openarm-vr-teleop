"""Compare measured arm stops. Input YAML is keyed by J1..J7, each with
right: [lower, upper] and left: [lower, upper] in encoder degrees.
The right arm must use its accepted zero throughout both measurements.
"""

import argparse
import math
from pathlib import Path

import yaml


REFERENCE = Path(__file__).resolve().parents[1] / "config/joint_zero_reference.yaml"


LEFT_J4_POSITIVE_STOP_DEG = 141.8625


def read_pair(values):
    if not isinstance(values, list) or len(values) != 2:
        raise ValueError("需要两个实测挡点")
    if not all(type(v) in (int, float) and math.isfinite(v) for v in values):
        raise ValueError("挡点必须是有限角度")
    if values[0] >= values[1]:
        raise ValueError("请按下限、上限顺序填写")
    return values


def mirrored_stops(right, sign):
    return sorted(angle * sign for angle in read_pair(right))


def left_positive_stops(joints):
    result = []
    for axis in range(1, 8):
        row = joints[f"J{axis}"]
        sign = 1 if axis == 4 else -1
        if row["mirror_sign"] != sign:
            raise ValueError(f"J{axis} 镜像关系错误")
        target = mirrored_stops(row["stops_deg"], sign)[1]
        if not 0 < target < 360:
            raise ValueError(f"J{axis} 缺少有效正挡块")
        result.append(target)
    return result


def compare(measurements, reference, tolerance):
    if not isinstance(measurements, dict) or set(measurements) - set(reference):
        raise ValueError("测量记录只接受 J1 到 J7")
    results = {}
    for joint, settings in reference.items():
        sample = measurements.get(joint, {})
        if not isinstance(sample, dict):
            raise ValueError(f"{joint} 的记录需要按 right、left 分侧")
        reference_pair = sample.get("right", settings["stops_deg"])
        if reference_pair is None or sample.get("left") is None:
            results[joint] = {"status": "missing_measurement"}
            continue
        if joint == "J4":
            maximum = read_pair(sample["left"])[1]
            results[joint] = {"status": "candidate", "left_zero_at_deg": maximum - read_pair(reference_pair)[1]}
            continue
        right = read_pair(reference_pair)
        left = read_pair(sample["left"])
        target = mirrored_stops(right, settings["mirror_sign"])
        offsets = [measured - expected for measured, expected in zip(left, target)]
        mismatch = abs(offsets[1] - offsets[0])
        result = {"status": "span_mismatch", "endpoint_offsets_deg": offsets,
                  "span_mismatch_deg": mismatch}
        if tolerance is None or mismatch <= tolerance:
            result.update(status="candidate", left_zero_at_deg=sum(offsets) / 2)
        results[joint] = result
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("measurements", type=Path)
    parser.add_argument("--max-span-mismatch-deg", type=float, required=True)
    args = parser.parse_args()
    if not math.isfinite(args.max_span_mismatch_deg) or args.max_span_mismatch_deg < 0:
        parser.error("行程差容差须为非负有限数")
    try:
        reference = yaml.safe_load(REFERENCE.read_text())["joints"]
        records = yaml.safe_load(args.measurements.read_text())
        result = compare(records, reference, args.max_span_mismatch_deg)
    except (ValueError, OSError, yaml.YAMLError) as exc:
        parser.error(str(exc))
    print(yaml.safe_dump(result, sort_keys=False), end="")
    return 0 if all(row["status"] == "candidate" for row in result.values()) else 1


if __name__ == "__main__":
    raise SystemExit(main())
