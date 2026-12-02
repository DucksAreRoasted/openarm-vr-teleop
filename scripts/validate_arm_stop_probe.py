"""Validate single-axis approaches against the no-table MuJoCo plant and runtime gravity model."""
import argparse
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import yaml

from lib.arm_stop_probe import ARM_HOLD_KD, ARM_HOLD_KP, ARM_TORQUE_LIMITS, ProbeError, arm_approach


ROOT = Path(__file__).resolve().parents[1]


TORQUE_LIMITS = np.array(ARM_TORQUE_LIMITS)
HOLD_KP = np.array(ARM_HOLD_KP)
HOLD_KD = np.array(ARM_HOLD_KD)


def validate(model, side, axis, gravity_model, angles, limits, hold_other, encoder_offset,
             friction=0.0):
    data = mujoco.MjData(model)
    joints = [model.joint(f"openarm_{side}_joint{i}") for i in range(1, 8)]
    positions = [j.qposadr[0] for j in joints]
    bias = np.deg2rad(encoder_offset)
    data.qpos[positions] = np.deg2rad(angles) - bias
    mujoco.mj_forward(model, data)
    joint = joints[axis - 1]
    dofs = np.array([j.dofadr[0] for j in joints])
    passive = np.arange(7) != axis - 1
    initial = data.qpos[positions].copy()
    pos, dof = joint.qposadr[0], joint.dofadr[0]
    if friction:
        model.dof_frictionloss[dof] = friction
        mujoco.mj_forward(model, data)
    control_steps = max(1, round(0.01 / model.opt.timestep))
    dt = control_steps * model.opt.timestep
    # Contact twice at each end with a real retreat; traverse both ends in
    # the same run so gravity trim and passive joint motion carry across.
    phases = []
    retreat_distance = np.deg2rad(6)
    for direction, endpoint in zip((-1, 1), limits):
        phases.extend([("stop", endpoint, direction),
                       ("retreat", None, -direction),
                       ("repeat", endpoint, direction)])
    offset = bias[axis - 1]
    phases.append(("return", initial[axis - 1] + offset, -1))
    previous_target = data.qpos[pos] + offset
    previous_trim = 0.0
    first = {}
    contacts_found = []
    for phase, expected, direction in phases:
        if phase == "retreat":
            expected = first[-direction] + direction * retreat_distance
        approach = arm_approach(axis - 1, data.qpos[pos] + offset, expected, direction, side)
        approach.target = previous_target
        approach.gravity_trim = previous_trim
        while True:
            line = ",".join(str(q) for q in (data.qpos[positions] + bias))
            gravity_model.stdin.write(f"{side},{line}\n")
            gravity_model.stdin.flush()
            gravity = np.fromstring(gravity_model.stdout.readline(), sep=",")
            if len(gravity) != 7:
                raise RuntimeError("gravity evaluator did not return seven torques")
            try:
                torque, contact = approach.step(data.qpos[pos] + offset, data.qvel[dof], gravity[axis - 1], dt)
            except ProbeError as exc:
                contacts = [(model.geom(c.geom1).name, model.geom(c.geom2).name) for c in data.contact]
                return False, (f"{phase} {direction:+d}: {exc}; q={np.rad2deg(data.qpos[pos]):.2f} deg, "
                               f"speeds={np.round(data.qvel[dofs], 2)}, gravity={gravity[axis - 1]:.2f}, "
                               f"plant_bias={data.qfrc_bias[dof]:.2f}, "
                               f"contacts={sorted(set(contacts))}")
            if np.max(np.abs(data.qvel[dofs][passive])) > 0.3:
                return False, f"other joint moving freely at q={np.rad2deg(data.qpos[pos]):.2f} deg"
            if hold_other and np.max(np.abs((initial - data.qpos[positions])[passive])) > np.deg2rad(3):
                return False, f"another joint left its hold position at q={np.rad2deg(data.qpos[pos]):.2f} deg"
            if phase in ("retreat", "return") and direction * (data.qpos[pos] + offset - expected) >= 0:
                previous_target = approach.target
                previous_trim = approach.gravity_trim
                break
            if contact is not None:
                # A repeatable stall alone cannot distinguish mechanical contact from gravity.
                count = data.nefc
                at_joint_limit = np.any((data.efc_type[:count] == mujoco.mjtConstraint.mjCNSTR_LIMIT_JOINT)
                                        & (data.efc_id[:count] == joint.id))
                if phase not in ("stop", "repeat") or not at_joint_limit:
                    return False, f"{phase}: stall without confirmed model endpoint"
                if phase == "stop":
                    first[direction] = contact
                else:
                    if abs(contact - first[direction]) > np.deg2rad(0.5):
                        return False, f"endpoint {direction} failed repeatability"
                    contacts_found.append(np.rad2deg((contact + first[direction]) / 2))
                previous_target = approach.target
                previous_trim = approach.gravity_trim
                break
            if hold_other:
                hold_torque = gravity + HOLD_KP * (initial - data.qpos[positions]) - HOLD_KD * data.qvel[dofs]
                data.qfrc_applied[dofs] = np.clip(hold_torque, -TORQUE_LIMITS, TORQUE_LIMITS)
            data.qfrc_applied[dof] = torque
            mujoco.mj_step(model, data, nstep=control_steps)
    return True, f"simulated repeated endpoints {np.round(contacts_found, 3)} deg, returned to start"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--side", choices=("right", "left"), default="right")
    parser.add_argument("--hold-others", action="store_true")
    parser.add_argument("--axes", nargs="+", type=int, choices=range(1, 8), default=list(range(1, 8)))
    parser.add_argument("--encoder-offset-deg", nargs=7, type=float, default=[0.] * 7,
                        help="Simulated reported minus true joint angles, in degrees")
    parser.add_argument("--start-deg", nargs=7, type=float, default=[0.] * 7)
    parser.add_argument("--friction", type=float, default=0.0,
                        help="Extra constant joint friction on the probed axis, N·m")
    args = parser.parse_args()
    model = mujoco.MjModel.from_xml_path(str(ROOT / "models/OpenArm_V1/scene.xml"))
    yaml_path = ROOT / "config/gravity_comp.yaml"
    config = yaml.safe_load(yaml_path.read_text())["/**"]["ros__parameters"]
    urdf = ROOT / "assets/v1.urdf"
    tree = ET.parse(urdf)
    for side in ("right", "left"):
        hand = model.body(f"openarm_{side}_hand")
        mass = config["gripper_motor_kg"] + config["ee_payload_kg"]
        model.body_inertia[hand.id] *= mass / model.body_mass[hand.id]
        model.body_mass[hand.id] = mass
        for axis in range(1, 8):
            name = f"openarm_{side}_joint{axis}"
            limit = tree.find(f".//joint[@name='{name}']/limit")
            model.jnt_range[model.joint(name).id] = [float(limit.get(k)) for k in ("lower", "upper")]
    mujoco.mj_setConst(model, mujoco.MjData(model))
    passed = True
    with subprocess.Popen([ROOT / "build/openarm_gravity_model", urdf, yaml_path],
                          stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True) as evaluator:
        try:
            for axis in args.axes:
                joint = model.joint(f"openarm_{args.side}_joint{axis}")
                ok, note = validate(model, args.side, axis, evaluator, args.start_deg,
                                    joint.range, args.hold_others, args.encoder_offset_deg,
                                    args.friction)
                print(f"{args.side} J{axis}: {'PASS' if ok else 'FAIL'} {note}", flush=True)
                passed &= ok
        finally:
            evaluator.stdin.close()
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
