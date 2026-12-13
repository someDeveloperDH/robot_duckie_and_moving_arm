"""One-time SO-101 offline IK for fixed pick and place locations (SciPy)."""

import json
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

PROJECT = Path(__file__).resolve().parent
JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")
BASE = (3.071, -0.165, 0.046)
BASE_YAW = 90.0
PICK = (3.275, 0.025, 0.071)
PLACE = (2.880, 0.0, 0.122)
TOOL_CENTER = (-0.0015, 0.0, -0.086)


def load_joints():
    root = ET.parse(PROJECT / "so101" / "so101_new_calib.urdf").getroot()
    joint_xml = [root.find(f"joint[@name='{name}'][@type='revolute']") for name in JOINTS]
    limits = np.array([[float(j.find("limit").get(attr)) for attr in ("lower", "upper")] for j in joint_xml])
    return joint_xml, limits


def as_transform(xyz, rotation):
    out = np.eye(4)
    out[:3, 3] = xyz
    out[:3, :3] = rotation.as_matrix()
    return out


def plan():
    joints, limits = load_joints()
    chain = []
    for joint in joints[:5]:
        o = joint.find("origin")
        xyz, rpy = (np.fromstring(o.get(k), sep=" ") for k in ("xyz", "rpy"))
        chain.append(as_transform(xyz, Rotation.from_euler("xyz", rpy)))
    base = as_transform(BASE, Rotation.from_euler("z", BASE_YAW, degrees=True))

    def fk(q):
        t = base
        for origin, angle in zip(chain, q):
            t = t @ origin @ as_transform((0, 0, 0), Rotation.from_euler("z", angle))
        return t[:3, :3] @ TOOL_CENTER + t[:3, 3], t[:3, :3]

    def ik(target, previous):
        target = np.asarray(target)

        def cost(q):
            xyz, rot = fk(q)
            # Tool +Z points up, jaw closes along its X axis. Keep that axis aligned with the cube.
            return np.r_[60 * (xyz - target), 3 * (rot[:, 2] - [0, 0, 1]),
                         0.20 * rot[1:, 0], 0.008 * (q - previous)]

        seeds = [previous, [0.0, -0.7, 0.5, 0.7, 0.0], [0, 1.0, 1.2, -0.8, 0]]
        rng = np.random.default_rng(18)
        seeds.extend(rng.uniform(limits[:5, 0], limits[:5, 1], (15, 5)))
        results = [least_squares(cost, s, bounds=limits[:5].T, max_nfev=200) for s in seeds]
        best = min(results, key=lambda r: np.linalg.norm(r.fun))
        xyz, rot = fk(best.x)
        accuracy = float(np.linalg.norm(xyz - target))
        tilt = float(np.rad2deg(np.arccos(np.clip(rot[2, 2], -1, 1))))
        if accuracy > 0.012 or tilt > 20.0:
            raise RuntimeError(f"IK {target}: residual {accuracy:.4f} m and {tilt:.2f} degrees")
        return best.x, accuracy, tilt

    above_pick = (PICK[0], PICK[1], PICK[2] + 0.075)
    above_place = (PLACE[0], PLACE[1], PLACE[2] + 0.055)
    specs = [(0.0, "ready", above_pick, 0.55), (0.6, "approach", above_pick, 0.55),
             (2.0, "lower_to_pick", PICK, 0.40), (2.9, "close", PICK, -0.10),
             (3.35, "grip_hold", PICK, -0.10), (4.9, "lift", above_pick, -0.10),
             (6.9, "transfer", above_place, -0.10), (8.4, "lower_to_tray", PLACE, -0.10),
             (9.3, "release", PLACE, 0.57), (10.8, "retract", above_place, 0.57),
             (12.0, "settle", above_place, 0.57)]
    q = np.zeros(5)
    solved = {}
    points = []
    for seconds, phase, xyz, gripper in specs:
        if xyz not in solved:
            solved[xyz] = ik(xyz, q)
        q, accuracy, tilt = solved[xyz]
        points.append(dict(seconds=seconds, phase=phase, q_rad=[*q.tolist(), gripper],
                           target_xyz_m=xyz, ik_residual_m=accuracy, tool_tilt_deg=tilt))
    return dict(base=BASE, base_yaw_deg=BASE_YAW, pick=PICK, place=PLACE, tool_center=TOOL_CENTER,
                joints=JOINTS, limits_rad=limits.tolist(), waypoints=points)


if __name__ == "__main__":
    (PROJECT / "waypoints.json").write_text(json.dumps(plan(), indent=2) + "\n", encoding="utf-8")
