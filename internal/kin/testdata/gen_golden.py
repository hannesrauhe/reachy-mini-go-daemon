#!/usr/bin/env python3
"""Generate golden IK/FK vectors from the official Rust kinematics.

Mirrors reachy_mini/kinematics/analytical_kinematics.py exactly:
add_branch(branch_position, inv(T_motor_world), 1 if solution else -1),
IK pose has z += head_z_offset. Output feeds the Go test in internal/kin.
"""
import json
import math
import sys

import numpy as np
from reachy_mini_rust_kinematics import ReachyMiniRustKinematics

data = json.load(open(sys.argv[1]))
rs, rp, zoff = data["motor_arm_length"], data["rod_length"], data["head_z_offset"]


def build():
    kin = ReachyMiniRustKinematics(rs, rp)
    for m in data["motors"]:
        kin.add_branch(
            m["branch_position"],
            np.linalg.inv(m["T_motor_world"]),
            1 if m["solution"] else -1,
        )
    return kin


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1.0, 0], [-s, 0, c]])


def pose(rpy, t):
    r, p, y = rpy
    m = np.eye(4)
    m[:3, :3] = rot_z(y) @ rot_y(p) @ rot_x(r)
    m[:3, 3] = t
    return m


# Poses: identity plus a spread of tilts, yaws and z-lifts around the neutral head.
poses = [
    pose((0, 0, 0), (0, 0, 0)),
    pose((0, 0, 0), (0, 0, 0.02)),
    pose((0, 0, 0), (0, 0, -0.02)),
    pose((0.2, 0, 0), (0, 0, 0)),
    pose((0, 0.2, 0), (0, 0, 0)),
    pose((0.1, -0.15, 0.3), (0.01, -0.01, 0.01)),
    pose((-0.25, 0.2, -0.4), (0, 0, 0.03)),
    pose((0.3, 0.3, 0.5), (0.02, 0.02, -0.01)),
]

out = {"motor_arm_length": rs, "rod_length": rp, "head_z_offset": zoff, "cases": []}

# IK golden: z += head_z_offset before solving, exactly like ik().
# FK is validated in Go by round-trip (FK(IK(pose)) ~= pose), not against the
# Rust numerical solver, whose line-search path is not worth bit-matching.
for p in poses:
    kin = build()
    q = p.copy()
    q[:3, 3][2] += zoff
    joints = kin.inverse_kinematics(q.tolist(), 0.0)
    if any(math.isnan(j) for j in joints):
        continue  # outside the workspace; Go IK reports ErrUnreachable
    out["cases"].append({"pose": p.tolist(), "ik": list(joints)})

json.dump(out, open(sys.argv[2], "w"), indent=2)
print(f"wrote {len(out['cases'])} cases to {sys.argv[2]}")
