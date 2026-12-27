#!/usr/bin/env python3
"""Print base_footprint -> suction_tip FK for the configured pickup poses."""

import math
from pathlib import Path

import numpy as np
import yaml


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def transform(rotation, translation):
    m = np.eye(4)
    m[:3, :3] = rotation
    m[:3, 3] = translation
    return m


def fk(q):
    q1, q2, q3, q4 = q
    m = np.eye(4)
    m = m @ transform(np.eye(3), [0.0, 0.0, 0.17])
    m = m @ transform(np.eye(3), [0.215, 0.0, 0.09])
    m = m @ transform(rot_z(q1), [0.012, 0.0, 0.0])
    m = m @ transform(rot_y(q2), [0.0, 0.0, 0.0595])
    m = m @ transform(rot_y(q3), [0.024, 0.0, 0.128])
    m = m @ transform(rot_y(q4), [0.124, 0.0, 0.0])
    m = m @ transform(np.eye(3), [0.12, 0.0, 0.0])
    return m


def main():
    cfg_path = Path(__file__).resolve().parents[1] / "config" / "pickup_poses.yaml"
    params = yaml.safe_load(cfg_path.read_text())
    cfg = params["pickup_node"]["ros__parameters"]
    for name in ("approach_joints", "pick_joints", "lift_joints"):
        pose = fk(cfg[name])
        print(
            name,
            "pos=", np.round(pose[:3, 3], 4).tolist(),
            "x_axis=", np.round(pose[:3, 0], 4).tolist(),
        )


if __name__ == "__main__":
    main()
