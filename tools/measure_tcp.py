#!/usr/bin/env python3
"""Measure the gripper TCP (centre between the finger pads) in the flange frame.

Uses the Robotiq 2F-85 fingertip collision meshes with the gripper open
(left_knuckle = 0): TCP = midpoint of the two fingertip bounding-box centres.
"""
import sys
from pathlib import Path

import numpy as np
import trimesh
from ament_index_python.packages import get_package_share_directory

sys.path.insert(0, str(Path(__file__).resolve().parent))
from urdf_kinematics import Urdf  # noqa: E402


def main():
    desc = Path(get_package_share_directory("rv8crl_description"))
    urdf = Urdf.from_xacro(desc / "urdf" / "rv8crl.urdf.xacro")
    centres = []
    for side in ("left", "right"):
        link = f"gripper_robotiq_85_{side}_finger_tip_link"
        mesh_uri = urdf.link(link).find("collision/geometry/mesh").get("filename")
        pkg, rel = mesh_uri[len("package://"):].split("/", 1)
        mesh = trimesh.load(Path(get_package_share_directory(pkg)) / rel, force="mesh")
        coll_origin = urdf.link(link).find("collision/origin")
        if coll_origin is not None and any(float(v) for v in coll_origin.get("xyz", "0 0 0").split()):
            raise RuntimeError("collision origin offset not handled")
        T = urdf.transform(link, base="rv8crl_hand_flange")
        centre = (T @ np.append(mesh.bounds.mean(axis=0), 1.0))[:3]
        print(f"{side} pad centre in flange frame: {np.round(centre, 5)}")
        centres.append(centre)
    tcp = np.mean(centres, axis=0)
    print(f"TCP xyz in rv8crl_hand_flange: {tcp[0]:.4f} {tcp[1]:.4f} {tcp[2]:.4f}")


if __name__ == "__main__":
    main()
