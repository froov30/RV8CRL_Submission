"""Minimal URDF forward kinematics (fixed / revolute / continuous joints) with numpy."""
import subprocess
import xml.etree.ElementTree as ET

import numpy as np


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def axis_angle(axis, angle):
    a = np.asarray(axis, float) / np.linalg.norm(axis)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(angle) * k + (1 - np.cos(angle)) * k @ k


def _vec(elem, attr, default):
    if elem is None or elem.get(attr) is None:
        return np.array(default, float)
    return np.array([float(v) for v in elem.get(attr).split()])


class Urdf:
    def __init__(self, xml_text):
        self.root = ET.fromstring(xml_text)
        self.joints = {}
        self.parent_joint = {}
        for j in self.root.findall("joint"):
            origin = j.find("origin")
            T = np.eye(4)
            T[:3, :3] = rpy_matrix(*_vec(origin, "rpy", [0, 0, 0]))
            T[:3, 3] = _vec(origin, "xyz", [0, 0, 0])
            mimic = j.find("mimic")
            info = {
                "name": j.get("name"), "type": j.get("type"),
                "parent": j.find("parent").get("link"), "child": j.find("child").get("link"),
                "origin": T, "axis": _vec(j.find("axis"), "xyz", [1, 0, 0]),
                "mimic": None if mimic is None else (mimic.get("joint"), float(mimic.get("multiplier", 1.0)), float(mimic.get("offset", 0.0))),
            }
            self.joints[info["name"]] = info
            self.parent_joint[info["child"]] = info

    @classmethod
    def from_xacro(cls, path, *args):
        return cls(subprocess.check_output(["xacro", str(path), *args], text=True))

    def link(self, name):
        return self.root.find(f"link[@name='{name}']")

    def _position(self, joint, q):
        if joint["mimic"]:
            src, mult, off = joint["mimic"]
            return mult * self._position(self.joints[src], q) + off
        return q.get(joint["name"], 0.0)

    def transform(self, link, q=None, base=None):
        """4x4 pose of `link` in `base` (default: root) for joint positions dict q."""
        q = q or {}
        T = np.eye(4)
        while link in self.parent_joint and link != base:
            j = self.parent_joint[link]
            local = j["origin"].copy()
            if j["type"] in ("revolute", "continuous"):
                R = np.eye(4)
                R[:3, :3] = axis_angle(j["axis"], self._position(j, q))
                local = local @ R
            T = local @ T
            link = j["parent"]
        if base is not None and link != base:
            raise ValueError(f"{base} is not an ancestor")
        return T
