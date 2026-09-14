"""Regression tests for the RV-8CRL robot model (expanded xacro + generated data)."""
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest
import trimesh
import yaml
from ament_index_python.packages import get_package_share_directory

SHARE = Path(get_package_share_directory("rv8crl_description"))
ARM_LINKS = ["base", "shoulder", "upper_arm", "elbow", "forearm", "wrist", "hand_flange"]


@pytest.fixture(scope="module")
def urdf():
    xml = subprocess.check_output(["xacro", str(SHARE / "urdf" / "rv8crl.urdf.xacro")], text=True)
    return ET.fromstring(xml)


@pytest.fixture(scope="module")
def inertials():
    return yaml.safe_load((SHARE / "config" / "inertials.yaml").read_text())


def test_single_ros2_control_system_with_all_movable_joints(urdf):
    systems = urdf.findall("ros2_control")
    assert len(systems) == 1
    rc_joints = {j.get("name") for j in systems[0].findall("joint")}
    movable = {j.get("name") for j in urdf.findall("joint") if j.get("type") != "fixed"}
    assert len(rc_joints) == 12
    assert rc_joints == movable
    assert systems[0].find("hardware/plugin").text == "mock_components/GenericSystem"


def test_mimic_multipliers_match_urdf(urdf):
    rc = {j.get("name"): j for j in urdf.find("ros2_control").findall("joint")}
    urdf_mimics = [j for j in urdf.findall("joint") if j.find("mimic") is not None]
    assert len(urdf_mimics) == 5
    for joint in urdf_mimics:
        mimic = joint.find("mimic")
        params = {p.get("name"): p.text for p in rc[joint.get("name")].findall("param")}
        assert params["mimic"] == mimic.get("joint"), joint.get("name")
        assert float(params["multiplier"]) == float(mimic.get("multiplier", 1.0)), joint.get("name")


def test_arm_mass_matches_datasheet(urdf, inertials):
    assert inertials["arm_mass_kg"] == pytest.approx(41.0)  # Mitsubishi RV-8CRL-D spec sheet
    total = sum(
        float(urdf.find(f"link[@name='rv8crl_{name}']/inertial/mass").get("value"))
        for name in ARM_LINKS
    )
    assert total == pytest.approx(inertials["arm_mass_kg"], rel=0.01)


@pytest.mark.parametrize("name", ARM_LINKS)
def test_inertia_is_physical(urdf, name):
    i = urdf.find(f"link[@name='rv8crl_{name}']/inertial/inertia").attrib
    tensor = np.array([
        [float(i["ixx"]), float(i["ixy"]), float(i["ixz"])],
        [float(i["ixy"]), float(i["iyy"]), float(i["iyz"])],
        [float(i["ixz"]), float(i["iyz"]), float(i["izz"])],
    ])
    principal = np.linalg.eigvalsh(tensor)
    assert principal.min() > 0.0
    a, b, c = principal
    assert a + b >= c * (1 - 1e-9) and a + c >= b * (1 - 1e-9) and b + c >= a * (1 - 1e-9)


@pytest.mark.parametrize("name", ARM_LINKS)
def test_com_inside_mesh_bounds(urdf, name):
    com = np.array([float(v) for v in urdf.find(
        f"link[@name='rv8crl_{name}']/inertial/origin").get("xyz").split()])
    bounds = trimesh.load(SHARE / "meshes" / "visual" / f"{name}.stl", force="mesh").bounds
    assert np.all(com >= bounds[0]) and np.all(com <= bounds[1])


@pytest.mark.parametrize("name", ARM_LINKS)
def test_collision_parts_cover_visual_surface(urdf, name):
    visual = trimesh.load(SHARE / "meshes" / "visual" / f"{name}.stl", force="mesh")
    points, _ = trimesh.sample.sample_surface(visual, 10000, seed=0)
    inside = np.zeros(len(points), dtype=bool)
    collisions = urdf.findall(f"link[@name='rv8crl_{name}']/collision/geometry/mesh")
    assert collisions
    for mesh in collisions:
        part = trimesh.load(SHARE / "meshes" / "collision" / Path(mesh.get("filename")).name,
                            force="mesh").convex_hull
        offsets = np.einsum("ij,ij->i", part.face_normals, part.triangles[:, 0, :])
        inside |= (points @ part.face_normals.T - offsets).max(axis=1) <= 0.002
    assert inside.mean() >= 0.999


def test_tcp_frame_is_attached_to_flange(urdf):
    joint = urdf.find("joint[@name='rv8crl_tcp_joint']")
    assert joint.find("parent").get("link") == "rv8crl_hand_flange"
    z = float(joint.find("origin").get("xyz").split()[2])
    assert 0.10 < z < 0.16
