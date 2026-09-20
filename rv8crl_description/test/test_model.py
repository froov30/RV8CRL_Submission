"""Regression tests for the RV-8CRL robot model (expanded xacro + generated data)."""
import hashlib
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


# --- sim:=gz -----------------------------------------------------------------------------------------
# The original repository shipped a Gazebo world whose robot never moved, because the description had no
# simulator plugin and so no controller manager ever started. These pin both halves of the fix.


@pytest.fixture(scope="module")
def gz_urdf():
    xml = subprocess.check_output(["xacro", str(SHARE / "urdf" / "rv8crl.urdf.xacro"), "sim:=gz"], text=True)
    return ET.fromstring(xml)


def test_gz_model_has_the_ignition_control_plugin(gz_urdf):
    plugins = [p.get("filename") for g in gz_urdf.findall("gazebo") for p in g.findall("plugin")]
    assert "libign_ros2_control-system.so" in plugins
    assert gz_urdf.find("ros2_control/hardware/plugin").text.strip() == "ign_ros2_control/IgnitionSystem"


def test_mock_model_has_no_simulator_plugin(urdf):
    assert urdf.findall("gazebo") == []
    assert urdf.find("ros2_control/hardware/plugin").text.strip() == "mock_components/GenericSystem"


def test_mock_model_is_unchanged(urdf):
    """The committed benchmark results were measured on this exact model; sim:=gz must not disturb it.

    Hashing the parsed tree rather than the xacro output skips the generated header, which names the
    input path and so differs between the source and install trees.
    """
    assert hashlib.sha256(ET.tostring(urdf)).hexdigest() == (
        "683a9526660e67b6722993ce095cf5b294bc45686b6dadd0cdce43d9c1b21754")


def test_gz_effort_limits_can_hold_the_arm_up(gz_urdf):
    """Placeholder efforts are the reason a physics-simulated arm sags; these must beat gravity.

    The B0 spike confirmed the failure is real: with 1 Nm limits the arm collapsed onto its joint stops
    (J2 resting at its 1.92 rad limit) and no trajectory could recover it.
    """
    derived = yaml.safe_load((SHARE / "config" / "effort_limits.yaml").read_text())
    for name, gravity in derived["gravity_only_nm"].items():
        effort = float(gz_urdf.find(f"joint[@name='{name}']/limit").get("effort"))
        assert effort == pytest.approx(derived["effort"][name])
        assert effort > gravity, f"{name}: effort {effort} Nm cannot hold {gravity} Nm of gravity load"


def test_mock_effort_limits_are_untouched(urdf):
    for i in range(1, 7):
        assert urdf.find(f"joint[@name='rv8crl_joint_{i}']/limit").get("effort") == "50"
