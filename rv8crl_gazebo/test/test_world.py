"""The committed world must be what config/factory_cell.yaml says, and must match the planning scene.

The failure this guards against is the one the original repository shipped: a Gazebo world and a MoveIt
planning scene that described different cells, so the planner avoided obstacles that were not where it
thought they were and drove through ones it could not see.
"""
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

PKG = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PKG))

from rv8crl_gazebo import cell as cellmod  # noqa: E402

WORLD = PKG / "worlds" / "factory_cell.sdf"


@pytest.fixture(scope="module")
def cfg():
    return cellmod.load()


@pytest.fixture(scope="module")
def world():
    return ET.parse(WORLD).getroot().find("world")


def test_committed_world_is_not_stale():
    """Regenerating must produce exactly the committed file."""
    r = subprocess.run([sys.executable, str(PKG / "scripts" / "make_world.py"), "--check"],
                       capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr


def test_world_is_valid_sdf():
    r = subprocess.run(["ign", "sdf", "-k", str(WORLD)], capture_output=True, text=True)
    assert r.returncode == 0 and "Valid" in r.stdout, r.stdout + r.stderr


def test_every_box_reaches_the_world_with_its_own_size_and_pose(cfg, world):
    """The SDF is a rendering of cell.boxes(); nothing may be added or moved on the way."""
    in_sdf = {}
    for model in world.findall("model"):
        for link in model.findall("link"):
            pose = [float(v) for v in link.find("pose").text.split()][:3]
            size = [float(v) for v in link.find("visual/geometry/box/size").text.split()]
            in_sdf[f"{model.get('name')}__{link.get('name')}"] = (size, pose)

    expected = cellmod.boxes(cfg)
    assert len(expected) == len(in_sdf), "box count differs between cell.py and the world"
    for b in expected:
        assert b.full_name in in_sdf, f"{b.full_name} is missing from the world"
        size, pose = in_sdf[b.full_name]
        assert size == pytest.approx(list(b.size)), b.full_name
        assert pose == pytest.approx(list(b.pose)), b.full_name


def test_collision_geometry_matches_visual_geometry(cfg, world):
    """Anything the planner is told about must be what physics actually collides with."""
    collidable = {b.full_name for b in cellmod.boxes(cfg) if b.collision}
    for model in world.findall("model"):
        for link in model.findall("link"):
            name = f"{model.get('name')}__{link.get('name')}"
            coll = link.find("collision/geometry/box/size")
            assert (coll is not None) == (name in collidable), f"{name}: collision presence differs"
            if coll is not None:
                vis = link.find("visual/geometry/box/size")
                assert [float(v) for v in coll.text.split()] == pytest.approx(
                    [float(v) for v in vis.text.split()]), name


def test_planning_scene_is_a_subset_of_the_collision_geometry(cfg):
    """Every object the planner avoids exists in the simulation; the reverse need not hold.

    The pedestal and the floor stripes are deliberately excluded: the pedestal is permanently in contact
    with the robot base, so handing it to MoveIt would make every state invalid.
    """
    boxes = cellmod.boxes(cfg)
    planner = {b.full_name for b in boxes if b.planner}
    collidable = {b.full_name for b in boxes if b.collision}
    assert planner <= collidable
    assert "pedestal__column" not in planner
    assert any(name.startswith("outfeed_tote__") for name in planner)
    assert any(name.startswith("infeed_conveyor__") for name in planner)


def test_belt_is_driven_by_the_conveyor_system(world):
    belt = world.find(f"model[@name='{cellmod.BELT_MODEL}']")
    assert belt is not None
    plugin = belt.find("plugin")
    assert plugin is not None, "the conveyor has no drive system; the belt would never move"
    assert "conveyor_system" in plugin.get("filename")
    assert plugin.find("link").text == cellmod.BELT_LINK


def test_belt_contact_friction_is_left_to_the_conveyor_system(cfg, world):
    """The belt surface must stay near-frictionless.

    ConveyorSystem supplies the belt's tangential friction itself. Giving the contact its own friction
    as well counts it twice, and the part is then pinned to the belt instead of carried: with Gazebo's
    conveyor-example values the plugin's force moved a 0.2 kg part by 4 um in ten seconds.
    """
    belt = world.find(f"model[@name='{cellmod.BELT_MODEL}']/link[@name='{cellmod.BELT_LINK}']")
    friction = belt.find("collision/surface/friction/ode")
    assert friction is not None, "the belt has no explicit friction, so it inherits Gazebo's default"
    for axis in ("mu", "mu2"):
        assert float(friction.find(axis).text) <= 0.05, f"belt {axis} would fight the conveyor system"


def test_world_has_the_systems_the_cell_needs(world):
    names = {p.get("name") for p in world.findall("plugin")}
    # Physics or nothing falls; SceneBroadcaster or the GUI and /world/.../dynamic_pose/info are empty;
    # UserCommands or parts cannot be spawned at run time.
    for needed in ("ignition::gazebo::systems::Physics",
                   "ignition::gazebo::systems::SceneBroadcaster",
                   "ignition::gazebo::systems::UserCommands"):
        assert needed in names, needed


def test_parts_are_not_baked_into_the_world(world):
    assert world.find("model[@name='part_0']") is None
    assert all("part" not in m.get("name") for m in world.findall("model"))


def test_cell_geometry_is_self_consistent(cfg):
    conv, tote, floor, part = cfg["conveyor"], cfg["tote"], cfg["floor"], cfg["part"]
    assert conv["belt_top_z"] > floor["z"], "the belt is below the floor"
    assert tote["floor_z"] > floor["z"], "the tote is below the floor"
    # A part must drop into the tote rather than sit proud of its walls.
    assert tote["inner"][2] > part["size"][2] / 2
    # The photo eye has to be far enough before the end guard for the robot to pick before a miss.
    assert conv["end_guard_x"] > cfg["photo_eye"]["x"]
    # The spawn point must be upstream of the photo eye, or the trigger never fires.
    assert conv["spawn_x"] < cfg["photo_eye"]["x"]


def test_pick_pose_sits_on_the_belt(cfg):
    x, y, z = cellmod.pick_pose(cfg)
    assert (x, y) == (cfg["photo_eye"]["x"], cfg["conveyor"]["y"])
    assert z == pytest.approx(cfg["conveyor"]["belt_top_z"] + cfg["part"]["size"][2] / 2)


def test_slot_centres_are_unique_and_inside_the_tote(cfg):
    slots = cellmod.slot_centres(cfg)
    assert len(slots) == cfg["tote"]["slots"][0] * cfg["tote"]["slots"][1]
    assert len(set(slots)) == len(slots)
    cx, cy = cfg["tote"]["centre_xy"]
    ix, iy = cfg["tote"]["inner"][0], cfg["tote"]["inner"][1]
    px, py = cfg["part"]["size"][0], cfg["part"]["size"][1]
    for x, y in slots:
        assert abs(x - cx) + px / 2 <= ix / 2, f"slot {x},{y} overhangs the tote in x"
        assert abs(y - cy) + py / 2 <= iy / 2, f"slot {x},{y} overhangs the tote in y"


GRASP_OFFSET_Z = 0.030  # rv8crl_tasks/config/conveyor_cell.yaml; the TCP sits this far above the part
ATTACHED_OBJECT_PADDING = 0.01  # MoveIt's default padding, applied to attached objects too


def test_release_and_lift_heights_account_for_the_hanging_part(cfg):
    """The part hangs below the TCP, and the tote heights are TCP heights.

    Forgetting the offset put the part 20 mm through the tote floor, and every place motion came back
    as INVALID_MOTION_PLAN.
    """
    tote, part = cfg["tote"], cfg["part"]
    below_tcp = GRASP_OFFSET_Z + part["size"][2] / 2
    floor, rim = tote["floor_z"], tote["floor_z"] + tote["inner"][2]

    # The clearance has to beat MoveIt's default padding on attached objects, or the release pose is
    # reported as a collision with the tray floor even though the geometry does not overlap.
    release_bottom = floor + tote["release_height"] - below_tcp
    assert release_bottom - floor > ATTACHED_OBJECT_PADDING, "the release pose collides with the tray floor"
    assert release_bottom - floor < 0.05, "the part is dropped from too high to land in its slot"

    lift_bottom = tote["lift_z"] - below_tcp
    assert lift_bottom > rim, "the part would clip the tote rim on the way in or out"
