"""The factory cell as geometry, from config/factory_cell.yaml.

This is the single source the plan turns on. scripts/make_world.py renders these boxes into the SDF that
Gazebo simulates; rv8crl_tasks/conveyor_cell.py renders the same boxes into the MoveIt collision objects
the planner avoids. The original repository described its world twice, and the two descriptions
disagreed, so the planner was avoiding obstacles that were not where it thought they were.

Poses are in the robot's base frame, which is the Gazebo world origin and the MoveIt planning frame.
"""
from dataclasses import dataclass, field
from pathlib import Path

import yaml

BELT_MODEL = "infeed_conveyor"
BELT_LINK = "belt"


def _default_cell():
    """config/factory_cell.yaml, whether this module is imported from the source tree or an install.

    Installed, the module lives under lib/python3.10/site-packages and the config under share/, so the
    source-relative path does not resolve; look the package up through ament first.
    """
    try:
        from ament_index_python.packages import get_package_share_directory
        share = Path(get_package_share_directory("rv8crl_gazebo")) / "config" / "factory_cell.yaml"
        if share.exists():
            return share
    except Exception:  # not built, or no ament index: fall back to the source tree
        pass
    return Path(__file__).resolve().parent.parent / "config" / "factory_cell.yaml"


DEFAULT_CELL = _default_cell()


@dataclass(frozen=True)
class Box:
    """One box, in the robot base frame. `model` groups boxes into SDF models."""
    model: str
    name: str
    size: tuple
    pose: tuple          # x, y, z
    colour: tuple
    collision: bool = True
    mu: tuple = None     # (mu, mu2) with fdir1, for the belt surface
    fdir1: tuple = None
    planner: bool = True  # include in the MoveIt scene

    @property
    def full_name(self):
        return f"{self.model}__{self.name}"


def load(path=DEFAULT_CELL):
    return yaml.safe_load(Path(path).read_text())


def slot_centres(cfg):
    """Tote slot centres, (x, y), in fill order. conveyor_cell.py and test_reach.cpp must agree."""
    tote = cfg["tote"]
    cx, cy = tote["centre_xy"]
    ix, iy = tote["inner"][0], tote["inner"][1]
    nx, ny = tote["slots"]
    return [(cx + (i - (nx - 1) / 2) * ix / nx, cy + (j - (ny - 1) / 2) * iy / ny)
            for i in range(nx) for j in range(ny)]


def pick_pose(cfg):
    """Where a part sits when the photo eye has stopped it: (x, y, z) of its centre."""
    return (cfg["photo_eye"]["x"], cfg["conveyor"]["y"],
            cfg["conveyor"]["belt_top_z"] + cfg["part"]["size"][2] / 2)


def boxes(cfg):
    """Every static box in the cell. The part is not here; it is spawned at run time."""
    floor, ped = cfg["floor"], cfg["pedestal"]
    conv, eye = cfg["conveyor"], cfg["photo_eye"]
    tote, fence, part = cfg["tote"], cfg["fence"], cfg["part"]
    out = []

    fz = floor["z"]
    out.append(Box("floor", "concrete", tuple(floor["size"]), (0, 0, fz - floor["size"][2] / 2),
                   tuple(floor["colour"])))
    w = floor["walkway"]
    for y in w["y"]:
        out.append(Box("floor", f"walkway_{'p' if y > 0 else 'n'}", (w["x_extent"], w["width"], 0.004),
                       (0, y, fz + 0.002), tuple(w["colour"]), collision=False, planner=False))

    # The pedestal is under the robot base. MoveIt would see it as permanently in collision with the
    # base link, so it stays out of the planning scene.
    out.append(Box("pedestal", "column", tuple(ped["size"]), (0, 0, -ped["size"][2] / 2),
                   tuple(ped["colour"]), planner=False))

    belt_z = conv["belt_top_z"] - conv["belt_thickness"] / 2
    frame_z = belt_z - conv["belt_thickness"] / 2 - 0.03
    # Near-frictionless contact ON PURPOSE. ConveyorSystem supplies the belt's tangential friction
    # itself - both the drag that carries a part and the braking that stops one when the belt stops - so
    # leaving the contact its own friction as well would count it twice. With Gazebo's conveyor-example
    # values (mu 0.7, mu2 150 along travel) the contact simply glues the part to the belt: the plugin
    # applies its 0.6 N and the part does not move at all.
    out.append(Box(BELT_MODEL, BELT_LINK, (conv["length"], conv["width"], conv["belt_thickness"]),
                   (0, conv["y"], belt_z), tuple(conv["belt_colour"]), mu=(0.0, 0.0)))
    out.append(Box(BELT_MODEL, "frame_rail", (conv["length"], conv["width"] + 0.08, 0.06),
                   (0, conv["y"], frame_z), tuple(conv["frame_colour"])))
    out.append(Box(BELT_MODEL, "end_guard", (0.03, conv["width"], 0.12),
                   (conv["end_guard_x"], conv["y"], conv["belt_top_z"] + 0.06), tuple(conv["frame_colour"])))
    lw, ld = conv["legs"]["size"]
    leg_h = frame_z - 0.03 - fz
    for i, x in enumerate(conv["legs"]["x"]):
        for j, dy in enumerate((-conv["width"] / 2, conv["width"] / 2)):
            out.append(Box(BELT_MODEL, f"leg_{i}{j}", (lw, ld, leg_h),
                           (x, conv["y"] + dy, fz + leg_h / 2), tuple(conv["frame_colour"])))

    pw, pd, ph = eye["post_size"]
    for j, dy in enumerate((-conv["width"] / 2 - 0.05, conv["width"] / 2 + 0.05)):
        out.append(Box("photo_eye", f"post_{j}", (pw, pd, ph),
                       (eye["x"], conv["y"] + dy, conv["belt_top_z"] + ph / 2), tuple(fence["post_colour"])))
    out.append(Box("photo_eye", "beam", (0.006, conv["width"] + 0.10, 0.006),
                   (eye["x"], conv["y"], conv["belt_top_z"] + part["size"][2] / 2),
                   tuple(eye["colour"]), collision=False, planner=False))

    cx, cy = tote["centre_xy"]
    ix, iy, iz = tote["inner"]
    t = tote["wall"]
    tfz = tote["floor_z"]
    out.append(Box("outfeed_tote", "tote_floor", (ix + 2 * t, iy + 2 * t, t), (cx, cy, tfz - t / 2),
                   tuple(tote["colour"])))
    for nx, ny, sx, sy in ((1, 0, t, iy + 2 * t), (-1, 0, t, iy + 2 * t),
                           (0, 1, ix + 2 * t, t), (0, -1, ix + 2 * t, t)):
        side = ("p" if nx + ny > 0 else "n") + ("x" if nx else "y")
        out.append(Box("outfeed_tote", f"wall_{side}", (sx, sy, iz),
                       (cx + nx * (ix + t) / 2, cy + ny * (iy + t) / 2, tfz + iz / 2), tuple(tote["colour"])))
    stand_h = tfz - t - fz
    out.append(Box("outfeed_tote", "stand", (ix, iy, stand_h), (cx, cy, fz + stand_h / 2),
                   tuple(tote["stand_colour"])))

    h, c, pc = fence["height"], tuple(fence["colour"]), tuple(fence["post_colour"])
    x0, x1 = fence["x"]
    y0, y1 = fence["y"]
    lc = fence["light_curtain"]
    for i, x in enumerate((x0, x1)):
        if x == lc["x"]:
            continue
        out.append(Box("safety_fence", f"panel_x{i}", (0.03, y1 - y0, h), (x, (y0 + y1) / 2, fz + h / 2), c))
    for i, y in enumerate((y0, y1)):
        out.append(Box("safety_fence", f"panel_y{i}", (x1 - x0, 0.03, h), ((x0 + x1) / 2, y, fz + h / 2), c))
    for i, (x, y) in enumerate(((x0, y0), (x0, y1), (x1, y0), (x1, y1))):
        out.append(Box("safety_fence", f"post_{i}", (0.07, 0.07, h), (x, y, fz + h / 2), pc))
    for i, y in enumerate((y0 + 0.2, y1 - 0.2)):
        out.append(Box("safety_fence", f"curtain_{i}", (0.08, 0.08, h), (lc["x"], y, fz + h / 2),
                       tuple(lc["colour"])))
    return out
