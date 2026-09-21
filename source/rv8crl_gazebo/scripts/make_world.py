#!/usr/bin/env python3
"""Generate worlds/factory_cell.sdf from config/factory_cell.yaml.

  python3 scripts/make_world.py                 # rewrite the committed world
  python3 scripts/make_world.py --check         # fail if the committed world is stale

The geometry itself comes from rv8crl_gazebo.cell, which rv8crl_tasks/conveyor_cell.py also uses to
build the MoveIt collision objects. That is the point: the planner's world and the simulated world are
rendered from one description, so they cannot drift apart the way the original repository's did.

The SDF is committed so running the cell needs no generation step, and test_world.py regenerates it and
compares, so the YAML and the committed world cannot drift apart either.
"""
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from rv8crl_gazebo import cell as cellmod  # noqa: E402

HERE = Path(__file__).resolve().parent.parent


def render_link(b):
    sx, sy, sz = b.size
    surface = ""
    if b.mu is not None:
        fdir = (f"\n            <fdir1>{b.fdir1[0]} {b.fdir1[1]} {b.fdir1[2]}</fdir1>"
                if b.fdir1 is not None else "")
        surface = f"""
          <surface><friction><ode>
            <mu>{b.mu[0]}</mu><mu2>{b.mu[1]}</mu2>{fdir}
          </ode></friction></surface>"""
    coll = f"""
        <collision name="{b.name}_collision">
          <geometry><box><size>{sx} {sy} {sz}</size></box></geometry>{surface}
        </collision>""" if b.collision else ""
    r, g, bl, a = b.colour
    return f"""
      <link name="{b.name}">
        <pose>{b.pose[0]} {b.pose[1]} {b.pose[2]} 0 0 0</pose>{coll}
        <visual name="{b.name}_visual">
          <geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
          <material>
            <ambient>{r * 0.5} {g * 0.5} {bl * 0.5} {a}</ambient>
            <diffuse>{r} {g} {bl} {a}</diffuse>
            <specular>0.1 0.1 0.1 {a}</specular>
          </material>
        </visual>
      </link>"""


# ign-gui's own idiom for a plugin that adds behaviour but should not draw a panel: float it at 5x5
# with no title bar. Docking these instead - which is what a first attempt at this file did - fills the
# right-hand side of the window with each plugin's help text.
HIDDEN = """
      <ignition-gui>
        <property key="resizable" type="bool">false</property>
        <property key="width" type="double">5</property>
        <property key="height" type="double">5</property>
        <property key="state" type="string">floating</property>
        <property key="showTitleBar" type="bool">false</property>
      </ignition-gui>"""

# Plugins with no UI of their own. Without GzSceneManager the 3D view stays empty; without
# InteractiveViewControl the mouse cannot orbit; without SelectEntities and EntityContextMenuPlugin
# clicking a model does nothing.
HIDDEN_PLUGINS = ["EntityContextMenuPlugin", "GzSceneManager", "InteractiveViewControl",
                  "CameraTracking", "MarkerManager", "SelectEntities", "VisualizationCapabilities"]


def anchored(title, width, height, own_x, target_x):
    return f"""
      <ignition-gui>
        <title>{title}</title>
        <property type="bool" key="showTitleBar">false</property>
        <property type="bool" key="resizable">false</property>
        <property type="double" key="height">{height}</property>
        <property type="double" key="width">{width}</property>
        <property type="double" key="z">1</property>
        <property type="string" key="state">floating</property>
        <anchors target="3D View">
          <line own="{own_x}" target="{target_x}"/>
          <line own="bottom" target="bottom"/>
        </anchors>
      </ignition-gui>"""


def render_gui(cfg):
    """The GUI layout the cell opens with.

    A world with no <gui> gets Gazebo's default layout and its default camera, which looks down the belt
    from behind the robot: the tote, the photo eye and the tray slots are all off screen, so every
    screenshot needs somebody to fly the camera first. The camera pose belongs to the cell description
    like everything else here, so it is generated from it. Headless runs ignore this block entirely.
    """
    pose = " ".join(f"{v:g}" for v in cfg["view"]["camera_pose"])
    hidden = "".join(f"""
    <plugin filename="{name}" name="{name}">{HIDDEN}
    </plugin>""" for name in HIDDEN_PLUGINS)
    return f"""
    <gui fullscreen="0">
      <plugin filename="MinimalScene" name="3D View">
        <ignition-gui>
          <title>3D View</title>
          <property type="bool" key="showTitleBar">false</property>
          <property type="string" key="state">docked</property>
        </ignition-gui>
        <engine>ogre2</engine>
        <scene>scene</scene>
        <ambient_light>0.5 0.5 0.5</ambient_light>
        <background_color>0.75 0.78 0.82</background_color>
        <camera_pose>{pose}</camera_pose>
      </plugin>{hidden}
      <plugin filename="WorldControl" name="World control">{anchored("World control", 121, 72, "left", "left")}
        <play_pause>true</play_pause>
        <step>true</step>
        <start_paused>false</start_paused>
        <use_event>true</use_event>
      </plugin>
      <plugin filename="WorldStats" name="World stats">{anchored("World stats", 290, 110, "right", "right")}
        <sim_time>true</sim_time>
        <real_time>true</real_time>
        <real_time_factor>true</real_time_factor>
        <iterations>true</iterations>
      </plugin>
    </gui>
"""


def build(cfg):
    models = {}
    for b in cellmod.boxes(cfg):
        models.setdefault(b.model, []).append(b)

    rendered = []
    for name, group in models.items():
        # The belt link does not move; the system drags whatever rests on it, by tangential friction.
        # Gazebo's own TrackController is meant for this but does not work with a static belt - see the
        # header of src/conveyor_system.cpp for what was measured.
        plugins = f"""
      <plugin filename="libconveyor_system.so" name="rv8crl_gazebo::ConveyorSystem">
        <link>{cellmod.BELT_LINK}</link>
        <direction>1 0 0</direction>
        <mu>2.0</mu>
      </plugin>""" if name == cellmod.BELT_MODEL else ""
        rendered.append(f"""
    <model name="{name}">
      <static>true</static>{"".join(render_link(b) for b in group)}{plugins}
    </model>""")

    return f"""<?xml version="1.0"?>
<!-- GENERATED by rv8crl_gazebo/scripts/make_world.py from config/factory_cell.yaml. DO NOT EDIT.
     Poses are in the robot's base frame, which is the world origin and the MoveIt planning frame. -->
<sdf version="1.8">
  <world name="factory">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="ignition-gazebo-physics-system" name="ignition::gazebo::systems::Physics"/>
    <plugin filename="ignition-gazebo-user-commands-system" name="ignition::gazebo::systems::UserCommands"/>
    <plugin filename="ignition-gazebo-scene-broadcaster-system"
            name="ignition::gazebo::systems::SceneBroadcaster"/>

    <gravity>0 0 -9.80665</gravity>
    <scene>
      <ambient>0.5 0.5 0.5 1</ambient>
      <background>0.75 0.78 0.82 1</background>
      <shadows>true</shadows>
    </scene>
    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 6 0 0 0</pose>
      <diffuse>0.9 0.9 0.88 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.4 0.3 -0.9</direction>
    </light>
{render_gui(cfg)}
{"".join(rendered)}
  </world>
</sdf>
"""


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--cell", type=Path, default=cellmod.DEFAULT_CELL)
    ap.add_argument("--out", type=Path, default=HERE / "worlds" / "factory_cell.sdf")
    ap.add_argument("--check", action="store_true", help="exit 1 if --out is not what this would write")
    args = ap.parse_args()

    sdf = build(cellmod.load(args.cell))
    if args.check:
        if not args.out.exists() or args.out.read_text() != sdf:
            sys.exit(f"{args.out} is stale; run scripts/make_world.py")
        print(f"{args.out} is up to date")
        return
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(sdf)
    print(f"wrote {args.out} ({len(sdf.splitlines())} lines)")


if __name__ == "__main__":
    main()
