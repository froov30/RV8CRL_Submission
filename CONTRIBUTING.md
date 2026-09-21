# Contributing

## Layout

Packages live under `source/`, one directory per ROS 2 package; everything above it is workspace
infrastructure. See **Repository layout** in [README.md](README.md) for what each top-level directory is
for. `colcon` discovers packages recursively, so nothing about the build changes because of the nesting.

## Build and test

```bash
./rv8crl.sh build
./rv8crl.sh test
```

`./rv8crl.sh` sources ROS and `install/setup.bash` for you; the plain `colcon` commands in the README do
the same thing if you have already sourced them yourself.

## The rules this repository actually enforces

These are not style preferences. Each one is checked by a test or a script, and each exists because the
opposite already caused a bug here.

1. **Generated files are generated.** `source/rv8crl_description/config/{inertials,effort_limits}.yaml`,
   the collision meshes and matrix, `source/rv8crl_gazebo/worlds/factory_cell.sdf` and every
   `docs/CHANGELOG.md` are written by something in `tools/` or `scripts/`. Change the input and re-run the
   generator; do not edit the output. `./rv8crl.sh figures` fails if any of them has drifted from its
   source.

2. **One description, one cell.** The Gazebo world and the MoveIt collision objects are both generated
   from `source/rv8crl_gazebo/config/factory_cell.yaml`. The repository this one started from kept two
   descriptions and they disagreed, so the planner avoided obstacles that were not where it thought they
   were. `test_world.py` re-derives the world from the YAML and compares.

3. **Every number in the README results block comes from a committed report.**
   `scripts/check_readme_numbers.py` takes every decimal between `<!-- RESULTS -->` and `<!-- /RESULTS -->`
   and requires it to appear verbatim in some `results/*/*.md`. Commit the results directory first, then
   cite it. If a figure has no committed run behind it, do not put it in that block.

4. **The mock model is pinned.** `test_model.py` asserts the sha256 of the `sim:=mock` URDF, because the
   committed benchmark numbers were measured on exactly that model. Regenerating inertials, re-measuring
   the TCP or bumping `robotiq_description` will all break it legitimately — when that happens, re-measure
   the benchmark or say in the commit message why the old numbers still stand.

5. **Say what was measured, not what was expected.** `docs/limitations.md` is where the repository admits
   what it does not show. If a change makes one of its statements false, fix the statement in the same
   commit.

## Running the simulator

`ign gazebo` is a ruby script that forks the simulation server inside itself, so `pkill -f "ign gazebo"`
matches the shell you type it in and leaves the server running. Use `./rv8crl.sh clean` between runs.
Orphaned simulator stacks starve `move_group` of joint states and turn every motion into
`CONTROL_FAILED`, which looks exactly like a bug in the code you just changed.

## Commits

One change per commit, with a subject that says what is now true rather than what was done
("The factory cell runs: 5 of 6 parts conveyed, picked and placed"). If a commit changes a measured
number, the body says the old value and the new one.
