#!/usr/bin/env bash
# One entry point for the workspace, so nothing has to be remembered about sourcing.
#
#   ./rv8crl.sh build [packages...]     colcon build (all packages, or the ones named)
#   ./rv8crl.sh test  [packages...]     colcon test + test-result --all
#   ./rv8crl.sh demo                    MoveIt + RViz on mock hardware (the benchmark model)
#   ./rv8crl.sh cell  [launch args]     the factory cell in Ignition Gazebo
#   ./rv8crl.sh task  [args]            one seeded pick-and-place run against a running demo
#   ./rv8crl.sh reproduce [args]        scripts/reproduce.sh, which writes results/<date>_<sha>/
#   ./rv8crl.sh figures                 regenerate the generated model files and check nothing drifted
#   ./rv8crl.sh clean                   kill a simulator left running (see scripts/cell_cleanup.sh)
#   ./rv8crl.sh version                 print the workspace version and check the packages agree
#
# Every subcommand sources /opt/ros/humble/setup.bash and, where one exists, install/setup.bash first.
# Sourcing install/setup.bash before the first build is not an error here; it is simply skipped.
#
# No `set -u`: ROS 2's own setup.bash reads AMENT_TRACE_SETUP_FILES before setting it, so sourcing it
# under `set -u` aborts the script on its eighth line.
set -eo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROS_DISTRO_SETUP="${ROS_DISTRO_SETUP:-/opt/ros/humble/setup.bash}"

 usage() { sed -n '2,12p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; }

env_setup() {
  # shellcheck disable=SC1090
  [[ -f "$ROS_DISTRO_SETUP" ]] && source "$ROS_DISTRO_SETUP"
  # shellcheck disable=SC1091
  [[ -f "$ROOT/install/setup.bash" ]] && source "$ROOT/install/setup.bash"
  return 0
}

cmd="${1:-help}"
shift || true
cd "$ROOT"

case "$cmd" in
  build)
    env_setup
    if [[ $# -gt 0 ]]; then colcon build --packages-select "$@"; else colcon build; fi
    echo "built; source install/setup.bash, or keep using ./rv8crl.sh"
    ;;
  test)
    env_setup
    if [[ $# -gt 0 ]]; then
      colcon test --packages-select "$@"
    else
      colcon test --packages-select rv8crl_description rv8crl_analytic_ik rv8crl_tasks \
                                    rv8crl_bench rv8crl_gazebo
    fi
    colcon test-result --all
    ;;
  demo)
    env_setup
    ros2 launch rv8crl_moveit_config demo.launch.py ik:=analytic "$@"
    ;;
  cell)
    env_setup
    ros2 launch rv8crl_gazebo factory.launch.py "$@"
    ;;
  task)
    env_setup
    ros2 run rv8crl_tasks pick_place "$@"
    ;;
  reproduce)
    env_setup
    ./scripts/reproduce.sh "$@"
    ;;
  figures)
    env_setup
    python3 source/rv8crl_gazebo/scripts/make_world.py --check
    python3 tools/make_changelogs.py --check
    echo "generated files are in step with their sources"
    ;;
  clean)
    ./scripts/cell_cleanup.sh "$@"
    ;;
  version)
    version="$(cat "$ROOT/VERSION")"
    echo "workspace $version"
    bad=0 seen=0
    for manifest in source/*/package.xml; do
      seen=$((seen + 1))
      pkg_version="$(sed -n 's:.*<version>\(.*\)</version>.*:\1:p' "$manifest" | head -1)"
      name="$(sed -n 's:.*<name>\(.*\)</name>.*:\1:p' "$manifest" | head -1)"
      if [[ "$pkg_version" != "$version" ]]; then
        echo "  $name: $pkg_version (does not match VERSION)" >&2
        bad=1
      fi
    done
    [[ $bad -eq 0 ]] || exit 1
    echo "  all $seen packages match"
    ;;
  help|-h|--help) usage ;;
  *) echo "unknown command: $cmd" >&2; echo >&2; usage >&2; exit 2 ;;
esac
