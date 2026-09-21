#!/usr/bin/env bash
# Kill everything a factory-cell run leaves behind, without killing the shell that runs this.
#
#   ./scripts/cell_cleanup.sh          # what would be killed
#   ./scripts/cell_cleanup.sh --force  # kill it
#
# Why this exists rather than a pkill in the README: `ign gazebo` is a *ruby* script, and it forks the
# simulation server inside that same ruby process (/usr/lib/ruby/ignition/cmdgazebo6.rb calls runServer
# through FFI). So the server's command line really is "ruby /usr/bin/ign gazebo <world>", and
# `pkill -f "ign gazebo"` matches - among other things - the shell that is running the pkill, because
# that string is in its command line too. The shell dies, the simulator does not.
#
# Leaving simulators running is not a cosmetic problem. Fifteen orphaned stacks put this machine at load
# average 25 with 1 GB free; move_group then missed joint states and every single motion came back
# CONTROL_FAILED, which looks exactly like a bug in the cell.
set -uo pipefail

FORCE=0
[[ "${1:-}" == "--force" || "${1:-}" == "-f" ]] && FORCE=1

# Our own ancestry: this script, the shell that launched it, and so on up to init. Never signal these.
self=()
pid=$$
while [[ "$pid" -gt 1 ]]; do
  self+=("$pid")
  pid=$(awk '{print $4}' "/proc/$pid/stat" 2>/dev/null) || break
  [[ -n "$pid" ]] || break
done

# Patterns, most specific first. The ruby one is the simulator itself.
patterns=(
  'ign gazebo'
  'ign-gazebo'
  'parameter_bridge'
  'ros_gz_sim'
  'move_group'
  'rviz2'
  'robot_state_publisher'
  'controller_manager/spawner'
  'conveyor_cell'
  'ros2 launch rv8crl_gazebo'
)

targets=()
for p in "${patterns[@]}"; do
  while read -r candidate; do
    [[ -n "$candidate" ]] || continue
    for mine in "${self[@]}"; do
      [[ "$candidate" == "$mine" ]] && continue 2
    done
    for seen in ${targets[@]+"${targets[@]}"}; do
      [[ "$candidate" == "$seen" ]] && continue 2
    done
    targets+=("$candidate")
  done < <(pgrep -u "$(id -u)" -f -- "$p" 2>/dev/null)
done

if [[ ${#targets[@]} -eq 0 ]]; then
  echo "nothing from a cell run is still alive"
  exit 0
fi

echo "processes from a cell run:"
ps -o pid,pcpu,etime,args -p "$(IFS=,; echo "${targets[*]}")" 2>/dev/null

if [[ $FORCE -eq 0 ]]; then
  echo
  echo "re-run with --force to kill these"
  exit 0
fi

# INT first: ign's own handler shuts the server down cleanly and releases the transport ports.
kill -INT "${targets[@]}" 2>/dev/null
for _ in $(seq 20); do
  alive=0
  for t in "${targets[@]}"; do kill -0 "$t" 2>/dev/null && alive=1; done
  [[ $alive -eq 0 ]] && break
  sleep 0.25
done
kill -9 "${targets[@]}" 2>/dev/null

sleep 0.5
left=()
for t in "${targets[@]}"; do kill -0 "$t" 2>/dev/null && left+=("$t"); done
if [[ ${#left[@]} -gt 0 ]]; then
  echo "still alive: ${left[*]}" >&2
  exit 1
fi
echo "killed ${#targets[@]} process(es); load average is now:$(cut -d' ' -f1-3 /proc/loadavg | sed 's/^/ /')"
