#!/usr/bin/env bash
# Write a JSON description of the machine and software versions to $1.
set -euo pipefail
out=${1:?usage: env_snapshot.sh OUT.json}
cd "$(dirname "$0")/.."
python3 - "$out" <<'PY'
import json, os, platform, subprocess, sys
def run(*cmd):
    try:
        return subprocess.check_output(cmd, text=True, stderr=subprocess.DEVNULL).strip()
    except Exception:
        return None
cpu = next((l.split(":", 1)[1].strip() for l in open("/proc/cpuinfo") if l.startswith("model name")), None)
mem_kb = next(int(l.split()[1]) for l in open("/proc/meminfo") if l.startswith("MemTotal"))
pkgs = run("dpkg-query", "-W", "-f=${Package}=${Version}\n", "ros-humble-*") or ""
env = {
    "git_sha": run("git", "rev-parse", "HEAD"),
    "git_dirty": bool(run("git", "status", "--porcelain", "--untracked-files=no")),
    "cpu_model": cpu,
    "logical_cpus": os.cpu_count(),
    "ram_gb": round(mem_kb / 1024 / 1024, 1),
    "kernel": platform.release(),
    "os": run("lsb_release", "-ds"),
    "python": platform.python_version(),
    "pip": {p: run(sys.executable, "-c", f"import {p}; print({p}.__version__)") for p in ("trimesh", "numpy")},
    "ros_packages": dict(l.split("=", 1) for l in pkgs.splitlines() if "=" in l),
}
json.dump(env, open(sys.argv[1], "w"), indent=1, sort_keys=True)
print(f"wrote {sys.argv[1]}: {len(env['ros_packages'])} ROS packages, sha {env['git_sha']}")
PY
