#!/usr/bin/env python3
"""Derive per-joint effort limits for the Gazebo model from the URDF's own inertial data.

  python3 tools/joint_torques.py --out source/rv8crl_description/config/effort_limits.yaml

Mitsubishi does not publish joint torques for the RV-8CRL, and the URDF carried a placeholder
effort="50" on every joint. That is far below the static gravity load on J2/J3 of a 41 kg arm, so under
Gazebo's physics the arm sags: the joint simply cannot hold itself up. Mock hardware never noticed,
because it ignores effort entirely.

This computes the torque each joint actually has to produce, by recursive Newton-Euler over the arm
chain, and writes 2 x the worst case found. The factor of 2 is headroom for the PID transients that
ign_ros2_control's position interface generates; it is not a datasheet value and the output file says so.

Inputs are read from the generated URDF, not re-entered here: link masses, centres of mass and inertia
tensors (tools/mesh_inertia.py wrote them), joint origins, axes, and velocity limits. Everything rigidly
attached distal to the last arm joint - the flange and all nine 2F-85 links at their zero configuration -
is lumped into link 6, and --payload adds a carried part at the TCP.

Worst case is taken over --samples random configurations: joint angles uniform within the URDF limits,
and joint velocities and accelerations at the limits MoveIt is configured to plan with
(source/rv8crl_moveit_config/config/joint_limits.yaml), with random signs. Sampling configurations rather than
one trajectory keeps the result valid for any cell layout.

Those limits are scaled before use, because nothing here plans at 100 %: every MotionPlanRequest carries
max_velocity_scaling_factor / max_acceleration_scaling_factor. The scaling used is therefore the *largest*
any task in source/rv8crl_tasks/config asks for - the fastest motion this repository can actually command - not
joint_limits.yaml's own default_*_scaling_factor, which is only the fallback for a request that sets
neither and is five times smaller. Deriving at the smaller number produced limits the tasks could exceed.
Raising the scaling in a task config, or the limits in joint_limits.yaml, invalidates this output.
"""
import argparse
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parent.parent
ARM_JOINTS = [f"rv8crl_joint_{i}" for i in range(1, 7)]
GRAVITY = 9.80665


def rot(axis, q):
    """Rotation of q about a unit axis (Rodrigues)."""
    k = np.asarray(axis, float)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(q) * K + (1 - np.cos(q)) * (K @ K)


def parse_urdf(text):
    """Return (links, joints) as plain dicts keyed by name."""
    root = ET.fromstring(text)
    links = {}
    for el in root.findall("link"):
        inertial = el.find("inertial")
        if inertial is None:
            links[el.get("name")] = None
            continue
        origin = inertial.find("origin")
        com = np.array([float(v) for v in (origin.get("xyz") if origin is not None else "0 0 0").split()])
        i = inertial.find("inertia")
        g = lambda k: float(i.get(k))  # noqa: E731
        links[el.get("name")] = {
            "mass": float(inertial.find("mass").get("value")),
            "com": com,
            "inertia": np.array([[g("ixx"), g("ixy"), g("ixz")],
                                 [g("ixy"), g("iyy"), g("iyz")],
                                 [g("ixz"), g("iyz"), g("izz")]]),
        }
    joints = {}
    for el in root.findall("joint"):
        origin = el.find("origin")
        axis = el.find("axis")
        limit = el.find("limit")
        joints[el.get("name")] = {
            "type": el.get("type"),
            "parent": el.find("parent").get("link"),
            "child": el.find("child").get("link"),
            "xyz": np.array([float(v) for v in (origin.get("xyz") if origin is not None else "0 0 0").split()]),
            "rpy": np.array([float(v) for v in (origin.get("rpy") if origin is not None else "0 0 0").split()]),
            "axis": np.array([float(v) for v in (axis.get("xyz") if axis is not None else "1 0 0").split()]),
            "velocity": float(limit.get("velocity")) if limit is not None else 0.0,
        }
    return links, joints


def rpy_to_mat(rpy):
    r, p, y = rpy
    return rot([0, 0, 1], y) @ rot([0, 1, 0], p) @ rot([1, 0, 0], r)


def lump(bodies):
    """Combine (mass, com, inertia about com) bodies expressed in one frame into a single body."""
    mass = sum(b["mass"] for b in bodies)
    if mass == 0.0:
        return {"mass": 0.0, "com": np.zeros(3), "inertia": np.zeros((3, 3))}
    com = sum(b["mass"] * b["com"] for b in bodies) / mass
    inertia = np.zeros((3, 3))
    for b in bodies:  # parallel axis, about the combined com
        d = b["com"] - com
        inertia += b["inertia"] + b["mass"] * (float(d @ d) * np.eye(3) - np.outer(d, d))
    return {"mass": mass, "com": com, "inertia": inertia}


def distal_body(links, joints, root_link, payload_mass, payload_xyz):
    """Everything rigidly attached at or below root_link, in root_link's frame, plus the payload."""
    bodies = []
    stack = [(root_link, np.zeros(3), np.eye(3))]
    while stack:
        name, p, R = stack.pop()
        b = links.get(name)
        if b is not None:
            bodies.append({"mass": b["mass"], "com": p + R @ b["com"], "inertia": R @ b["inertia"] @ R.T})
        for jname, j in joints.items():
            if j["parent"] == name and jname not in ARM_JOINTS:
                # Revolute gripper joints are taken at zero: the nine 2F-85 links are 2 % of the arm mass,
                # and their travel moves the combined com by under a centimetre.
                stack.append((j["child"], p + R @ j["xyz"], R @ rpy_to_mat(j["rpy"])))
    if payload_mass > 0.0:
        bodies.append({"mass": payload_mass, "com": np.asarray(payload_xyz, float), "inertia": np.zeros((3, 3))})
    return lump(bodies)


def rnea(chain, q, qd, qdd):
    """Torques for one configuration. chain[i] = (axis, origin p_i, body of link i), i = 0..5."""
    n = len(chain)
    R = [rot(chain[i][0], q[i]) for i in range(n)]  # frame i expressed in frame i-1
    w = np.zeros(3)
    wd = np.zeros(3)
    a = np.array([0.0, 0.0, GRAVITY])  # base acceleration = -g, so gravity falls out of the recursion
    F, N = [], []
    for i in range(n):
        axis, p, body = chain[i]
        Rt = R[i].T
        a = Rt @ (a + np.cross(wd, p) + np.cross(w, np.cross(w, p)))
        wd = Rt @ wd + np.cross(Rt @ w, axis * qd[i]) + axis * qdd[i]
        w = Rt @ w + axis * qd[i]
        c = body["com"]
        a_c = a + np.cross(wd, c) + np.cross(w, np.cross(w, c))
        F.append(body["mass"] * a_c)
        N.append(body["inertia"] @ wd + np.cross(w, body["inertia"] @ w))
    f = np.zeros(3)
    nm = np.zeros(3)
    tau = np.zeros(n)
    for i in range(n - 1, -1, -1):
        axis, p, body = chain[i]
        if i + 1 < n:
            f_next = R[i + 1] @ f
            nm = N[i] + R[i + 1] @ nm + np.cross(body["com"], F[i]) + np.cross(chain[i + 1][1], f_next)
            f = f_next + F[i]
        else:
            nm = N[i] + np.cross(body["com"], F[i])
            f = F[i]
        tau[i] = nm @ axis
    return tau


def task_scaling(config_dir):
    """The largest velocity/acceleration scaling any task config asks for, and where it came from.

    source/rv8crl_tasks/config/*.yaml is what motion.py puts into every MotionPlanRequest, so it - not
    joint_limits.yaml's default_*_scaling_factor - is the speed the arm is actually driven at.
    """
    vs = as_ = None
    seen = []
    for path in sorted(Path(config_dir).glob("*.yaml")):
        cfg = yaml.safe_load(path.read_text()) or {}
        v, a = cfg.get("velocity_scaling"), cfg.get("acceleration_scaling")
        if v is None and a is None:
            continue
        seen.append(path.name)
        vs = v if vs is None else max(vs, v)
        as_ = a if as_ is None else max(as_, a)
    return vs, as_, ", ".join(seen) if seen else "none found"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--urdf", type=Path, default=ROOT / "source/rv8crl_description/urdf/rv8crl.urdf.xacro")
    ap.add_argument("--out", type=Path, default=ROOT / "source/rv8crl_description/config/effort_limits.yaml")
    ap.add_argument("--payload", type=float, default=0.2, help="carried part mass (kg)")
    ap.add_argument("--tcp", type=float, default=0.1208, help="payload distance along the flange z axis (m)")
    ap.add_argument("--samples", type=int, default=20000)
    ap.add_argument("--limits", type=Path, default=ROOT / "source/rv8crl_moveit_config/config/joint_limits.yaml",
                    help="MoveIt joint limits; the velocities and accelerations that can be commanded")
    ap.add_argument("--task-config", type=Path, default=ROOT / "source/rv8crl_tasks/config",
                    help="task configs whose velocity_scaling/acceleration_scaling set the derivation basis")
    ap.add_argument("--velocity-scaling", type=float, default=None,
                    help="override the scaling taken from --task-config")
    ap.add_argument("--acceleration-scaling", type=float, default=None,
                    help="override the scaling taken from --task-config")
    ap.add_argument("--margin", type=float, default=2.0, help="effort limit = margin x worst-case torque")
    ap.add_argument("--floor", type=float, default=10.0,
                    help="minimum effort limit (Nm); covers contact transients the sampling cannot see")
    ap.add_argument("--seed", type=int, default=0)
    args = ap.parse_args()

    urdf = subprocess.run(["xacro", str(args.urdf)], check=True, capture_output=True, text=True).stdout
    links, joints = parse_urdf(urdf)
    missing = [j for j in ARM_JOINTS if j not in joints]
    if missing:
        sys.exit(f"{args.urdf}: arm joints not found: {missing}")

    chain = []
    for idx, name in enumerate(ARM_JOINTS):
        j = joints[name]
        if np.any(j["rpy"] != 0.0):
            sys.exit(f"{name}: non-zero rpy is not handled; the RV-8CRL chain is axis-aligned")
        if idx == len(ARM_JOINTS) - 1:
            body = distal_body(links, joints, j["child"], args.payload, [0.0, 0.0, args.tcp])
        else:
            body = links[j["child"]]
        chain.append((j["axis"] / np.linalg.norm(j["axis"]), j["xyz"], body))

    # Travel comes from the URDF; the speeds that can actually be commanded come from MoveIt's limits.
    root = ET.fromstring(urdf)
    lim = {el.get("name"): el.find("limit") for el in root.findall("joint") if el.find("limit") is not None}
    lo = np.array([float(lim[j].get("lower")) for j in ARM_JOINTS])
    hi = np.array([float(lim[j].get("upper")) for j in ARM_JOINTS])

    limits = yaml.safe_load(args.limits.read_text())
    moveit = limits["joint_limits"]
    # The acceleration limits in that file are upstream placeholders, not Mitsubishi data (it says so), and
    # taking them at face value gives ~2900 Nm on J2 - an order of magnitude more than this arm class can
    # produce. What the repository actually plans with is those limits times the scaling factor each task
    # requests, so scale before deriving, and record the factor used.
    task_vs, task_as, basis = task_scaling(args.task_config)
    vs = args.velocity_scaling if args.velocity_scaling is not None else task_vs
    as_ = args.acceleration_scaling if args.acceleration_scaling is not None else task_as
    if vs is None or as_ is None:
        sys.exit(f"{args.task_config}: no velocity_scaling/acceleration_scaling found; "
                 "pass --velocity-scaling and --acceleration-scaling explicitly")
    if args.velocity_scaling is not None or args.acceleration_scaling is not None:
        basis = "command line"
    print(f"deriving at velocity x {vs}, acceleration x {as_} (from {basis})")
    vmax = np.array([moveit[j]["max_velocity"] for j in ARM_JOINTS]) * vs
    amax = np.array([moveit[j]["max_acceleration"] for j in ARM_JOINTS]) * as_
    urdf_vmax = np.array([float(lim[j].get("velocity")) for j in ARM_JOINTS])
    if np.any(vmax > urdf_vmax + 1e-9):
        sys.exit(f"{args.limits}: max_velocity exceeds the URDF limit for "
                 f"{[ARM_JOINTS[i] for i in np.nonzero(vmax > urdf_vmax + 1e-9)[0]]}")

    rng = np.random.default_rng(args.seed)

    worst = np.zeros(6)
    worst_q = [None] * 6
    for _ in range(args.samples):
        q = rng.uniform(lo, hi)
        qd = vmax * rng.choice([-1.0, 1.0], size=6)
        qdd = amax * rng.choice([-1.0, 1.0], size=6)
        tau = np.abs(rnea(chain, q, qd, qdd))
        for i in range(6):
            if tau[i] > worst[i]:
                worst[i] = tau[i]
                worst_q[i] = q.copy()

    static = np.zeros(6)
    for _ in range(args.samples):
        q = rng.uniform(lo, hi)
        static = np.maximum(static, np.abs(rnea(chain, q, np.zeros(6), np.zeros(6))))

    effort = np.maximum(args.margin * worst, args.floor)

    total = sum(b["mass"] for b in links.values() if b)
    print(f"model total mass {total:.2f} kg (+ {args.payload} kg payload at {args.tcp} m)")
    print(f"{'joint':18s} {'gravity only':>13s} {'worst case':>11s} {'effort limit':>13s}")
    for i, name in enumerate(ARM_JOINTS):
        floored = "  (floor)" if effort[i] > args.margin * worst[i] else ""
        print(f"{name:18s} {static[i]:10.1f} Nm {worst[i]:8.1f} Nm {effort[i]:10.1f} Nm{floored}")

    args.out.write_text(
        "# Generated by tools/joint_torques.py - DO NOT EDIT BY HAND.\n"
        "#\n"
        "# Per-joint effort limits for the Gazebo model (sim:=gz). Mitsubishi does not publish RV-8CRL joint\n"
        "# torques, so these are DERIVED, not datasheet values: recursive Newton-Euler over the URDF's own\n"
        "# inertials, worst case over the reachable workspace, times a safety factor. They exist so the arm\n"
        "# can hold itself up under gravity in simulation; they are not a claim about the real robot.\n"
        f"# margin: {args.margin} x worst case, floor {args.floor} Nm   payload: {args.payload} kg at {args.tcp} m\n"
        f"# velocities and accelerations: {args.limits.name}, scaled by {vs} and {as_}\n"
        f"#   scaling basis: {basis} - the fastest motion any task here commands\n"
        f"# samples: {args.samples}  seed: {args.seed}\n"
        "effort:\n"
        + "".join(f"  {name}: {effort[i]:.1f}\n" for i, name in enumerate(ARM_JOINTS))
        + "gravity_only_nm:\n"
        + "".join(f"  {name}: {static[i]:.1f}\n" for i, name in enumerate(ARM_JOINTS))
    )
    print(f"wrote {args.out}")


if __name__ == "__main__":
    main()
