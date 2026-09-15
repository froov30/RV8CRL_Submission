#!/usr/bin/env python3
"""Workspace, manipulability and singularity analysis; join with planning results (metric M16).

  python3 rv8crl_bench/scripts/workspace_analysis.py --results results/<run> --seed 0

* Samples 100,000 joint vectors within limits and computes the TCP geometric Jacobian J (6x6, base frame).
  Reported per state: Yoshikawa manipulability w = sqrt(det(J J^T)) = |det J| and the smallest singular value
  s_min(J). J mixes metres and radians, so both are only comparable within this robot.
* Singular sets of this geometry (docs/ik_derivation.md): wrist q5 = 0; elbow fully stretched
  q3 = -psi = atan2(0.10, 0.47) = 0.2094 rad; shoulder — wrist centre on the J1 axis.
* For every benchmark query goal: s_min and angular distance to each singular set; planning failure rate per
  s_min decile and the share of failures near each singular set vs the share of goals near it.
"""
import argparse
import csv
import glob
from collections import defaultdict
from pathlib import Path

import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory

# Chain from rv8crl_macro.xacro / docs/ik_derivation.md: joint origins (xyz) and axes, all rpy = 0.
ORIGINS = np.array([[0, 0, 0], [0, 0, 0.39], [0, 0, 0.45], [-0.10, 0, 0], [0, 0, 0.47], [0, 0, 0.085]])
AXES = "zyyzyz"
TCP = np.array([0.0, -0.0004, 0.1208])
LOWER = np.radians([-170, -110, 0, -200, -120, -360])
UPPER = np.radians([170, 110, 165, 200, 120, 360])
PSI = np.arctan2(-0.10, 0.47)
NEAR = np.radians(5.0)


def rot(axis, q):
    c, s = np.cos(q), np.sin(q)
    R = np.zeros(q.shape + (3, 3))
    if axis == "z":
        R[..., 0, 0], R[..., 0, 1], R[..., 1, 0], R[..., 1, 1], R[..., 2, 2] = c, -s, s, c, 1
    else:  # y
        R[..., 0, 0], R[..., 0, 2], R[..., 2, 0], R[..., 2, 2], R[..., 1, 1] = c, s, -s, c, 1
    return R


def jacobian(q):
    """Batched forward kinematics and TCP geometric Jacobian. q: (N, 6)."""
    n = q.shape[0]
    R = np.broadcast_to(np.eye(3), (n, 3, 3)).copy()
    p = np.zeros((n, 3))
    origins, axes = [], []
    for j in range(6):
        p = p + R @ ORIGINS[j]
        R = R @ rot(AXES[j], q[:, j])
        origins.append(p.copy())
        axes.append(R[:, :, 2] if AXES[j] == "z" else R[:, :, 1])
    tcp = p + R @ TCP
    J = np.zeros((n, 6, 6))
    for j in range(6):
        J[:, :3, j] = np.cross(axes[j], tcp - origins[j])
        J[:, 3:, j] = axes[j]
    wrist_centre = origins[4]
    return J, tcp, wrist_centre


def singular_distances(q, wrist_centre):
    wrist = np.abs(q[:, 4])
    elbow = np.abs(q[:, 2] + PSI)  # q3 = -psi is the stretched elbow
    shoulder = np.hypot(wrist_centre[:, 0], wrist_centre[:, 1])  # metres from the J1 axis
    return wrist, elbow, shoulder


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--results", type=Path, required=True)
    ap.add_argument("--samples", type=int, default=100000)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--queries", type=Path,
                    default=Path(get_package_share_directory("rv8crl_bench")) / "scenes" / "v1" / "queries.yaml")
    args = ap.parse_args()

    rng = np.random.default_rng(args.seed)
    q = rng.uniform(LOWER, UPPER, size=(args.samples, 6))
    J, tcp, wc = jacobian(q)
    sigma = np.linalg.svd(J, compute_uv=False)
    s_min = sigma[:, -1]
    w = np.abs(np.linalg.det(J))
    wrist, elbow, shoulder = singular_distances(q, wc)

    lines = [f"Workspace sample: {args.samples:,} uniform joint vectors (seed {args.seed}).", "",
             "| Set | Share of samples within 5° (shoulder: 2 cm) | median s_min there | median s_min elsewhere |",
             "|---|---|---|---|"]
    for name, mask in (("wrist (q5 = 0)", wrist < NEAR), ("elbow stretched (q3 = 0.209)", elbow < NEAR),
                       ("shoulder (wrist centre on J1 axis)", shoulder < 0.02)):
        lines.append(f"| {name} | {100 * mask.mean():.2f} % | {np.median(s_min[mask]):.4f} | {np.median(s_min[~mask]):.4f} |")
    lines += ["", f"Median Yoshikawa w = |det J| over the sample: {np.median(w):.4f}; "
                  f"10th percentile of s_min: {np.percentile(s_min, 10):.4f}.", ""]

    # Plot: workspace slice coloured by s_min.
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    r = np.hypot(tcp[:, 0], tcp[:, 1])
    fig, ax = plt.subplots(figsize=(6.5, 5))
    hb = ax.hexbin(r, tcp[:, 2], C=s_min, gridsize=60, reduce_C_function=np.median, cmap="viridis")
    fig.colorbar(hb, label="median smallest singular value of J")
    ax.set_xlabel("horizontal TCP distance from J1 axis (m)")
    ax.set_ylabel("TCP height (m)")
    ax.set_title("RV-8CRL reachable workspace (uniform joint sample)")
    fig.tight_layout()
    fig.savefig(args.results / "workspace.png", dpi=130)

    # Join with planning results.
    queries = {x["id"]: x for x in yaml.safe_load(args.queries.read_text())["queries"]}
    ids = sorted(queries)
    gq = np.array([queries[i]["goal_joints"] for i in ids])
    Jg, _, wcg = jacobian(gq)
    goal_smin = dict(zip(ids, np.linalg.svd(Jg, compute_uv=False)[:, -1]))
    gw, ge, gs = singular_distances(gq, wcg)
    near_wrist = dict(zip(ids, gw < NEAR))
    near_elbow = dict(zip(ids, ge < NEAR))
    near_shoulder = dict(zip(ids, gs < 0.02))

    rows = []
    for f in sorted(glob.glob(str(args.results / "plan_*.csv"))):
        rows += [r for r in csv.DictReader(open(f)) if "+fine" not in r["planner"]]
    with (args.results / "manipulability.csv").open("w", newline="") as out:
        wr = csv.writer(out)
        wr.writerow(["query_id", "tier", "goal_s_min", "near_wrist", "near_elbow", "near_shoulder"])
        for i in ids:
            wr.writerow([i, queries[i]["tier"], f"{goal_smin[i]:.6f}", int(near_wrist[i]), int(near_elbow[i]),
                         int(near_shoulder[i])])
    if rows:
        edges = np.percentile(list(goal_smin.values()), np.linspace(0, 100, 11))
        per_decile = defaultdict(lambda: [0, 0])
        for r in rows:
            d = min(int(np.searchsorted(edges, goal_smin[r["query_id"]], side="right")) - 1, 9)
            per_decile[d][0] += r["success"] != "1"
            per_decile[d][1] += 1
        lines += [f"Planning calls joined: {len(rows):,} (all planners, default configuration).", "",
                  "| Goal s_min decile | s_min range | Failure rate % | Calls |", "|---|---|---|---|"]
        for d in range(10):
            fails, n = per_decile[d]
            lines.append(f"| {d + 1} | {edges[d]:.3f}–{edges[d + 1]:.3f} | {100 * fails / max(n, 1):.1f} | {n} |")
        failures = [r for r in rows if r["success"] != "1"]
        lines += ["", "| Goal near | Share of failed calls % | Share of all calls % | Queries |", "|---|---|---|---|"]
        for name, near in (("wrist singularity (|q5| < 5°)", near_wrist), ("stretched elbow (5°)", near_elbow),
                           ("J1 axis (2 cm)", near_shoulder)):
            lines.append(f"| {name} | {100 * np.mean([near[r['query_id']] for r in failures]):.1f} | "
                         f"{100 * np.mean([near[r['query_id']] for r in rows]):.1f} | {sum(near.values())} |")
        tiers = defaultdict(list)
        for i in ids:
            tiers[queries[i]["tier"]].append(goal_smin[i])
        lines += ["", "Median goal s_min by tier: " + ", ".join(f"{t} {np.median(v):.3f}" for t, v in sorted(tiers.items())) +
                  ". Tier and manipulability are correlated, so the decile table above does not separate their effects."]
    lines += ["", "![workspace](workspace.png)"]
    (args.results / "manipulability.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
