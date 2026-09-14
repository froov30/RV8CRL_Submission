#!/usr/bin/env python3
"""Derive per-link mass, COM and inertia for the RV-8CRL from its visual meshes.

Assumption: uniform density, scaled so the arm totals the datasheet mass.
Mitsubishi Electric RV-8CRL-D specification: mass 41 kg
(https://www.mitsubishielectric.com/fa/products/faspec/detail.page?kisyu=/robot&formNm=RV-8CRL-D&lang=2&category=ex&id=spec,
retrieved 2026-09-15). Real links are castings with motors inside, so the COM
and inertia are approximations; see docs/limitations.md.

Meshes that are not watertight have no well-defined volume; their convex hull
is used instead and the method is recorded in the output.
"""
import argparse
from pathlib import Path

import numpy as np
import trimesh
import yaml

ARM_MASS_KG = 41.0
LINKS = ["base", "shoulder", "upper_arm", "elbow", "forearm", "wrist", "hand_flange"]


def solid(mesh: trimesh.Trimesh):
    if mesh.is_watertight and mesh.is_winding_consistent and mesh.volume > 0:
        return mesh, "mesh"
    return mesh.convex_hull, "convex_hull"


def main():
    root = Path(__file__).resolve().parents[1] / "rv8crl_description"
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--meshes", type=Path, default=root / "meshes" / "visual")
    ap.add_argument("--out", type=Path, default=root / "config" / "inertials.yaml")
    args = ap.parse_args()

    solids = {}
    for link in LINKS:
        solids[link] = solid(trimesh.load(args.meshes / f"{link}.stl", force="mesh"))
    total_volume = sum(s.volume for s, _ in solids.values())
    density = ARM_MASS_KG / total_volume

    out = {
        "arm_mass_kg": ARM_MASS_KG,
        "density_kg_m3": round(float(density), 3),
        "source": "tools/mesh_inertia.py (uniform density scaled to datasheet mass)",
        "links": {},
    }
    for link, (s, method) in solids.items():
        inertia = s.moment_inertia * density  # about COM, link-frame axes
        out["links"][link] = {
            "method": method,
            "mass": round(float(s.volume * density), 6),
            "com": [round(float(c), 6) for c in s.center_mass],
            "ixx": float(inertia[0, 0]), "ixy": float(inertia[0, 1]), "ixz": float(inertia[0, 2]),
            "iyy": float(inertia[1, 1]), "iyz": float(inertia[1, 2]), "izz": float(inertia[2, 2]),
        }
        print(f"{link:12s} {method:12s} m={s.volume * density:7.3f} kg  com={np.round(s.center_mass, 4)}")
    args.out.write_text(yaml.safe_dump(out, sort_keys=False))
    print(f"density {density:.1f} kg/m^3 -> {args.out}")


if __name__ == "__main__":
    main()
