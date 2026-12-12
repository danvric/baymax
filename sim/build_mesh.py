"""Build a coarse, non-fused envelope from reusable primitive solids.

This is a low-detail construction reference. Use build_implicit.py for the
single watertight envelope used by the MuJoCo XML model.
"""
from __future__ import annotations

from pathlib import Path

import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "model"


def ellipsoid(scale: tuple[float, float, float], center: tuple[float, float, float], subdivisions: int = 3) -> trimesh.Trimesh:
    mesh = trimesh.creation.icosphere(subdivisions=subdivisions, radius=1.0)
    mesh.vertices *= np.asarray(scale, dtype=float)
    mesh.apply_translation(center)
    return mesh


def capsule(radius: float, length: float, center: tuple[float, float, float], axis: str = "z") -> trimesh.Trimesh:
    """Create a capsule whose overall end-to-end length equals length."""
    if axis not in {"x", "y", "z"}:
        raise ValueError("axis must be x, y, or z")
    if length <= 0 or radius <= 0:
        raise ValueError("radius and length must be positive")
    cylinder_height = max(0.0, length - 2.0 * radius)
    mesh = trimesh.creation.capsule(height=cylinder_height, radius=radius, count=(16, 24))
    if axis == "x":
        mesh.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [0, 1, 0]))
    elif axis == "y":
        mesh.apply_transform(trimesh.transformations.rotation_matrix(-np.pi / 2, [1, 0, 0]))
    mesh.apply_translation(center)
    return mesh


def build_mesh() -> trimesh.Trimesh:
    parts = [
        ellipsoid((0.18, 0.15, 0.11), (0.0, 0.0, 1.89)),
        ellipsoid((0.45, 0.38, 0.42), (0.0, 0.0, 1.22)),
        ellipsoid((0.42, 0.35, 0.27), (0.0, 0.03, 0.95)),
    ]
    for side in (-1, 1):
        parts.extend([
            capsule(0.14, 0.34, (side * 0.36, 0.0, 1.35)),
            capsule(0.13, 0.30, (side * 0.37, 0.02, 1.05)),
            capsule(0.16, 0.36, (side * 0.14, 0.0, 0.60)),
            capsule(0.15, 0.30, (side * 0.14, 0.0, 0.30)),
        ])
        foot = trimesh.creation.box(extents=(0.30, 0.22, 0.08))
        foot.apply_translation((side * 0.14, 0.04, 0.04))
        parts.append(foot)
    return trimesh.util.concatenate(parts)


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    mesh = build_mesh()
    dimensions = mesh.bounds[1] - mesh.bounds[0]
    components = len(mesh.split(only_watertight=False))
    print(f"parts: {components}; vertices: {len(mesh.vertices):,}; faces: {len(mesh.faces):,}")
    print("connected components:", components, "(expected multiple: primitives are not boolean-unioned)")
    print("dimensions W x D x H (m):", np.round(dimensions, 4))
    mesh.export(OUT / "baymax_mesh.stl")
    mesh.export(OUT / "baymax_mesh.obj")
    print("exported coarse STL/OBJ to", OUT)


if __name__ == "__main__":
    main()
