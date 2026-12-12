"""Generate a single fused, closed Baymax envelope using an implicit field.

The mesh is a visual/packaging envelope only; it is not a pressure-skin FEM model.
Run from any working directory: python sim/build_implicit.py.
"""
from __future__ import annotations

from pathlib import Path

import numpy as np
import trimesh
from skimage import measure

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "model"

# (centre xyz, semi-axes xyz). These are engineering proportions, not a
# photogrammetrically verified Disney asset.
SOURCES = [
    ([0.0, 0.0, 1.88], [0.247, 0.208, 0.1667]),  # head: ~356 x 300 x 220 mm at iso-level
    ([0.0, 0.0, 1.70], [0.17, 0.16, 0.20]),      # short head/torso transition
    ([0.0, 0.0, 1.20], [0.68, 0.56, 0.56]),      # torso envelope
    ([0.0, 0.03, 0.95], [0.42, 0.35, 0.27]),     # abdomen
    ([0.0, 0.0, 0.72], [0.30, 0.25, 0.23]),      # pelvis bridge
    ([0.36, 0.0, 1.35], [0.14, 0.14, 0.17]),
    ([-0.36, 0.0, 1.35], [0.14, 0.14, 0.17]),
    ([0.37, 0.02, 1.05], [0.13, 0.13, 0.15]),
    ([-0.37, 0.02, 1.05], [0.13, 0.13, 0.15]),
    ([0.14, 0.0, 0.60], [0.16, 0.16, 0.18]),
    ([-0.14, 0.0, 0.60], [0.16, 0.16, 0.18]),
    ([0.14, 0.04, 0.34], [0.15, 0.15, 0.18]),
    ([-0.14, 0.04, 0.34], [0.15, 0.15, 0.18]),
    ([0.14, 0.04, 0.17], [0.12, 0.12, 0.18]),
    ([-0.14, 0.04, 0.17], [0.12, 0.12, 0.18]),
    ([0.14, 0.04, 0.04], [0.208, 0.153, 0.056]),
    ([-0.14, 0.04, 0.04], [0.208, 0.153, 0.056]),
]


def build_mesh(resolution: tuple[int, int, int] = (112, 96, 144)) -> trimesh.Trimesh:
    """Build the fused surface and map marching-cubes vertices to metres."""
    nx, ny, nz = resolution
    xs = np.linspace(-0.80, 0.80, nx, dtype=np.float32)
    ys = np.linspace(-0.70, 0.70, ny, dtype=np.float32)
    zs = np.linspace(-0.12, 2.12, nz, dtype=np.float32)
    X, Y, Z = np.meshgrid(xs, ys, zs, indexing="ij")
    field = np.zeros(resolution, dtype=np.float32)

    for centre, axes in SOURCES:
        cx, cy, cz = centre
        ax, ay, az = axes
        distance = np.sqrt(
            ((X - cx) / ax) ** 2
            + ((Y - cy) / ay) ** 2
            + ((Z - cz) / az) ** 2
        )
        field += np.maximum(1.0 - distance, 0.0)

    level = 0.28
    if not (field.min() < level < field.max()):
        raise RuntimeError("Implicit field does not cross the extraction level")

    vertices, faces, _, _ = measure.marching_cubes(
        field,
        level=level,
        spacing=(float(xs[1] - xs[0]), float(ys[1] - ys[0]), float(zs[1] - zs[0])),
    )
    # marching_cubes vertices are in voxel coordinates multiplied by spacing;
    # translate to world coordinates. Do not cast to int (that quantizes and
    # degenerates the triangles).
    vertices += np.array([xs[0], ys[0], zs[0]], dtype=np.float32)

    mesh = trimesh.Trimesh(vertices=vertices, faces=faces, process=True)
    mesh.remove_unreferenced_vertices()
    mesh.fix_normals()
    components = mesh.split(only_watertight=False)
    if len(components) != 1:
        raise RuntimeError(f"Generated envelope contains {len(components)} disconnected components")
    if not mesh.is_watertight:
        raise RuntimeError("Expected a watertight implicit envelope")
    return mesh


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    mesh = build_mesh()
    bounds = mesh.bounds
    dimensions = bounds[1] - bounds[0]
    print(f"vertices: {len(mesh.vertices):,}; faces: {len(mesh.faces):,}")
    print(f"watertight: {mesh.is_watertight}; winding consistent: {mesh.is_winding_consistent}")
    print("bounds min:", np.round(bounds[0], 4))
    print("bounds max:", np.round(bounds[1], 4))
    print("dimensions W x D x H (m):", np.round(dimensions, 4))
    if not (1.95 <= dimensions[2] <= 2.05):
        raise RuntimeError(f"Expected a ~2 m envelope, got {dimensions[2]:.3f} m")
    mesh.export(OUT / "baymax_implicit.stl")
    mesh.export(OUT / "baymax_implicit.obj")
    print("exported:", OUT / "baymax_implicit.stl", "and", OUT / "baymax_implicit.obj")


if __name__ == "__main__":
    main()
