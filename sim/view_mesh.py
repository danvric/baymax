"""Generate orthographic front/side/top projections of a mesh."""
from __future__ import annotations

import argparse
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parents[1]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, default=ROOT / "model" / "baymax_implicit.obj")
    parser.add_argument("--output", type=Path, default=ROOT / "model" / "baymax_implicit_views.png")
    args = parser.parse_args()

    source = args.input if args.input.is_absolute() else (Path.cwd() / args.input).resolve()
    output = args.output if args.output.is_absolute() else (Path.cwd() / args.output).resolve()
    if not source.is_file():
        raise FileNotFoundError(f"Mesh not found: {source}. Run sim/build_implicit.py first.")

    loaded = trimesh.load(source, force="mesh", process=True)
    vertices = np.asarray(loaded.vertices)
    faces = np.asarray(loaded.faces)
    if vertices.ndim != 2 or vertices.shape[1] != 3 or len(vertices) == 0:
        raise ValueError(f"Invalid mesh data in {source}")

    fig, axes = plt.subplots(1, 3, figsize=(12, 7))
    projections = [
        (0, 2, "Front (X-Z)"),
        (1, 2, "Side (Y-Z)"),
        (0, 1, "Top (X-Y)"),
    ]
    for ax, (horizontal, vertical, title) in zip(axes, projections):
        polygons = vertices[faces][:, :, [horizontal, vertical]]
        collection = PolyCollection(polygons, facecolors="#f3f3f3", edgecolors="none", closed=True)
        ax.add_collection(collection)
        projected = vertices[:, [horizontal, vertical]]
        ax.set_xlim(float(projected[:, 0].min()) - 0.03, float(projected[:, 0].max()) + 0.03)
        ax.set_ylim(float(projected[:, 1].min()) - 0.03, float(projected[:, 1].max()) + 0.03)
        ax.set_title(title)
        ax.set_aspect("equal", adjustable="box")
        ax.grid(True, linewidth=0.3, alpha=0.4)
        ax.set_xlabel("m")
        ax.set_ylabel("m")
    fig.suptitle(f"{source.name} | watertight={loaded.is_watertight}")
    fig.tight_layout()
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=160)
    plt.close(fig)
    print(f"saved: {output}")
    print("bounds:", np.round(loaded.bounds, 4))
    print("dimensions W x D x H (m):", np.round(loaded.extents, 4))
    print("watertight:", loaded.is_watertight)


if __name__ == "__main__":
    main()
