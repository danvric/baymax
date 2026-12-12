from __future__ import annotations

import numpy as np
import pytest

from sim.build_implicit import build_mesh as build_implicit_mesh
from sim.build_mesh import build_mesh as build_coarse_mesh


def test_implicit_mesh_is_single_watertight_2m_envelope() -> None:
    mesh = build_implicit_mesh(resolution=(48, 40, 64))
    dimensions = mesh.extents
    assert mesh.is_watertight
    assert mesh.is_winding_consistent
    assert len(mesh.split(only_watertight=False)) == 1
    assert np.isfinite(mesh.vertices).all()
    assert 0.90 <= dimensions[0] <= 1.10
    assert 0.74 <= dimensions[1] <= 0.90
    assert 1.95 <= dimensions[2] <= 2.05
    assert (mesh.area_faces > 1e-10).all()


def test_coarse_mesh_is_created_and_has_target_height() -> None:
    mesh = build_coarse_mesh()
    assert len(mesh.vertices) > 1000
    assert np.isfinite(mesh.vertices).all()
    assert mesh.extents[2] == pytest.approx(2.0, abs=1e-6)
