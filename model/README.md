# Model assets

- `baymax_mesh.obj/.stl`: coarse assembly of closed primitives; useful for construction reference, not one fused skin surface.
- `baymax_implicit.obj/.stl`: one connected, watertight implicit envelope produced by `python sim/build_implicit.py`.
- `baymax_implicit_views.png`: front/side/top orthographic projection produced by `python sim/view_mesh.py`.

All dimensions are engineering envelope targets in metres. The implicit mesh is not a scan of a Disney/Pixar production asset, not a production-ready inflatable pattern, and not a structural/FEM model. The MuJoCo model uses this mesh for visual appearance only; collision geometry remains in the articulated rigid-body model.
