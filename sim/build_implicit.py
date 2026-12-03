"""大白外形隐式融合网格（metaball + marching cubes，开源）。
各体块写成椭球标量场叠加，提取单一连续等值面，消除拼合接缝。
"""
import numpy as np, trimesh, os
from skimage import measure

OUT = "../model"
os.makedirs(OUT, exist_ok=True)

# (中心 xyz, 半轴 xyz)
sources = [
    ([0, 0, 1.70],        [0.18, 0.15, 0.14]),  # 头
    ([0, 0, 1.20],        [0.45, 0.38, 0.45]),  # 躯干主
    ([0, 0.03, 0.95],     [0.42, 0.35, 0.27]),  # 腹
    ([ 0.36, 0, 1.35],    [0.14, 0.14, 0.17]),  # 右上臂
    ([-0.36, 0, 1.35],    [0.14, 0.14, 0.17]),
    ([ 0.37, 0.02, 1.05], [0.13, 0.13, 0.15]),  # 右前臂
    ([-0.37, 0.02, 1.05], [0.13, 0.13, 0.15]),
    ([ 0.14, 0, 0.60],    [0.16, 0.16, 0.18]),  # 右大腿
    ([-0.14, 0, 0.60],    [0.16, 0.16, 0.18]),
    ([ 0.14, 0, 0.30],    [0.15, 0.15, 0.15]),  # 右小腿
    ([-0.14, 0, 0.30],    [0.15, 0.15, 0.15]),
    ([ 0.14, 0.04, 0.04], [0.09, 0.10, 0.04]),  # 右足
    ([-0.14, 0.04, 0.04], [0.09, 0.10, 0.04]),
]

nx, ny, nz = 96, 80, 110
xs = np.linspace(-0.55, 0.55, nx)
ys = np.linspace(-0.42, 0.42, ny)
zs = np.linspace(0.0, 2.0, nz)
X, Y, Z = np.meshgrid(xs, ys, zs, indexing="ij")

F = np.zeros_like(X)
for c, a in sources:
    d = np.sqrt(((X-c[0])/a[0])**2 + ((Y-c[1])/a[1])**2 + ((Z-c[2])/a[2])**2)
    F += np.clip(1.0 - d, 0.0, None)

LEVEL = 0.28
verts, faces, _, _ = measure.marching_cubes(F, level=LEVEL)
verts[:, 0] = xs[verts[:, 0].astype(int)]
verts[:, 1] = ys[verts[:, 1].astype(int)]
verts[:, 2] = zs[verts[:, 2].astype(int)]

mesh = trimesh.Trimesh(vertices=verts, faces=faces)
mesh.merge_vertices()

bb = mesh.bounds
print("体块数:", len(sources), " 顶点:", len(mesh.vertices), " 面:", len(mesh.faces))
print("watertight:", mesh.is_watertight)
print("尺寸 W×D×H (m):", np.round(bb[1]-bb[0], 3))
mesh.export(os.path.join(OUT, "baymax_implicit.stl"))
mesh.export(os.path.join(OUT, "baymax_implicit.obj"))
print("已导出 implicit 网格")
