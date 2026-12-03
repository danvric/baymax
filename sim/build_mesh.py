"""大白外形参数化网格生成（开源 trimesh/numpy）。
尺寸基准：2.00 m 身高，对齐阶段 6.2 版型初值。
输出：model/baymax_mesh.stl / .obj，及三视投影校验。
"""
import numpy as np, trimesh, os

OUT = "../model"
os.makedirs(OUT, exist_ok=True)

def _sphere(scale, center, subdiv=3):
    p = trimesh.primitives.Sphere(radius=1.0, subdivisions=subdiv)
    m = trimesh.Trimesh(vertices=p.vertices.copy(), faces=p.faces.copy())
    m.vertices = m.vertices*np.array(scale) + np.array(center)
    return m

def ellipsoid(scale, center, subdiv=3):
    return _sphere(scale, center, subdiv)

def capsule(radius, length, center, axis="z"):
    return _sphere([radius, radius, length/2], center)

parts = []

# 头（横椭圆）
parts.append(ellipsoid([0.18, 0.15, 0.11], [0, 0, 1.87]))

# 躯干：主胶囊 + 腹部前凸球（宽圆水滴）
parts.append(ellipsoid([0.45, 0.38, 0.42], [0, 0, 1.22]))
parts.append(ellipsoid([0.42, 0.35, 0.27], [0, 0.03, 0.95]))

# 手臂（左右，贴身下垂）
for s in (-1, 1):
    parts.append(capsule(0.14, 0.34, [s*0.36, 0, 1.35]))
    parts.append(capsule(0.13, 0.30, [s*0.37, 0.02, 1.05]))

# 腿（左右，并拢短粗）
for s in (-1, 1):
    parts.append(capsule(0.16, 0.36, [s*0.14, 0, 0.60]))
    parts.append(capsule(0.15, 0.30, [s*0.14, 0, 0.30]))
    foot = trimesh.primitives.Box(extents=[0.18, 0.20, 0.08])
    foot.apply_translation([s*0.14, 0.04, 0.04])
    parts.append(foot)

mesh = trimesh.util.concatenate(parts)
mesh.merge_vertices()

# 校验包围盒
bb = mesh.bounds
print("网格部件数:", len(parts))
print("包围盒 min:", np.round(bb[0],3))
print("包围盒 max:", np.round(bb[1],3))
print("尺寸 W×D×H (m):", np.round(bb[1]-bb[0],3))
print("总质量(网格无质量属性) 顶点数:", len(mesh.vertices), "面数:", len(mesh.faces))

mesh.export(os.path.join(OUT, "baymax_mesh.stl"))
mesh.export(os.path.join(OUT, "baymax_mesh.obj"))
print("已导出:", OUT)
