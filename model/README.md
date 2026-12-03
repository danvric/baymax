# 外形网格

三套参数化生成的网格，用于尺寸校验与后续精修起点。**均非最终定稿，全部非 watertight。**

## 版本

| 文件 | 顶点/面数 | 状态 | 用途 |
|---|---|---|---|
| `baymax_mesh.stl/.obj` | — | 胶囊+盒体拼合粗坯，关节处断层 | 早期尺寸校验 |
| `baymax_implicit.stl/.obj` | 18037 / 48208 | metaball + marching cubes 融合，形体连续 | 外形连续性的验证 |
| `baymax_mesh_v2.stl/.obj` | 同 implicit，已校正 | **2.0 m 校正版**：法线统一、体积有效 | 当前主用版本 |

三视校验图：`baymax_views.png`、`baymax_implicit_views.png`、`baymax_mesh_v2_views.png`。

## 已知缺陷

1. **非 watertight**：无法直接用于 3D 打印、流体/软体仿真或布尔运算
2. **头颈、腰腿连接偏细**：与电影比例有偏差
3. **未做曲面精修**：当前是参数化粗坯，曲面光顺度不足
4. **未做皮瓣分片**：外皮版型（`docs/07` 的分片方案）尚未落到网格上

## 重新生成

```bash
cd ../sim
python3 build_mesh.py      # → ../model/baymax_mesh.*
python3 build_implicit.py  # → ../model/baymax_implicit.*
python3 view_mesh.py       # → ../model/baymax_views.png
```

## 精修路线

需 Blender 或等价无头网格工具：

1. 导入 `baymax_mesh_v2.obj`
2. 按三视图对齐头/肩/腰/腿比例（基准见 `docs/06`）
3. 补洞、光顺、重拓扑至 watertight
4. 按 `docs/07` 的皮瓣方案切分版型
5. 导出 STEP/IGES 供结构设计

详见 `docs/08_外形网格报告.md`。
