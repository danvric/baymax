# 仿真工程（MuJoCo）

15 DOF 双足人形模型 + 校验/载荷/控制基线脚本。全部为 CPU 可跑，无需显卡。

## 目录

```
sim/
├── baymax.xml            position 伺服版模型（主模型）
├── baymax_torque.xml     motor 力矩执行器版（髋/膝 ±180 Nm）
├── inspect.py            模型校验入口
├── stand.py              直立位形关节静态重力矩
├── stand_balance.py      基础 P 反馈站立（会翻倒）
├── controller_stand.py   踝-髋策略基线（会翻倒）
├── torque_pd.py          力矩 PD 持角框架
├── build_mesh.py         拼合粗坯网格生成
├── build_implicit.py     metaball + marching cubes 隐式融合
├── view_mesh.py          三视投影校验
└── mesh_preview.png      外形-骨架包裹渲染
```

> 模型 XML 通过 `file="../model/baymax_implicit.obj"` 引用 `model/` 下的网格，不重复存放。**必须在 `sim/` 目录下运行脚本**，否则网格路径解析失败。

## 运行

```bash
cd sim
python3 inspect.py      # 校验：15 DOF / 34.2 kg / CoM 0.623 m
python3 stand.py        # 静态载荷：髋膝 165-179 Nm
```

根目录 `make check` / `make stand` 已封装这两条命令。

## 模型结构

18 个 body（含 world），17 个有效连杆，15 个执行器：

- 浮动基 `pelvis`（freejoint）
- `head_yaw` ×1
- 双臂：`sh_pitch` / `sh_roll` / `elbow` ×2 = 6
- 双腿：`hip_pitch` / `hip_roll` / `knee` / `ankle` ×2 = 8

合计 1 + 6 + 8 = 15 DOF。

## 当前结论（脚本已验证）

- 无控静置 → 侧翻滑出
- 加大足底 + 摩擦 + 下腹配重 + P 反馈 → 仍翻倒
- 力矩执行器加 `gear` 放大再手写 PD → NaN 爆炸

**结论：必须上 MPC/WBC 或学习策略。** 详见 `../docs/09`、`../docs/16`。

## 待办

- 裁剪 MuJoCo Menagerie 规范模型（Cassie / Unitree G1 / Booster T1）到 15 DOF，对齐质量与尺寸 → 作为控制开发基线
