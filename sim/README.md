# 仿真工程（MuJoCo）

本目录包含 15 DOF 简化双足模型、模型检查脚本、旧控制基线，以及一个低算力 LIPM 数学原型。

## 目录

```
sim/
├── baymax.xml            position 伺服版模型
├── baymax_torque.xml     motor 力矩执行器版（髋/膝 ±180 Nm）
├── inspect_model.py      模型检查：DOF / 质量 / CoM
├── lipm_balance.py       1D LIPM 低算力数学原型（非实体/全身仿真）
├── stand.py              旧位置伺服失败基线（非静态载荷求解）
├── stand_balance.py      基础 P 反馈旧基线
├── controller_stand.py   踝-髋策略旧基线
├── torque_pd.py          力矩执行器底层 PD 持角框架
├── build_mesh.py         拼合粗坯网格生成
├── build_implicit.py     metaball + marching cubes 隐式融合
└── view_mesh.py          三视投影校验
```

## 两档依赖

- 低资源、无头仿真与控制原型：从仓库根目录安装 `requirements-lite.txt`（仅 MuJoCo Core）。
- 外形网格生成/处理：安装完整 `requirements.txt`，其中包含 trimesh、SciPy、scikit-image 和 matplotlib。

## 运行入口

从仓库根目录运行：

```bash
python sim/inspect_model.py
python sim/lipm_balance.py
python -m unittest discover -s tests -v
```

需要查看旧位置伺服失败现象时，再进入 `sim/`：

```bash
cd sim
python stand.py
```

模型 XML 的网格资源相对路径按仓库目录布局引用。不要从临时复制出来的单个 XML 文件运行，否则可能找不到 `model/` 下的共享 OBJ。

## 重要边界

- 当前模型检查覆盖关节/执行器拓扑、质量与 CoM 基线，不证明动态稳定。
- `lipm_balance.py` 仅为一维解析式 LIPM 示例；不包含 3D 支撑多边形、关节、接触动力学或执行器。
- `stand.py` 是固定关节目标的位置伺服失败基线；它打印的末态伺服力矩不是静态关节重力矩，也不是动态峰值。
- 当前没有任何脚本通过双足站立或步态验收。后续控制开发应先审计关节轴、坐标系和足底接触定义。
