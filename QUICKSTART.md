# QUICKSTART · 操作说明

> 目标：从零把这套东西跑起来，10 分钟内看到结果。所有命令都已在本仓库实测通过。

## 1. 环境要求

| 项 | 要求 | 本次实测环境 |
|---|---|---|
| 系统 | Linux / macOS / Windows+WSL2 | Ubuntu, Linux |
| Python | 3.10+ | 3.12.11 |
| MuJoCo | 4.1.0 | 4.1.0 |
| 内存 | 1 G 够跑静态仿真 | — |
| 显卡 | 不需要（静态仿真纯 CPU） | — |

## 2. 安装

```bash
git clone <仓库地址> baymax-replica
cd baymax-replica
pip install -r requirements.txt
```

或者一步到位：

```bash
make setup
```

> MuJoCo 4.x 已内置渲染后端，不需要再单独装 `mujoco-py` 或 mujoco 二进制包。

## 3. 三条核心命令

### 3.1 校验模型（先跑这个）

```bash
make check
# 等价于：python3 sim/inspect_model.py
```

**正常输出应该长这样：**

```
nq 22 nv 21 nbody 18 njnt 16 nu 15
total mass kg: 34.2
CoM xyz: [0. 0. 0.623]  CoM height z: 0.623
```

三个数字要对上：

- `nu 15` → 15 个执行器 = 15 DOF ✅
- `34.2` → 整机质量 kg ✅
- `0.623` → 质心高度 m ✅

对不上说明模型被改过，去看 `docs/04_仿真建模报告.md` 的原始口径。

### 3.2 站立载荷（核心数据来源）

```bash
make stand
# 等价于：cd sim && python3 stand.py
```

这个脚本让机器人保持直立对称位形，输出每个关节的静态重力矩。

**关键读数：**

| 关节 | 静态力矩 |
|---|---|
| 髋 pitch | ≈ ±165–169 Nm |
| 膝 | ≈ 173–177 Nm |
| 踝 | ≈ -18 ~ +30 Nm |
| 直立对称位形下躯干/头/臂 | ≈ 0（重力被对称结构抵消） |

这几组数直接决定了腿关节的选型档位，是 `docs/10` 和 `docs/17`（BOM）的输入。

> ⚠️ `stand.py` 只算**静态重力矩**。它不模拟动力学，也不判断能不能站住。判断站不站得住要跑到第 4 节。

### 3.3 观察失败现象（理解为什么要 MPC）

```bash
cd sim
python3 stand_balance.py     # 基础 P 反馈
python3 controller_stand.py  # 踝-髋策略基线
```

这两个脚本会**翻倒**。这不是 bug，这是结论：

- `stand_balance.py`：加大足底 + 提高摩擦 + 下腹配重 + P 反馈 → 仍然侧翻
- `controller_stand.py`：踝-髋简单策略 → 短暂维持后失效

**它们存在的意义是证明"比例反馈解不了双足自持站立"**，详见 `docs/09_平衡与运动控制方案.md`。别试图调参救它，方向错了。

## 4. 力矩执行器版本

```bash
cd sim
python3 torque_pd.py
```

用 `baymax_torque.xml`（motor 力矩执行器，髋/膝限幅 ±180 Nm）跑 PD 持角。

⚠️ **已知坑**：如果给 `motor` 加 `gear` 放大再手写 PD，增益会失配导致 NaN 爆掉。`torque_pd.py` 里的写法是绕过这个坑的版本，改参数时注意。

## 5. 外形网格

### 5.1 看现成网格

```bash
# 三视投影校验图（直接打开看图）
open model/baymax_mesh_v2_views.png      # macOS
xdg-open model/baymax_mesh_v2_views.png  # Linux
```

三个版本：

| 文件 | 说明 |
|---|---|
| `model/baymax_mesh.*` | v1 拼合粗坯（胶囊+盒体拼的，关节处有断层） |
| `model/baymax_implicit.*` | 隐式融合版（metaball + marching cubes，18037 顶点 / 48208 面） |
| `model/baymax_mesh_v2.*` | **2.0 m 校正版**：法线统一、体积有效，但**仍非 watertight** |

### 5.2 重新生成网格

```bash
cd sim
python3 build_mesh.py      # 拼合粗坯 → ../model/
python3 build_implicit.py  # 隐式融合 → ../model/
python3 view_mesh.py       # 三视投影图 → ../model/baymax_views.png
```

生成后务必用 `view_mesh.py` 出三视图肉眼校验比例，不要只信顶点数。

## 6. 常见问题

| 现象 | 原因 | 处理 |
|---|---|---|
| `ModuleNotFoundError: mujoco` | 依赖没装 | `pip install -r requirements.txt` |
| `XML Error: mesh file not found` | 工作目录不对 | 脚本必须 `cd sim` 后运行，模型用相对路径引用 `../model/` |
| 仿真几秒后 NaN | 力矩增益过大 / gear 放大 | 见第 4 节的坑，参考 `torque_pd.py` |
| 机器人一开始就倒 | **正常**，当前无平衡控制器 | 见第 3.3 节，这是待解决项不是 bug |
| 网格看起来头细脖子长 | v2 网格未精修 | 已知缺陷，需 Blender 精修（`docs/08`） |

## 7. 从零到"能验证文档结论"的最短路径

```bash
make setup && make test && make check && make stand
```

三条命令，输出对上 `nu 15 / 34.2 / 0.623 / 髋膝 165–179 Nm`，就说明：

- 模型没坏
- `docs/04`、`docs/09`、`docs/10`、`docs/21` 里的数都可信
- 你可以放心往下做 A1（平衡控制）
