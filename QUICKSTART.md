# QUICKSTART · 可复现运行说明

本项目提供可复现的设计文档、MuJoCo 刚体仿真、程序化外形网格和自动化回归测试；另含增加踝 roll 的 17 DOF 实验模型，可复现短时单脚静态支撑。**完整鲁棒站立、连续步行和实体样机均未验收**，不能把仿真结果当作真实硬件能力。

## 1. 环境

- Python 3.10+（推荐 Python 3.12）
- MuJoCo Python 包 4.1.x
- Linux / macOS；Windows 推荐 WSL2 Ubuntu
- 网格生成依赖 NumPy、SciPy、trimesh、scikit-image、Matplotlib
- 不需要 NVIDIA GPU；CI 在 Ubuntu CPU runner 编译和测试模型

## 2. 获取与安装

```bash
git clone https://github.com/danvric/baymax.git
cd baymax

python -m venv .venv
# Linux / macOS / WSL2
source .venv/bin/activate
# Windows PowerShell 使用：.venv\Scripts\Activate.ps1

python -m pip install --upgrade pip
python -m pip install -r requirements-dev.txt
```

只需要运行仿真、不跑测试时，可以安装 `requirements.txt`。开发/复现建议安装 `requirements-dev.txt`。

## 3. 一键验证

在仓库根目录运行：

```bash
make verify
```

它依次执行：
1. 编译并检查两套主模型及 17 DOF 踝 roll 实验模型。
2. 输出当前模型的自由度、质量、质心。
3. 运行 torque actuator 冒烟仿真。
4. 运行几何与 MuJoCo 回归测试。

也可以逐项执行：

```bash
python sim/model_check.py
python sim/torque_pd.py
python sim/lipm_balance.py
python sim/lipm_balance_2d.py
python sim/footstep_planner.py
python sim/swing_trajectory.py
python sim/neutral_stance.py
python sim/torque_balance.py
python sim/com_balance.py --force-y 5.0
python -m pytest -q
```

`sim/stand.py` 仅作为旧版固定关节目标伺服诊断保留；它的末帧 actuator force 不是静力学逆动力学结果，不能用于静态载荷或电机选型。`make verify` 不计算真实静态关节载荷。

两套主模型拓扑为 `nq=22, nv=21, njnt=16, nu=15`；17 DOF 实验模型为 `nq=24, nv=23, njnt=18, nu=17`。三者均使用 6-DoF 浮动根关节，MJCF 质量参数均约 34.2 kg。模型编译与状态测试不代表完整步态。

## 4. 运行诊断控制基线

```bash
python sim/stand_balance.py
python sim/controller_stand.py
```

`stand.py` 是旧版固定关节目标伺服诊断，其末帧 actuator force 不能作为电机静载/峰值数据；`stand_balance.py` 是历史裸 P 反馈对照；`controller_stand.py` 是带角速度阻尼的简化踝-髋位置控制示例。后者的小角度恢复表现由 `perturbation_sweep.py` 与自动化测试验证，但不代表完整安全/鲁棒性验收，也不应直接连接实体电机。

```bash
python sim/torque_pd.py
```

此脚本验证 motor 力矩执行器接口，使用关节 PD 加躯干 pitch/roll 反馈及角速度阻尼。它没有 CoM/ZMP 规划、接触力分配或摩擦锥约束；通过测试不能推出机器人能够行走或在未知地面上稳健站立。

### 4.1 实验性 17 DOF 单脚静态支撑

17 DOF 变体仅在基础 15 DOF 模型上增加左右踝 roll，作为横向足底保持实验，不替代主设计模型。它已提供左右支撑脚各 1 秒持姿、指定短脉冲推力恢复的 MuJoCo 回归；这不是迈步测试，也不代表连续步态。

```bash
make support-17
make test-experimental-17dof
```

直接运行单侧诊断：

```bash
python sim/single_support.py --stance-side L --duration 1.0
python sim/single_support.py --stance-side R --duration 1.0
```

诊断的 PASS 条件包括支撑脚持续接触、摆动脚不触地、CoM 投影不越出单脚支撑多边形、足滑移/根部漂移和姿态误差受限、执行器无饱和。它不验证支撑相切换、原地踏步或行走。

### 4.2 解析步态参考工具（不是机器人步行仿真）

```bash
make check-lipm              # 1D LIPM CoM/ZMP 理想模型
make check-lipm-2d           # 2D LIPM 与矩形支撑域近似
make check-footstep-planner  # 基于捕获点计算下一落脚目标
make check-swing-trajectory  # 采样五次多项式摆腿参考
```

这些工具可复现 CoM/ZMP 理想模型、落脚点几何裁剪及足端参考位置/速度/加速度；它们不调用 MuJoCo 接触动力学、不求关节 IK/力矩，也没有支撑相状态机，不能据此声称已实现迈步或行走。2D 支撑矩形是从 15 DOF 主模型脚底盒体参数手动同步的几何快照，改变 MJCF 时需同步更新参数和测试。

### 4.3 中立姿态与小扰动力矩反馈基线

```bash
make check-neutral-stance  # position 模型 2 s 双足接触保持
make check-torque-balance  # torque 模型 0.25 Nm 小姿态扰动恢复
make check-com-balance     # torque 模型 5 N 短水平推力恢复
```

这些是规定初始姿态和小扰动下的局部仿真回归，不是全身控制器、ZMP/摩擦锥闭环或行走控制。三个脚本在验收条件未满足时返回非零退出码；它们仍不应直接连接实体电机。

## 5. 重建外形网格

从仓库根目录运行：

```bash
make mesh
```

等价于：

```bash
python sim/build_mesh.py
python sim/build_implicit.py
python sim/view_mesh.py
```

生成物：
- `model/baymax_mesh.obj/.stl`：由封闭基础体组成的粗坯拼合网格，未做布尔融合。
- `model/baymax_implicit.obj/.stl`：隐式场提取的单一连通水密外形网格，工程包络高度约 2.0 m。
- `model/baymax_implicit_views.png`：正、侧、顶三视投影。

隐式网格是参数化工程外形，不是电影原始资产的扫描件，也不是可直接裁剪热合的皮囊版型。MuJoCo XML 以视觉包络方式引用它；实际碰撞由刚体几何近似承担。

## 6. 从 Windows PowerShell 直接运行（无需 make）

```powershell
git clone https://github.com/danvric/baymax.git
Set-Location baymax
py -3.12 -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install --upgrade pip
python -m pip install -r requirements-dev.txt
python sim/model_check.py
python sim/torque_pd.py
python -m pytest -q
python sim/build_mesh.py
python sim/build_implicit.py
python sim/view_mesh.py
```

## 7. 常见问题

| 现象 | 原因与处理 |
|---|---|
| `ModuleNotFoundError` | 激活虚拟环境后执行 `python -m pip install -r requirements-dev.txt` |
| MuJoCo XML 找不到 OBJ | 确认 `model/baymax_implicit.obj` 存在；执行 `python sim/build_implicit.py` 重建 |
| 运行脚本必须切换目录 | 不需要。模型/网格路径已按脚本或 XML 所在位置解析 |
| 站立脚本翻倒 | `stand_balance.py` 是历史裸 P 对照；运行 `make diagnostics` 查看接触审计和小扰动反馈结果。小扰动测试通过不代表完整鲁棒站立或行走 |
| 网格非水密 / 不连通 | 重新执行 `python sim/build_implicit.py`；脚本会在条件不满足时以非零状态退出 |

## 8. 自动化验证

GitHub Actions 会在 push / pull request 中运行模型检查、`make verify`、自动回归（含 17 DOF 实验变体的单脚静态支撑）与网格重建。绿色 CI 只证明这些规定工况可复现，不证明连续步态或真实硬件能力。
