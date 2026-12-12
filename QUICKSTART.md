# QUICKSTART · 可复现运行说明

本项目提供可复现的设计文档、MuJoCo 刚体仿真、程序化外形网格和自动化回归测试。当前版本**不包含已验证的自持站立控制器、行走控制器或实体样机**；请勿把静态模型检查当成机器人已能站立/行走。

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
1. 编译并检查 position / torque 两套 MuJoCo 模型。
2. 输出当前模型的自由度、质量、质心。
3. 运行站立/静态载荷诊断和 torque actuator 冒烟仿真。
4. 运行几何与 MuJoCo 回归测试。

也可以逐项执行：

```bash
python sim/model_check.py
python sim/stand.py
python sim/torque_pd.py
python -m pytest -q
```

预期模型拓扑：`nq=22, nv=21, njnt=16, nu=15`；15 个执行关节之外还包括一个 6-DoF 浮动根关节。模型质量为 34.2 kg，初始位形总质心高度约 0.675 m。测试检查的是模型定义与数值运行，不代表有稳定步态。

## 4. 运行诊断控制基线

```bash
python sim/stand_balance.py
python sim/controller_stand.py
```

`stand_balance.py` 是历史裸 P 反馈对照；`controller_stand.py` 是带角速度阻尼的简化踝-髋位置控制示例。后者的小角度恢复表现由 `perturbation_sweep.py` 与自动化测试验证，但不代表完整安全/鲁棒性验收，也不应直接连接实体电机。

```bash
python sim/torque_pd.py
```

此脚本验证 motor 力矩执行器接口与底层关节 PD 的数值运行。它只做关节目标跟踪，不实现质心/接触力平衡；通过该测试不能推出机器人能够站立。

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
python sim/stand.py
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
| 站立脚本翻倒 | 目前没有通过验收的平衡控制器；属于已登记的未完成目标，不是测试通过 |
| 网格非水密 / 不连通 | 重新执行 `python sim/build_implicit.py`；脚本会在条件不满足时以非零状态退出 |

## 8. 自动化验证

GitHub Actions 会在 push / pull request 中运行相同检查：安装依赖、`make verify`、重新生成网格、再次编译两个 MuJoCo 模型和运行测试。请以仓库 Actions 的最新绿色运行作为 MuJoCo 环境验证依据。
