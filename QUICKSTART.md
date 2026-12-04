# QUICKSTART · 操作说明

> 先用最低依赖确认项目可运行，再逐级推进控制原型。低配电脑不需要先安装完整科研工具链。
>
> 当前低算力改动还在未合并的 PR #1 中，下面的 clone 命令会直接下载该分支；PR 合并后再改回默认仓库地址即可。

## 1. 环境建议

| 项目 | 建议 |
|---|---|
| 系统 | Windows 10/11、Linux、macOS 或 WSL2 |
| Python | 3.12 x64 |
| 仿真依赖 | MuJoCo Core 4.1.0（无头、CPU） |
| GPU | 当前模型检查与低维 LIPM 不需要独立 GPU |
| 磁盘 | 先安装最小依赖；网格处理阶段再装完整依赖 |

**说明**：当前低算力路线先做 CoM/ZMP 解析模型，再做模型坐标审计，最后才将控制接入 MuJoCo。运行速度慢可以接受，不要求实时播放或实时优化。1D LIPM 通过不代表 15 DOF 机器人已经站稳。

## 2. Windows 10/11 安装

先安装 Python 3.12 x64。打开 PowerShell，逐条执行：

```powershell
git clone --branch ai/phase-b-model-audit --single-branch https://github.com/danvric/baymax.git
cd baymax

py -3.12 -m venv .venv
.\.venv\Scripts\Activate.ps1

python -m pip install --upgrade pip
python -m pip install -r requirements-lite.txt
```

如果 PowerShell 阻止虚拟环境激活，在当前窗口执行：

```powershell
Set-ExecutionPolicy -Scope Process -ExecutionPolicy Bypass
.\.venv\Scripts\Activate.ps1
```

Linux / macOS / WSL2 使用：

```bash
git clone --branch ai/phase-b-model-audit --single-branch https://github.com/danvric/baymax.git
cd baymax
python3 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install -r requirements-lite.txt
```

低依赖文件只安装 MuJoCo Core，适合无头模型检查。重新生成网格时，再安装完整依赖：

```bash
python -m pip install -r requirements.txt
```

## 3. 第一次运行

在仓库根目录执行：

```powershell
python -m unittest discover -s tests -v
python sim\inspect_model.py
python sim\lipm_balance.py
python sim\lipm_balance_2d.py
```

三条命令分别做：
1. 回归测试：检查两个 XML 模型能否加载、15 个关节/执行器映射、34.2 kg 质量与 CoM z≈0.623 m 基线，以及 LIPM 测试。
2. 模型检查：打印 DOF、质量、质心。
3. 一维 LIPM：验证单轴 CoM/ZMP 反馈基线。
4. 二维 LIPM：从 XML 脚底碰撞盒推导双脚/单脚支撑矩形，分别测试横向与前后扰动、ZMP 饱和。

两个 LIPM 脚本都只是解析数学模型，不包含关节、三维接触、躯干动力学或执行器限幅。二维脚本使用 XML 碰撞盒的平面投影；当前 XML 的足底/小腿垂直接触几何仍待修正，因此二维支撑域不是 MuJoCo 已验证的真实接触结果。

## 4. 旧版站立脚本的解释

需要复现旧基线时再运行：

```powershell
cd sim
python stand.py
```

这是旧位置伺服失败基线：机器人先自由下落，再用固定关节目标运行。末态 actuator force 不是直立静态重力矩，也不是步态峰值。历史记录的髋/膝 165–179 Nm、踝约 40 Nm 均暂停采信，不能用于电机采购或定型。

stand_balance.py、controller_stand.py 和 torque_pd.py 也是旧控制基线；它们尚未通过双足站立验收。不要把“脚本能运行”理解为“机器人能站稳”。

## 5. 外形网格

查看现成模型时，直接打开 model 目录中的 OBJ/STL 与三视图 PNG。

重新生成网格需要完整依赖：

```bash
cd sim
python build_mesh.py
python build_implicit.py
python view_mesh.py
```

## 6. 常见问题

| 现象 | 处理 |
|---|---|
| ModuleNotFoundError: mujoco | 确认虚拟环境已激活，再安装 requirements-lite.txt |
| XML 提示找不到 OBJ | 从仓库根目录按操作说明运行；不要单独移动 XML 文件 |
| pip 没有可用 wheel | 检查 Python 是否为 64 位、版本是否为 3.11+ |
| 旧站立脚本运行后倒地 | 当前已知失败基线，不是安装错误 |
| 网格生成缺少模块 | 安装完整 requirements.txt |

## 7. 最短验证命令

```bash
python -m unittest discover -s tests -v
python sim/inspect_model.py
python sim/lipm_balance.py
python sim/lipm_balance_2d.py
```

通过只代表模型文件、当前拓扑/质量基线和低维数学原型通过各自检查。二维 LIPM 通过不代表脚底接触几何有效；修正并验证足底/小腿碰撞位置、关节轴后，才进入 MuJoCo 站立闭环。双足站立仍需通过 docs/16 的姿态、CoM/ZMP、扰动恢复与步态验收。
