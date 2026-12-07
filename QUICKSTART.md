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
python sim\neutral_stance.py
python sim\torque_pd.py
python sim\torque_balance.py
python sim\tune_com_balance.py
python sim\leg_ik.py
python sim\leg_ik.py --lateral -0.03
python sim\leg_ik.py --model 17dof --lateral -0.03
python sim\single_support.py
python sim\tune_single_support.py
python sim\tune_single_support_disturbance.py
python sim\tune_single_support_limits.py
python sim\tune_single_support_com_feedback.py
python sim\com_balance.py --force-location pelvis --force-y 2.5
```

以上命令分别做：
1. 回归测试：检查15 DOF主模型和独立17 DOF踝roll实验模型、关节/执行器映射、34.2 kg质量与CoM基线，以及LIPM、接触、控制器和腿IK测试。默认零位形CoM z≈0.677 m；弯膝neutral_stand位形CoM z≈0.6601 m。
2. 模型检查：打印 DOF、质量、质心。
3. 一维 LIPM：验证单轴 CoM/ZMP 反馈基线。
4. 二维 LIPM：从15 DOF主模型XML脚底碰撞盒推导双脚/单脚支撑矩形，分别测试横向与前后扰动、ZMP饱和。
5. 中立位接触检查：用 MuJoCo 做 2 秒零扰动物理仿真，检查骨盆高度、姿态、关节偏移以及左右脚是否持续接触地面。
6. 力矩 PD 持角：验证 15 路 motor 执行器的低扭矩中立位持角。
7. 力矩姿态恢复：给 pelvis 施加 X/Y 小幅短时力矩扰动，测试髋 pitch/roll 姿态跟踪是否恢复；这不是 CoM/ZMP 全身控制或步态测试。
8. CoM/本体外力：分别在整机CoM点和pelvis刚体施加短时水平力；后者额外引入力矩，更接近推本体，但不是躯干外壳表面的精确施力。
9. 腿部IK对照：15 DOF执行 `python sim\leg_ik.py --lateral -0.03`；17 DOF实验变体执行 `python sim\leg_ik.py --model 17dof --lateral -0.03`。两者只比较单腿运动学与脚底平面，不模拟动态支撑。
10. 17 DOF单脚支撑：先做0.05秒接触预稳定，再测左右脚各1秒无扰动单脚持姿；默认参数来自CI参数扫描中通过的组合。
11. 单脚姿态参数扫描：比较横向转移、摆动脚高度和髋姿态反馈增益。
12. 单脚扰动扫描：对pelvis施加短时力/力矩，测量当前控制器在不同方向的恢复边界。
13. 单脚边界扫描：精细检查不利横向与向后推力的失稳区间。
14. 单脚CoM反馈扫描：比较CoM位置/速度反馈增益；扫描结果仅作为可选控制配置，不自动修改默认参数。

两个 LIPM 脚本都只是解析数学模型，不包含关节动力学、完整三维接触、躯干动力学或执行器限幅。二维脚本使用 XML 碰撞盒的平面投影。中立位接触检查会运行真实 MuJoCo 碰撞/动力学，但只验证零扰动的短时双脚支撑。力矩姿态恢复脚本只在当前简化模型和指定扰动下验证髋姿态反馈，不含 CoM/ZMP 或 WBC/MPC。17 DOF单脚支撑脚本已通过无扰动1秒持姿回归，并有指定短脉冲恢复测试；受扰能力仅适用于记录的模型、方向、增益和时间窗，不含触地切换或连续步态。

## 4. 旧版站立脚本的解释

需要复现旧基线时再运行：

```powershell
cd sim
python stand.py
```

这是旧位置伺服失败基线：机器人先自由下落，再用固定关节目标运行。末态 actuator force 不是直立静态重力矩，也不是步态峰值。历史记录的髋/膝 165–179 Nm、踝约 40 Nm 均暂停采信，不能用于电机采购或定型。

stand_balance.py、controller_stand.py 是修正前旧控制基线。当前 torque_pd.py 是新的力矩 PD 持角基线，torque_balance.py 是第一版小扰动恢复原型；`tune_com_balance.py` 是理想化 CoM 外力诊断扫描。CoM 项只是髋目标角上的启发式修正，不是 LIPM-ZMP 预览/WBC/MPC，也没有验证横向 CoM 主动控制；这些脚本均不等同完整双足站立验收。不要把“脚本能运行”理解为“机器人能稳定站立或行走”。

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
python sim/neutral_stance.py
python sim/torque_pd.py
python sim/torque_balance.py
```

通过代表模型文件、拓扑/质量、足底接触几何、关节轴/正向运动、零扰动持角和指定小/中扰动姿态恢复测试通过各自的回归项；二维 LIPM 仍只是数学模型。完整 CoM/ZMP 闭环、单脚支撑和步态仍需继续验证，并按 docs/16 验收。
