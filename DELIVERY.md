# DELIVERY · 项目交付清单与边界

## 1. 仓库交付物

### 技术文档
`docs/00`–`docs/22` 共 23 份，覆盖规格、架构、分系统、仿真、控制、外形、材料、供电、传感、BOM、FMEA、工艺与阶段路线。

### 仿真与几何工程
| 路径 | 用途 |
|---|---|
| `sim/baymax.xml` | 15 个 position actuator 的刚体模型 |
| `sim/baymax_torque.xml` | 15 个 motor torque actuator 的主模型 |
| `sim/baymax_torque_17dof.xml` | 增加双踝 roll 的实验性 17 DOF 力矩模型 |
| `sim/model_check.py` | 三套模型状态数、质量、CoM 与关节检查 |
| `sim/leg_ik.py` | 主模型与 17 DOF 实验模型的腿部逆运动学 |
| `sim/single_support.py` | 17 DOF 实验模型的单脚静态支撑/短脉冲诊断 |
| `sim/stand.py` | 历史固定关节目标伺服诊断；末帧 actuator force 不是静态或动态关节载荷 |
| `sim/stand_balance.py` | 历史比例反馈诊断基线 |
| `sim/controller_stand.py` | 历史踝-髋位置控制诊断基线 |
| `sim/torque_pd.py` | 底层关节 PD 力矩链路冒烟测试 |
| `sim/build_mesh.py` | 基础体粗坯 STL/OBJ 生成 |
| `sim/build_implicit.py` | 单一连通水密隐式网格生成 |
| `sim/view_mesh.py` | 正/侧/顶三视投影 |
| `tests/` | MuJoCo、网格和脚本入口回归测试 |

### 自动化与安装
`requirements.txt`、`requirements-dev.txt`、`Makefile`、`.github/workflows/ci.yml`。GitHub Actions 安装依赖、编译模型、运行测试、重建网格并再次编译。

## 2. 当前可验证基线

GitHub Actions 使用 Python 3.12、MuJoCo 4.1.x 验证：
- 两套 15 DOF 主 MJCF 与 17 DOF 实验 MJCF 均可编译；
- 15 DOF 主模型：`nq=22, nv=21, njnt=16, nu=15`；17 DOF 变体：`nq=24, nv=23, njnt=18, nu=17`；
- 模型质量 34.2 kg，初始位形 CoM 高度 0.675 m；
- 两套模型零输入推进 500 步，状态保持有限；位置模型接触审计仅检测到左右脚底—地面接触，未发现初始自碰撞；
- 关键 motor 力矩限幅与 XML 一致；
- 隐式网格为单连通水密表面，默认尺寸约 0.9865×0.8063×2.0024 m；
- 54 项自动化测试目标（待本次 CI 确认），另有 6 个子测试场景；新增中立姿态保持、局部力矩/CoM 反馈、17 DOF 左右单脚静态支撑、三模型检查及 LIPM/落脚规划/摆腿轨迹回归。

这些验证的范围仅限源码、MJCF 定义、数值积分和参数化网格。它们不证明自持站立、行走、外皮柔性或实体安全。

## 3. 完成状态

| 目标 | 状态 | 解释 |
|---|---|---|
| 2 m 参数化工程外形 | 已实现 | 可生成单连通水密网格；不是电影原始模型扫描，未完成三视图精修 |
| 15 关节主刚体模型 | 已实现 | position/torque 两套 XML 通过 CI 编译与状态测试 |
| 17 DOF 踝 roll 实验模型 | 已验证实验性基线 | 模型编译、逆运动学与指定单脚静态支撑工况通过；不包含迈步 |
| 复现安装和测试流程 | 已实现 | 根目录入口、Windows PowerShell 命令、Makefile、CI |
| 静态/简化载荷诊断 | 未完成 | `stand.py` 的末帧 actuator force 不是静力学逆动力学；真实关节载荷需含接触约束的逆动力学与执行器标定 |
| 双足自持站立/扰动恢复 | 未完成 | 当前控制器不满足 pitch/roll ≤5° 验收 |
| 原地踏步/慢步/转向 | 未完成 | 无闭环步态与足接触力验收 |
| 执行器与电池最终定型 | 未完成 | 持续/峰值/热模型与供应商数据未完成闭环 |
| 充气外皮制造版型 | 未完成 | 需要曲面定稿、材料试样、气密与回弹测试 |
| 软体 FEM | 未完成 | 目前只有薄壁应力估算 |
| 实体样机 | 未开始 | 没有加工、装配、吊架试验或安全认证 |

## 4. 不能越过的安全边界

- 当前模型不具备通过验证的站立控制器；禁止将示例 PD 控制直接接入实体关节电机做无吊架站立。
- 2 m、34.2 kg 的模型不等价于真实硬件；未经惯量、摩擦、执行器、电流和热标定，不得按现有数字直接下单或加工。
- 实体测试前必须有机械吊架、独立急停、硬件限位、低速限流、电流/温度监测和失联失能验证。
- 外皮工作压力、膜材强度、接缝和气路必须经试样破坏性/耐久试验确认。任何压力设置都必须有机械泄压保护。
- 项目名称和角色形象涉及 Disney/Pixar 权利；仓库代码许可不授予角色美术资产权利。不得将本项目描述为官方产品。

## 5. 从零复现

Linux/macOS/WSL2：

```bash
git clone https://github.com/danvric/baymax.git
cd baymax
python -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install -r requirements-dev.txt
make verify
make mesh
```

Windows PowerShell 命令见 `QUICKSTART.md`。该文件和 Makefile 都从仓库根目录运行，不要求先切换到 `sim/`。

