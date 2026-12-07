# Baymax Replica · 大白实体机器人复刻（理论方案 + 物理仿真）

以迪士尼/皮克斯《超能陆战队》（*Big Hero 6*, 2014）中大白的官方设定为基准，做**实体机器人的理论工程方案**与**电脑物理仿真复刻**。

本仓库不生产实物，交付的是：一套可落地的整机设计方案、一份 MuJoCo 物理仿真模型、一套外形网格、一份物料清单与安全分析。**所有工具链均为开源。**

> 定位声明：这是**成熟技术的系统集成设计**，不是科研成果。方法、选型、架构、控制路线全部来自公开方案，未提出新原理、新算法或新机构。详见 [`docs/05_难点与创新点报告.md`](docs/05_难点与创新点报告.md)。

---

## 1. 范围边界

| 做 | 不做 |
|---|---|
| 身高 2.00 m 的外形复刻（严格照电影比例） | 医疗诊断功能（过于科幻，剔除） |
| 刚性轻量化内骨架 + 全身连续充气皮囊 | AI 对话 / 人格模拟 |
| 双足步行（复刻电影缓慢步态） | 战斗装甲（火箭拳、飞行推进器） |
| 最小可行自由度 15 DOF | 手指抓握、躯干弯腰、视觉导航、全身触觉阵列 |

## 2. 锁定参数

| 项 | 锁定值 |
|---|---|
| 身高 | **2.00 m**（等身，不做缩比——缩比会显著改变材料与结构行为） |
| 整机质量 | 以双足走稳为前提尽量轻；**硬上限 50 kg**；当前仿真模型 34.2 kg |
| 自由度 | **15 DOF** = 头 yaw ×1 + 双臂各 3（肩 pitch/roll、肘 pitch）+ 双腿各 4（髋 pitch/roll、膝 pitch、踝 pitch） |
| 结构范式 | 刚性轻量化内骨架（碳管/碳板 + PA-CF/铝接头）+ 外部连续充气皮囊 |
| 外皮 | 双层复合：TPU 膜内胆（气密）+ 白色 TPU 涂层 ripstop 外皮（定形耐磨） |
| 腿传动 | 15:1–20:1 行星 / 双级行星 |
| 臂/头传动 | QDD 低减速比直驱 |
| 供电 | 24 V 锂电 ≈500 Wh，下腹滑出式 |
| 主控 | 机载 Ubuntu；关节驱动器本地闭环 |

**质量口径的取舍**：电影设定裸装约 34 kg（考据值），但 2 m 身高配 34 kg 会因质轻而站立不稳、易打滑。因此不复刻电影质量，改为“稳定优先、尽量轻、配重下移”，并将电池置于下腹以压低重心。当前 XML 默认零关节角位形 CoM z≈0.677 m；弯膝 neutral_stand 位形 CoM z≈0.6601 m。

## 3. 目录结构

```
baymax-replica/
├── README.md              ← 你在这里：项目总览
├── HANDOFF.md             ← 交接文档：谁接手、接手什么、当前状态
├── QUICKSTART.md          ← 操作说明：怎么跑起来、怎么复现数据
├── DELIVERY.md            ← 交付须知：交付物清单、使用许可、免责与限制
├── CHANGELOG.md           ← 版本变更记录
├── LICENSE                ← MIT
├── requirements.txt       ← 完整 Python 依赖
├── requirements-lite.txt  ← 低资源无头仿真依赖
├── Makefile               ← make setup / make test / make check / make stand-baseline
├── docs/                  ← 23 份技术文档（00–22，按阶段编号）
├── sim/                   ← MuJoCo 仿真工程（模型 + 脚本）
└── model/                 ← 外形网格（STL/OBJ + 三视校验图）
```

三个入口文档的分工，一句话记住：

- **要接手继续干** → 读 `HANDOFF.md`
- **要把它跑起来** → 读 `QUICKSTART.md`
- **要知道拿到了什么、能怎么用** → 读 `DELIVERY.md`

## 4. 文档索引

| 编号 | 文件 | 内容 |
|---|---|---|
| 00 | `docs/00_总览与交付清单.md` | 参数总表、阶段索引、未闭环项 |
| 01 | `docs/01_规格基线.md` | 电影考据、尺寸/质量/自由度边界锁定 |
| 02 | `docs/02_总体架构方案.md` | 骨架/外皮/驱动/传感/供电/安全选型 |
| 03 | `docs/03_分系统详细设计.md` | 质量预算、关节扭矩分级、材料分区 |
| 04 | `docs/04_仿真建模报告.md` | MuJoCo 15 DOF 模型与载荷互证 |
| 05 | `docs/05_难点与创新点报告.md` | 对标矩阵、空白定位、创新定性（含 2026-12 校准） |
| 06 | `docs/06_外观规格与物理修正.md` | 三视比例、外形特征、物理冲突改进 |
| 07 | `docs/07_版型与外形细化.md` | 工具链、外形尺寸初值、皮瓣分片、关节余量 |
| 08 | `docs/08_外形网格报告.md` | 参数化网格、尺寸对照、精修路径 |
| 09 | `docs/09_平衡与运动控制方案.md` | 控制分层、路线选型、站立基线诊断 |
| 10 | `docs/10_结构与传动复核报告.md` | 扭矩缺口、执行器样本对照、传动修正 |
| 11 | `docs/11_外皮材料与气压刚度报告.md` | 双层范式、材料选型、气压-壁厚-应力估算 |
| 12 | `docs/12_供电与续航报告.md` | 功耗分解、电池匹配、峰值电流校核 |
| 13 | `docs/13_传感与电控接口报告.md` | 传感清单、电控分层、接口与安全定义 |
| 14 | `docs/14_整机集成与一致性核对.md` | 规格总表、一致性核对、未闭环分级 |
| 15 | `docs/15_骨架尺寸链草案.md` | 比例反推分段/截面/余量 |
| 16 | `docs/16_阶段B控制器接入规格.md` | 力矩接口、分层模块、验收标准 |
| 17 | `docs/17_BOM物料清单.md` | 分系统物料、选型方向、质量汇总 |
| 18 | `docs/18_FMEA安全与失效分析.md` | 失效模式、严重度、缓解与检测 |
| 19 | `docs/19_样机工艺与测试计划.md` | 装配路线、分级测试、阶段门 |
| 20 | `docs/20_开源参照模型与移植要点.md` | Menagerie 等参照与移植改造点 |
| 21 | `docs/21_LIPM步态参数估算.md` | 步幅步频、CoM 转移、ZMP 裕度初值 |
| 22 | `docs/22_后续事项与交付说明书.md` | **下一步待办总表、每项要提供什么、操作指导** |

## 5. 仿真现状

**已做到（本地可验证）**

- 主基线 MuJoCo 15 DOF 模型，整机 34.2 kg；默认零位形 CoM z≈0.677 m，弯膝 neutral_stand 位形 CoM z≈0.6601 m；另有独立 17 DOF ankle-roll 实验模型（不替代主基线）
- 关节载荷：当前没有可采信的静态平衡或步态峰值数据；短时单脚支撑仿真中的指令力矩不等于电机额定/峰值选型数据；旧版位置伺服基线末态力矩不能用于选型
- 支撑域（修正后脚底几何）：双脚凸包左右宽 0.70 m、前后深 0.40 m；静态 CoM 裕度 左/右约 0.35 m、前向 0.26 m、**后向 0.14 m（最紧）**
- 关节行程校核覆盖直立/下垂/慢步迈步
- 两套执行器口径：`baymax.xml`（position 伺服）与 `baymax_torque.xml`（motor 力矩，髋/膝 ±180 Nm）
- LIPM 初值：按 neutral_stand 的 CoM z≈0.6601 m，ω≈3.855 rad/s；慢步 0.2–0.3 m/s、步幅 0.30 m、步频 0.67–1.0 Hz

**未做到（按阶段推进）**

| 缺口 | 当前边界 | 下一步 |
|---|---|---|
| 完整双足平衡与步态 | 17 DOF实验模型已通过左右各1秒无扰动单脚持姿，并通过指定短时pelvis推力恢复；15 DOF主基线尚未通过单脚支撑，触地切换与连续步态未实现 | 完善多方向CoM/姿态反馈，再做触地状态机、单次换脚和15 DOF独立验证（A1） |
| 外皮气压-刚度实物标定 | 需要膜材试样与按压台架 | 材料小样 + 简单测试条件（C1） |
| 软体大变形 FEM | 未搭工具链 | FEM 环境与算力 |
| 外形网格水密与精修 | 当前网格非水密、尚未曲面精修 | 三视图/3D 模型，或图形环境（B1） |
| 样机加工装配 | 依赖外形与选型定稿 | 加工渠道与预算（C3） |

## 6. 关键复现命令

```bash
make setup-lite # 安装低资源无头仿真依赖
make test      # 模型和 LIPM 回归测试
make check     # 校验模型：质量、CoM、关节数
make check-lipm # 运行低算力 1D LIPM 数学基线
make check-lipm-2d # 运行基于脚底几何的 2D LIPM
make check-neutral # 运行 MuJoCo 零扰动中立位接触检查
make check-torque # 运行 torque PD 中立持角
make check-balance-diagnostic # 运行第一版姿态扰动恢复原型
make check-com-balance-tune # 扫描双脚 CoM 位置/速度反馈增益
make check-single-support # 运行17 DOF单脚支撑无扰动基线
make check-single-support-disturbance # 扫描单脚支撑推力/力矩恢复
make check-single-support-limits # 精细扫描单脚支撑失稳边界
make check-single-support-com-tune # 扫描可选单脚CoM反馈增益
make check-wrench-response # 检查 MuJoCo 外力/力矩分量方向
make stand-baseline # 旧位置伺服失败基线（已知会倒地，不是站立验收）
```

详细步骤见 [`QUICKSTART.md`](QUICKSTART.md)。

## 7. 参考来源

方法、选型与数值对照均来自以下公开资料：

- MuJoCo Menagerie — https://github.com/google-deepmind/mujoco_menagerie
- Robstride QDD 型号对照 — https://openelab.com/blogs/learn/complete-guide-to-robstride-qdd-motors-model-comparison-and-selection
- Unitree H1 — https://www.unitree.com/operate/h1/ ；G1 — https://www.unitree.com/operate/g1/
- 双足关节选型标度 — https://eyoubot.com/en/blog/bipedal-humanoid-robot-joint-selection
- AGILOped — https://arxiv.org/html/2509.09364 ；Berkeley Humanoid — https://arxiv.org/html/2407.21781v1
- iLQR-WBC baseline — https://arxiv.org/html/2503.04613v3
- GrowHR 充气人形 — https://www.science.org/doi/full/10.1126/sciadv.adg1203
- 双层织物皮肤 — https://journals.sagepub.com/doi/full/10.1089/soro.2022.0089
- TPU 涂层尼龙热合 — https://arxiv.org/pdf/2502.06361v1
- CMU "Can We Build Baymax?" 研讨会索引 — https://www.cs.cmu.edu/~cga/bighero6/

## 8. 许可与声明

本项目为个人工程研究与仿真练习，采用 MIT 许可（见 [`LICENSE`](LICENSE)）。
"Baymax / 大白"角色及《超能陆战队》相关形象版权归 Disney / Pixar 所有，本项目不涉及任何商业用途、不主张角色形象权利。使用前请阅读 [`DELIVERY.md`](DELIVERY.md)。
