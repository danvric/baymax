# Baymax Replica · 大白实体机器人复刻（理论方案 + 物理仿真）

以迪士尼/皮克斯《超能陆战队》（*Big Hero 6*, 2014）中大白的官方设定为基准，做**实体机器人的理论工程方案**与**电脑物理仿真复刻**。

本仓库不生产实物，交付的是：一套初步整机工程设计方案、一份 MuJoCo 物理仿真模型、一套外形网格、一份物料清单与安全分析。**所有工具链均为开源。**

> 定位声明：这是**成熟技术的系统集成设计**，不是科研成果。方法、选型、架构、控制路线全部来自公开方案，未提出新原理、新算法或新机构。详见 [`docs/05_难点与创新点报告.md`](docs/05_难点与创新点报告.md)。

---

## 1. 范围边界

| 做 | 不做 |
|---|---|
| 目标：身高 2.00 m 的大白外形工程复刻 | 医疗诊断功能（过于科幻，剔除） |
| 刚性轻量化内骨架 + 全身连续充气皮囊 | AI 对话 / 人格模拟 |
| 目标：双足慢步（当前尚未实现步态闭环） | 战斗装甲（火箭拳、飞行推进器） |
| 最小可行自由度 15 DOF；另有增加踝 roll 的 17 DOF 实验变体 | 手指抓握、躯干弯腰、视觉导航、全身触觉阵列 |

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
| 供电 | 24 V 级母线、约 500 Wh 目标；电芯串数待驱动器电压窗口确认 |
| 主控 | 机载 Ubuntu；关节驱动器本地闭环 |

**质量口径的取舍**：电影设定质量仅作参考；当前 MuJoCo 工程模型为 34.2 kg、CoM z=0.675 m，均为未经实物标定的模型输入。整机目标仍以安全、可靠和可制造为先，不能把仿真质量当作样机实测值。

## 3. 目录结构

```
baymax-replica/
├── README.md              ← 你在这里：项目总览
├── QUICKSTART.md          ← 操作说明：怎么跑起来、怎么复现数据
├── DELIVERY.md            ← 交付须知：交付物清单、使用许可、免责与限制
├── CHANGELOG.md           ← 版本变更记录
├── LICENSE                ← MIT
├── requirements.txt       ← 运行依赖
├── requirements-dev.txt   ← 测试依赖
├── Makefile               ← make setup / make check / make verify
├── docs/                  ← 23 份技术文档（00–22，按阶段编号）
├── sim/                   ← MuJoCo 仿真工程（模型 + 脚本）
├── model/                 ← 外形网格（STL/OBJ + 三视校验图）
└── tests/                 ← MuJoCo 与几何回归测试
```

快速开始见 `QUICKSTART.md`；交付边界与安全限制见 `DELIVERY.md`。

## 4. 文档索引

| 编号 | 文件 | 内容 |
|---|---|---|
| 00 | `docs/00_总览与交付清单.md` | 参数总表、阶段索引、未闭环项 |
| 01 | `docs/01_规格基线.md` | 电影考据、尺寸/质量/自由度边界锁定 |
| 02 | `docs/02_总体架构方案.md` | 骨架/外皮/驱动/传感/供电/安全选型 |
| 03 | `docs/03_分系统详细设计.md` | 质量预算、关节扭矩分级、材料分区 |
| 04 | `docs/04_仿真建模报告.md` | 15 DOF 主模型、17 DOF 实验模型、接触审计与小扰动恢复验证 |
| 05 | `docs/05_难点与创新点报告.md` | 对标矩阵、空白定位、创新定性（含 2026-12 校准） |
| 06 | `docs/06_外观规格与物理修正.md` | 三视比例、外形特征、物理冲突改进 |
| 07 | `docs/07_版型与外形细化.md` | 工具链、外形尺寸初值、皮瓣分片、关节余量 |
| 08 | `docs/08_外形网格报告.md` | 参数化网格、尺寸对照、精修路径 |
| 09 | `docs/09_平衡与运动控制方案.md` | 控制分层、路线选型、站立基线诊断 |
| 10 | `docs/10_结构与传动复核报告.md` | 执行器候选对照、传动路线与未验证参数 |
| 11 | `docs/11_外皮材料与气压刚度报告.md` | 双层范式、材料选型、气压-壁厚-应力估算 |
| 12 | `docs/12_供电与续航报告.md` | 功耗分解、电池匹配、峰值电流校核 |
| 13 | `docs/13_传感与电控接口报告.md` | 传感清单、电控分层、接口与安全定义 |
| 14 | `docs/14_整机集成与一致性核对.md` | 规格总表、一致性核对、未闭环分级 |
| 15 | `docs/15_骨架尺寸链草案.md` | 比例反推分段/截面/余量 |
| 16 | `docs/16_阶段B控制器接入规格.md` | 双支撑反馈、17 DOF 实验单脚静态支撑与 WBC/步态缺口 |
| 17 | `docs/17_BOM物料清单.md` | 分系统物料、选型方向、质量汇总 |
| 18 | `docs/18_FMEA安全与失效分析.md` | 失效模式、严重度、缓解与检测 |
| 19 | `docs/19_样机工艺与测试计划.md` | 装配路线、分级测试、阶段门 |
| 20 | `docs/20_开源参照模型与移植要点.md` | Menagerie 等参照与移植改造点 |
| 21 | `docs/21_LIPM步态参数估算.md` | 步幅步频、CoM 转移、ZMP 裕度初值 |
| 22 | `docs/22_后续事项与交付说明书.md` | **未完成目标、客观依赖与阶段验收门槛** |

## 5. 仿真现状

**已实现并纳入自动化回归测试（54 项测试通过，另有 6 个子测试场景；以最新 CI 为准）**

- 两套主模型为 15 个驱动关节 + 6-DoF 浮动基；另有 17 DOF 踝 roll 实验变体。三套模型 MJCF 质量约 34.2 kg；模型编译与状态回归由 CI 检查
- 小扰动恢复：两套 15 DOF 主模型通过初始 ±3° 姿态偏差与 ±0.1 rad/s 角速度的 12 s 双向恢复测试；另有中立姿态接触保持、0.25 Nm 姿态扰动和 5–7.5 N 短水平推力局部回归；17 DOF 实验变体通过左右单脚静态支撑及指定短脉冲推力测试。这些都不是完整 WBC/ZMP 或步态验证
- 足底几何包络：双足模型宽度/前后尺寸为工程初值；静态几何裕度不等于动态 ZMP 裕度
- 关节行程校核覆盖直立/下垂/慢步迈步
- 两套主模型：`baymax.xml`（position 伺服）与 `baymax_torque.xml`（motor 力矩，15 DOF）。另有 `baymax_torque_17dof.xml` 增加左右踝 roll，并对指定工况的单脚静态支撑做实验性验证；不等于能迈步。
- LIPM/规划工具：1D/2D 解析模型、捕获点落脚目标规划、五次多项式摆腿参考生成；均为数学/运动学工具，不包含 MuJoCo 机器人动力学、接触状态机或闭环步态
- LIPM 初值：ω ≈ 3.81 rad/s（CoM 高度 0.675 m），慢步 0.2–0.3 m/s、步幅 0.30 m、步频 0.67–1.0 Hz

**仍未完成的目标（不能误认为已交付）**

| 缺口 | 卡在哪 | 需要什么 |
|---|---|---|
| 双足自持站立与步态闭环 | 小角度站立恢复原型已通过有限扰动回归；仍未验证大扰动恢复、ZMP/摩擦锥约束、单脚支撑和连续行走 | 需要先校准接触与动力学，再实现约束 WBC/QP 或 MPC；增加 CPU 不能代替模型与控制设计 |
| 外皮气压-刚度实物标定 | 需要膜材试样与按压台架 | 材料小样 + 简单测试条件（C1） |
| 软体大变形 FEM | 未搭工具链 | FEM 环境与算力 |
| 外形网格曲面精修与制造版型 | 参数化网格已水密连通，但不是电影原始模型且未完成曲面定稿 | 需要可合法使用的参考资产、制造级 CAD 与皮囊展开验证 |
| 样机加工装配 | 依赖外形与选型定稿 | 加工渠道与预算（C3） |

## 6. 关键复现命令

```bash
make setup-dev # 安装运行与测试依赖
make verify    # 三套模型校验、torque actuator 冒烟测试与回归测试
make support-17 # 左右侧 17 DOF 单脚静态支撑诊断
make check-lipm check-lipm-2d # 解析 LIPM 参考模型
make check-footstep-planner # 捕获点落脚目标
make check-swing-trajectory # 摆动足五次参考轨迹
make check-neutral-stance check-torque-balance check-com-balance # 中立姿态与局部力矩反馈
make test-experimental-17dof # 实验模型专属回归
make diagnostics # 接触审计与历史失稳控制基线
make mesh      # 重建 STL/OBJ 与三视投影
```

详细步骤见 [`QUICKSTART.md`](QUICKSTART.md)。

## 7. 自动化复现

GitHub Actions 在每次 push / pull request 中安装依赖、运行模型与控制回归，再重建网格并重新编译模型。回归覆盖模型拓扑/质量/限幅、脚底接触、双支撑小扰动恢复及网格连通性/水密性。通过结果仅限当前理想刚体模型，不证明真实硬件站立或双足行走。

## 8. 参考来源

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

## 9. 许可与声明

本项目为个人工程研究与仿真练习，采用 MIT 许可（见 [`LICENSE`](LICENSE)）。
"Baymax / 大白"角色及《超能陆战队》相关形象版权归 Disney / Pixar 所有，本项目不涉及任何商业用途、不主张角色形象权利。使用前请阅读 [`DELIVERY.md`](DELIVERY.md)。
