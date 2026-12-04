# 仿真工程（MuJoCo）

本目录包含15 DOF主基线、独立17 DOF ankle-roll实验模型、低算力LIPM、MuJoCo接触与控制诊断、腿部IK及规划原型。

## 目录

```
sim/
├── baymax.xml            position 伺服版模型
├── baymax_torque.xml     15 DOF主基线motor力矩执行器模型（髋/膝 ±180 Nm）
├── baymax_torque_17dof.xml  实验模型：增加左右ankle-roll，不替代主基线
├── inspect_model.py      模型检查：DOF / 质量 / CoM / 关节轴 / 脚底高度
├── lipm_balance.py       1D LIPM 低算力数学原型（非实体/全身仿真）
├── lipm_balance_2d.py    2D LIPM：按 XML 脚底盒约束 X/Y ZMP（非步态仿真）
├── stance.py             共享中立站姿关键帧加载器（控制器共用）
├── neutral_stance.py     MuJoCo 零扰动中立位接触检查（非平衡验收）
├── torque_pd.py          15 路 motor 关节 PD 中立持角基线
├── torque_balance.py     髋姿态力矩反馈的小扰动恢复原型（非全身控制）
├── footstep_planner.py   LIPM capture-point 单步落脚点几何规划
├── swing_trajectory.py   五次多项式摆动脚运动学参考
├── leg_ik.py             自动适配15 DOF四关节/17 DOF五关节腿部IK与脚底姿态诊断
├── single_support.py    17 DOF单脚支撑位形构造与MuJoCo动态接触探针
├── actuator_response.py  悬空单关节 +1 Nm 反作用方向审计
├── tune_torque_balance.py 小扰动力矩姿态反馈增益扫描
├── com_balance.py        CoM 偏移/线速度启发式髋目标控制实验
├── tune_com_balance.py   整机 CoM 水平外力工况与增益扫描
├── wrench_response.py    MuJoCo 外力/力矩分量方向审计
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
python sim/lipm_balance_2d.py
python sim/neutral_stance.py
python sim/torque_pd.py
python sim/torque_balance.py --pitch-sign 1 --roll-sign 1
python sim/com_balance.py
python sim/torque_balance.py
python sim/tune_com_balance.py
python sim/leg_ik.py
python sim/leg_ik.py --lateral -0.03
python sim/leg_ik.py --model 17dof --lateral -0.03
python sim/single_support.py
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
- `lipm_balance.py` 与 `lipm_balance_2d.py` 是解析式 LIPM 数学原型；2D 版本使用 XML 足底盒的地面投影，但不包含关节动力学、旋转支撑多边形、完整接触求解、执行器或步态状态机。
- `neutral_stance.py` 只检查 position 模型在零扰动、中立角度下是否能保持短时双脚接触；不证明受扰恢复、单脚站立或步态可行。
- `torque_pd.py` 检查 motor 力矩 PD 的零扰动持角。
- `torque_balance.py` 通过髋 pitch/roll 目标角跟踪躯干姿态和角速度，对指定短时外部力矩扰动进行恢复试验。当前第一版通过 X/Y 双轴各 0.75 Nm、50 ms 的回归；不包含 CoM/ZMP 全身控制、单脚支撑、摆腿或步态状态机。
- `actuator_response.py` 关闭重力、将机器人悬空，逐路施加 +1 Nm，输出浮动基座角加速度变化；这是关节反作用方向审计，不是控制仿真。
- `tune_torque_balance.py` 扫描髋姿态控制增益并报告扰动幅值边界；参数是当前简化模型的仿真初值，不得直接作为实体机器人增益。
- `com_balance.py` 在姿态控制上加入启发式 CoM 偏移/子树 CoM 线速度项；回归包含整机 CoM 点外力和 pelvis body 外力两种工况。前者隔离纯平移效应，后者会同时引入相对整机 CoM 的附加力矩，更接近推本体，但仍不是躯干外壳表面的精确施力。两者都不是 LIPM-ZMP 全身控制。
- `leg_ik.py` 自动检测模型是否有ankle-roll：15 DOF主基线用髋pitch/roll、膝、踝pitch四关节求解；17 DOF实验模型另加入踝roll，使脚底中心XYZ和两个方向的脚底法向量都可被约束。同一3cm横向目标下，15 DOF脚底倾斜2.546°，17 DOF约0.021°；这是IK运动学对照。
- `single_support.py` 在17 DOF实验模型上把骨盆横移至支撑脚上方，固定支撑脚足端、抬起摆动脚，再运行无外部推力的MuJoCo重力/接触动力学。脚本同时报告CoM支撑裕度、单双脚接触、脚底高度、漂移、机身倾斜和力矩饱和。它是短时单脚支撑探针，不是连续步态控制器。
- `wrench_response.py` 验证
- `stand.py` 是固定关节目标的位置伺服失败基线；它打印的末态伺服力矩不是静态关节重力矩，也不是动态峰值。
- XML 当前采用机器人坐标 +X 向左、+Y 向前、+Z 向上；pitch 绕 X，roll 绕 Y。脚底盒半尺寸为 0.17×0.20×0.05 m，零位形底面 z=0，小腿胶囊最低 z≈0.09 m；双脚支撑凸包约 0.70×0.40 m。回归测试覆盖正向关节运动和仅有的脚底—地面接触对。中立位 position 模型 2 秒零扰动检查和第一版髋姿态小/中扰动恢复测试通过；CoM 反馈目前只是启发式髋目标修正，完整 LIPM/ZMP 预览、横向 CoM 主动控制、单脚支撑和步态仍未通过验收。
