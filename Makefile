PY ?= python3

.PHONY: help setup setup-lite check check-lipm check-lipm-2d check-neutral check-torque check-balance-diagnostic check-balance-sweep check-actuator-response check-balance-tune check-balance-stress check-com-balance-tune check-pelvis-push check-wrench-response check-footstep-planner check-swing-trajectory check-torque-pd-tune check-leg-ik check-leg-ik-lateral check-leg-ik-17dof check-leg-ik-17dof-lateral check-single-support check-single-support-tune check-single-support-disturbance check-single-support-limits check-single-support-com-tune check-single-step check-single-step-tune stand stand-baseline test test-controller mesh clean

help:
	@echo "make setup          安装完整开发依赖（含网格处理与可视化）"
	@echo "make setup-lite     安装低资源无头仿真依赖"
	@echo "make test           运行模型、LIPM 与力矩控制回归测试"
	@echo "make check          校验模型：DOF / 质量 / 质心"
	@echo "make check-lipm     运行低算力 1D LIPM 数学基线"
	@echo "make check-lipm-2d  运行基于脚底几何的 2D LIPM 数学基线"
	@echo "make check-neutral   运行 MuJoCo 零扰动中立位接触检查"
	@echo "make check-torque    运行力矩 PD 零扰动持角基线"
	@echo "make check-balance-diagnostic 运行小扰动力矩姿态反馈诊断"
	@echo "make check-balance-sweep      对照测试姿态反馈正负号"
	@echo "make check-actuator-response 审核各关节正力矩对机身的反作用方向"
	@echo "make check-balance-tune      扫描小扰动恢复控制增益"
	@echo "make check-balance-stress    扫描双轴扰动幅值（探索性）"
	@echo "make check-com-balance-tune 扫描 CoM 位置/速度反馈增益"
	@echo "make check-pelvis-push       在 pelvis 刚体施加 2.5 N 短时推力"
	@echo "make check-wrench-response 检查 MuJoCo 外力/力矩分量方向"
	@echo "make check-footstep-planner 运行 LIPM 捕获点落脚规划示例"
	@echo "make check-swing-trajectory 运行五次多项式摆动脚轨迹示例"
	@echo "make check-leg-ik         运行 15 DOF 腿部逆运动学示例"
	@echo "make check-leg-ik-lateral 对比 15 DOF 横向落脚与脚底倾斜"
	@echo "make check-leg-ik-17dof   运行实验 17 DOF 腿部逆运动学"
	@echo "make check-leg-ik-17dof-lateral 对比 17 DOF 横向落脚与脚底姿态"
	@echo "make check-single-support 运行 17 DOF 单脚支撑动力学探针"
	@echo "make check-single-support-tune 扫描单脚横向转移/抬脚高度/PD增益"
	@echo "make check-single-support-disturbance 扫描单脚支撑推力/力矩恢复边界"
	@echo "make check-single-support-limits 精细扫描单脚支撑的横向/前后推力边界"
	@echo "make check-single-support-com-tune 扫描单脚CoM位置/速度反馈增益"
	@echo "make check-single-step 运行17 DOF单次摆腿与触地仿真"
	@echo "make check-single-step-tune 扫描单步步长/摆动时间/离地高度"
	@echo "make check-torque-pd-tune 扫描力矩 PD 中立持角增益"
	@echo "make stand-baseline 旧位置伺服失败基线（不是站立/扭矩验收）"
	@echo "make test-controller 跑旧控制基线"
	@echo "make mesh           重新生成外形网格与三视图（需完整依赖）"
	@echo "make clean          清理缓存文件"

setup:
	$(PY) -m pip install -r requirements.txt

setup-lite:
	$(PY) -m pip install -r requirements-lite.txt

check:
	$(PY) sim/inspect_model.py

check-lipm:
	$(PY) sim/lipm_balance.py

check-lipm-2d:
	$(PY) sim/lipm_balance_2d.py

check-neutral:
	$(PY) sim/neutral_stance.py

check-torque:
	$(PY) sim/torque_pd.py

check-balance-diagnostic:
	$(PY) sim/torque_balance.py

check-balance-sweep:
	$(PY) sim/torque_balance.py --pitch-sign 1 --roll-sign 1
	$(PY) sim/torque_balance.py --pitch-sign -1 --roll-sign 1
	$(PY) sim/torque_balance.py --pitch-sign 1 --roll-sign -1
	$(PY) sim/torque_balance.py --pitch-sign -1 --roll-sign -1

check-actuator-response:
	$(PY) sim/actuator_response.py

check-balance-tune:
	$(PY) sim/tune_torque_balance.py

check-balance-stress:
	$(PY) sim/tune_torque_balance.py

check-com-balance-tune:
	$(PY) sim/tune_com_balance.py

check-pelvis-push:
	$(PY) sim/com_balance.py --force-location pelvis --force-y 2.5

check-wrench-response:
	$(PY) sim/wrench_response.py

check-footstep-planner:
	$(PY) sim/footstep_planner.py

check-swing-trajectory:
	$(PY) sim/swing_trajectory.py

check-leg-ik:
	$(PY) sim/leg_ik.py

check-leg-ik-lateral:
	$(PY) sim/leg_ik.py --lateral -0.03

check-leg-ik-17dof:
	$(PY) sim/leg_ik.py --model 17dof

check-leg-ik-17dof-lateral:
	$(PY) sim/leg_ik.py --model 17dof --lateral -0.03

check-single-support:
	$(PY) sim/single_support.py

check-single-support-tune:
	$(PY) sim/tune_single_support.py

check-single-support-disturbance:
	$(PY) sim/tune_single_support_disturbance.py

check-single-support-limits:
	$(PY) sim/tune_single_support_limits.py

check-single-support-com-tune:
	$(PY) sim/tune_single_support_com_feedback.py

check-single-step:
	$(PY) sim/single_step.py --swing-attitude-fraction 0.25

check-single-step-tune:
	$(PY) sim/tune_single_step.py

check-torque-pd-tune:
	$(PY) sim/tune_torque_pd.py

stand: stand-baseline

stand-baseline:
	cd sim && $(PY) stand.py

test:
	$(PY) -m unittest discover -s tests -v

test-controller:
	cd sim && $(PY) stand_balance.py && $(PY) controller_stand.py

mesh:
	cd sim && $(PY) build_mesh.py && $(PY) build_implicit.py && $(PY) view_mesh.py

clean:
	rm -f sim/MUJOCO_LOG.TXT
	find . -name '__pycache__' -type d -exec rm -rf {} +
