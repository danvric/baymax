PY ?= python3

.PHONY: help setup check stand stand-baseline test test-controller mesh clean

help:
	@echo "make setup          安装 Python 依赖"
	@echo "make check         校验模型：DOF / 质量 / 质心"
	@echo "make stand-baseline 旧位置伺服失败基线（已知会倒地，不是验收）"
	@echo "make stand          兼容别名：同上，不代表站立成功"
	@echo "make test          运行 MuJoCo 模型回归测试"
	@echo "make test-controller  跑会翻倒的两个控制基线（用于验证结论）"
	@echo "make mesh          重新生成外形网格与三视图"
	@echo "make clean         清理缓存文件"

setup:
	$(PY) -m pip install -r requirements.txt

check:
	$(PY) sim/inspect_model.py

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
