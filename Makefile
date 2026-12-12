PY ?= python3

.PHONY: help setup setup-dev check stand torque-smoke test test-experimental-17dof support-17 verify diagnostics test-controller mesh clean

help:
	@echo "make setup           Install runtime dependencies"
	@echo "make setup-dev       Install runtime + test dependencies"
	@echo "make check           Compile and inspect all MuJoCo model variants"
	@echo "make stand           Run legacy servo diagnostic (not a load estimate)"
	@echo "make torque-smoke    Run the torque-actuator smoke test"
	@echo "make test            Run automated regression tests"
	@echo "make test-experimental-17dof  Test ankle-roll model and single-support cases"
	@echo "make support-17      Run left/right one-second single-support probes"
	@echo "make verify          Run model check + torque smoke + regression tests"
	@echo "make diagnostics    Run contact audit and stance perturbation diagnostics"
	@echo "make test-controller Run legacy controller comparison diagnostics"
	@echo "make mesh            Regenerate coarse/fused meshes and projections"
	@echo "make clean           Remove Python/MuJoCo transient files"

setup:
	$(PY) -m pip install -r requirements.txt

setup-dev:
	$(PY) -m pip install -r requirements-dev.txt

check:
	$(PY) sim/model_check.py

stand:
	$(PY) sim/stand.py

torque-smoke:
	$(PY) sim/torque_pd.py

test:
	$(PY) -m pytest -q

test-experimental-17dof:
	$(PY) -m pytest -q tests/test_17dof_model.py tests/test_single_support.py

support-17:
	$(PY) sim/single_support.py --stance-side L --duration 1.0
	$(PY) sim/single_support.py --stance-side R --duration 1.0

verify: check torque-smoke test

diagnostics:
	$(PY) sim/contact_audit.py
	$(PY) sim/stand_balance.py
	$(PY) sim/controller_stand.py
	$(PY) sim/perturbation_sweep.py

test-controller:
	$(PY) sim/stand_balance.py
	$(PY) sim/controller_stand.py

mesh:
	$(PY) sim/build_mesh.py
	$(PY) sim/build_implicit.py
	$(PY) sim/view_mesh.py

clean:
	rm -f sim/MUJOCO_LOG.TXT
	find . -name '__pycache__' -type d -prune -exec rm -rf {} +
	find . -name '*.pyc' -delete
