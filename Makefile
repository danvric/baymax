PY ?= python3

.PHONY: help setup setup-dev check stand torque-smoke test test-experimental-17dof support-17 check-lipm check-lipm-2d check-footstep-planner check-swing-trajectory check-neutral-stance check-torque-balance check-com-balance verify diagnostics test-controller mesh clean

help:
	@echo "make setup           Install runtime dependencies"
	@echo "make setup-dev       Install runtime + test dependencies"
	@echo "make check           Compile and inspect all MuJoCo model variants"
	@echo "make stand           Run legacy servo diagnostic (not a load estimate)"
	@echo "make torque-smoke    Run the torque-actuator smoke test"
	@echo "make test            Run automated regression tests"
	@echo "make test-experimental-17dof  Test ankle-roll model and single-support cases"
	@echo "make support-17      Run left/right one-second single-support probes"
	@echo "make check-lipm      Run 1D analytical LIPM sandbox"
	@echo "make check-lipm-2d   Run 2D analytical LIPM sandbox"
	@echo "make check-footstep-planner  Run LIPM capture-step planner"
	@echo "make check-swing-trajectory  Sample quintic swing-foot reference"
	@echo "make check-neutral-stance  Run 2 s zero-disturbance contact hold"
	@echo "make check-torque-balance  Run small torque-impulse recovery probe"
	@echo "make check-com-balance     Run 5 N CoM-feedback push probe"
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

check-lipm:
	$(PY) sim/lipm_balance.py

check-lipm-2d:
	$(PY) sim/lipm_balance_2d.py

check-footstep-planner:
	$(PY) sim/footstep_planner.py

check-swing-trajectory:
	$(PY) sim/swing_trajectory.py

check-neutral-stance:
	$(PY) sim/neutral_stance.py

check-torque-balance:
	$(PY) sim/torque_balance.py

check-com-balance:
	$(PY) sim/com_balance.py --force-y 5.0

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
