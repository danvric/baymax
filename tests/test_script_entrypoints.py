from __future__ import annotations

import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SIM = ROOT / "sim"


def run_from_external_working_directory(script: str, expected: str, tmp_path: Path) -> None:
    result = subprocess.run(
        [sys.executable, str(SIM / script)],
        cwd=tmp_path,
        check=True,
        text=True,
        capture_output=True,
        timeout=45,
    )
    assert expected in result.stdout, result.stdout


def test_model_checker_does_not_depend_on_current_working_directory(tmp_path: Path) -> None:
    run_from_external_working_directory("model_check.py", "total mass kg: 34.2", tmp_path)


def test_torque_smoke_script_does_not_depend_on_current_working_directory(tmp_path: Path) -> None:
    run_from_external_working_directory("torque_pd.py", "=== 力矩 PD 持角", tmp_path)
