"""
YTU CDTP - 5-Durumlu LQI Kontrolcusu ve Canli [M] PID<->LQI Gecis Webots Testi
HardwarePlantModel aktifken 5-durumlu ayrık LQI'nin +/-1.5 N itme altinda
dengesini korudugunu ve canli [M] gecisiyle ilac kutusunu dusurmedigini dogrular.
"""

import csv
from datetime import datetime
import os
from pathlib import Path
import subprocess
import sys

import pytest

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tests.webots.test_simulation_pid import (
    get_webots_executable,
    has_webots,
    webots_subprocess_kwargs,
)


def run_lqi_test() -> None:
    world_path = ROOT / "webots" / "worlds" / "self_balancing_robot.wbt"
    webots_exe = get_webots_executable()

    run_dir = ROOT / "logs" / "validation" / "lqi_balance" / datetime.now().strftime("%Y-%m-%d_%H-%M-%S_%f")
    run_dir.mkdir(parents=True, exist_ok=True)
    telem_path = run_dir / "lqi_balance.csv"

    env = os.environ.copy()
    env["ROBOT_CONTROLLER"] = "lqi"
    env["ROBOT_ENABLE_DOB"] = "0"
    env["PID_LOG_PATH"] = str(telem_path)
    env["WEBOTS_TEST_STEPS"] = "2200"
    env["TEST_PUSH_COMMANDS"] = "500:1.5,1400:-1.5"
    env["TEST_DRIVE_COMMANDS"] = "1800:M,1820:SPACE"

    res = subprocess.run(
        [
            webots_exe,
            "--port=1285",
            "--batch",
            "--no-rendering",
            "--minimize",
            "--mode=fast",
            "--stdout",
            "--stderr",
            str(world_path),
        ],
        cwd=str(ROOT),
        env=env,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        timeout=75,
        **webots_subprocess_kwargs(),
    )

    assert res.returncode == 0, f"LQI Webots hata kodu ile kapandi: {res.returncode}\n{res.stderr}"
    assert "Robot devrildi" not in res.stdout, "Robot LQI veya [M] gecisi sirasinda devrildi!"
    assert "Ilac kutusu hazneden dustu" not in res.stdout, "Ilac kutusu LQI testinde dustu!"
    assert "Switched to PID Controller" in res.stdout, "Canli [M] LQI -> PID gecisi gerceklesmedi!"

    with telem_path.open(encoding="utf-8") as f:
        rows = list(csv.DictReader(f))

    assert len(rows) >= 1000, f"Eksik LQI telemetri kaydi: {len(rows)}"
    max_tilt = max(abs(float(r["pitch_deg"])) for r in rows)
    tail_vel = max(abs(float(r["vel_meas_mps"])) for r in rows if float(r["time_s"]) >= 19.5)
    assert max_tilt < 10.0, f"LQI asiri govde yatisi: {max_tilt:.2f} deg"
    assert tail_vel < 0.04, f"LQI/[M] gecis sonrasi hiz sonmedi: {tail_vel:.4f} m/s"


@pytest.mark.simulation
@pytest.mark.skipif(not has_webots(), reason="Webots calistirilabilir dosyasi bulunamadi")
def test_simulation_lqi_and_mode_switch() -> None:
    run_lqi_test()


if __name__ == "__main__":
    run_lqi_test()
