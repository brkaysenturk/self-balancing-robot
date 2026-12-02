"""
YTU CDTP - 5-Durumlu LQI Kontrolcusu ve Canli [M] PID<->LQI Gecis Webots Testi
HardwarePlantModel aktifken 5-durumlu ayrık LQI'nin +/-1.5 N itme altinda
dengesini korudugunu ve canli [M] gecisiyle ilac kutusunu dusurmedigini dogrular.
"""

import csv
from datetime import datetime
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]

from tests.webots._helpers import (  # noqa: E402
    build_clean_webots_env,
    has_webots,
    run_webots_world,
)


def run_lqi_test(out_dir: Path | None = None) -> None:
    if out_dir is not None:
        run_dir = out_dir
    else:
        run_dir = ROOT / "logs" / "validation" / "lqi_balance" / datetime.now().strftime("%Y-%m-%d_%H-%M-%S_%f")
    run_dir.mkdir(parents=True, exist_ok=True)
    telem_path = run_dir / "lqi_balance.csv"

    env = build_clean_webots_env(
        {
            "ROBOT_CONTROLLER": "lqi",
            "ROBOT_ENABLE_DOB": "0",
            "PID_LOG_PATH": str(telem_path),
            "WEBOTS_TEST_STEPS": "2200",
            "TEST_PUSH_COMMANDS": "500:1.5,1400:-1.5",
            "TEST_DRIVE_COMMANDS": "1800:M,1820:SPACE",
        }
    )

    res = run_webots_world(port=1285, env=env, timeout=75)

    assert res.returncode == 0, f"LQI Webots hata kodu ile kapandi: {res.returncode}\n{res.stderr}"
    assert "Robot devrildi" not in res.stdout, "Robot LQI veya [M] gecisi sirasinda devrildi!"
    assert "Ilac kutusu hazneden dustu" not in res.stdout, "Ilac kutusu LQI testinde dustu!"
    assert "Switched to PID Controller" in res.stdout, "Canli [M] LQI -> PID gecisi gerceklesmedi!"

    with telem_path.open(encoding="utf-8") as f:
        rows = list(csv.DictReader(f))

    # TelemetryLogger step % 2 == 0 (50 Hz) kaydeder -> 2200 adimda ~1100 kesintisiz satir
    assert len(rows) >= 1095, f"Eksik LQI telemetri kaydi: {len(rows)}"
    steps = [int(r["step"]) for r in rows]
    assert all(steps[i] - steps[i - 1] == 2 for i in range(1, len(steps))), (
        "LQI telemetri kaydinda eksik adim boslugu tespit edildi!"
    )
    max_tilt = max(abs(float(r["pitch_deg"])) for r in rows)
    tail_vel = max(abs(float(r["vel_meas_mps"])) for r in rows if float(r["time_s"]) >= 19.5)
    assert max_tilt < 10.0, f"LQI asiri govde yatisi: {max_tilt:.2f} deg"
    assert tail_vel < 0.04, f"LQI/[M] gecis sonrasi hiz sonmedi: {tail_vel:.4f} m/s"


@pytest.mark.simulation
@pytest.mark.skipif(not has_webots(), reason="Webots calistirilabilir dosyasi bulunamadi")
def test_simulation_lqi_and_mode_switch(tmp_path: Path) -> None:
    run_lqi_test(out_dir=tmp_path)


if __name__ == "__main__":
    run_lqi_test()
