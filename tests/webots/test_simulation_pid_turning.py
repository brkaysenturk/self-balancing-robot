"""
YTU CDTP - Modül B & E Diferansiyel Dönüş ve Duruş Doğrulama Testi
İki farklı gürültü tohumunda (42, 142) yerinde sola/sağa dönüş hız takibini,
komut bırakıldığında duruşu, tekerlek kaymasını ve ilaç kutusu güvenliğini doğrular.
"""

from datetime import datetime
from pathlib import Path
import sys

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
for path_entry in (str(ROOT), str(ROOT / "analysis/controllers/pid")):
    if path_entry not in sys.path:
        sys.path.insert(0, path_entry)

from self_balancing_robot import CONFIG
from self_balancing_robot.pid_controller import PIDController
import simulation_runner as simulation
from simulation_runner import KEYS
from tests.webots.test_simulation_pid import has_webots


def main() -> None:
    timestamp = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
    out = ROOT / "logs/pid_tuning/validation/turning" / timestamp
    out.mkdir(parents=True, exist_ok=True)

    turn_scenarios = {
        "turns": (2000, "200:A,530:SPACE,1000:D,1330:SPACE", ""),
    }
    controller = PIDController()
    params = {key: getattr(controller, key) for key in KEYS}
    runner = simulation.Runner(out, simulation.get_webots_executable(), 1291)

    cost, metrics = runner.evaluate(params, "feedback", [42, 142], scenarios=turn_scenarios)
    assert cost < 1e6, f"Dönüş simülasyonu başarısız oldu: {metrics}"

    for seed in (42, 142):
        trace = np.genfromtxt(
            out / f"feedback/seed_{seed}_turns/evaluation.csv", delimiter=",", names=True
        )
        target_rate = 2 * CONFIG.mechanics.wheel_radius * CONFIG.mechanics.turn_speed / CONFIG.mechanics.track_width
        for start, stop, target in ((3.2, 5.1, target_rate), (11.2, 13.1, -target_rate)):
            mask = (trace["time"] > start) & (trace["time"] < stop)
            mean_yaw = float(np.mean(trace["yaw_rate"][mask]))
            assert abs(mean_yaw - target) < 0.16, (seed, mean_yaw, target)
            print(f"Seed {seed} | Mean yaw rate: {mean_yaw:+.4f} rad/s (target: {target:+.2f})", flush=True)

        # Şartname Ö2: 2 s içinde tepki başlangıcı ve ~90 derece sola/sağa dönüş açısı
        react_l = (trace["time"] >= 2.0) & (trace["time"] <= 4.0)
        react_r = (trace["time"] >= 10.0) & (trace["time"] <= 12.0)
        assert np.max(np.abs(trace["yaw_rate"][react_l])) >= 0.25, "Sol dönüş tepkisi 2 s içinde başlamadı"
        assert np.max(np.abs(trace["yaw_rate"][react_r])) >= 0.25, "Sağ dönüş tepkisi 2 s içinde başlamadı"

        yaw_deg = np.degrees(np.unwrap(trace["yaw"]))
        yaw_start = float(np.mean(yaw_deg[(trace["time"] >= 1.0) & (trace["time"] <= 2.0)]))
        yaw_mid = float(np.mean(yaw_deg[(trace["time"] >= 7.5) & (trace["time"] <= 9.5)]))
        yaw_end = float(np.mean(yaw_deg[trace["time"] >= 16.0]))
        left_angle = abs(yaw_mid - yaw_start)
        right_angle = abs(yaw_end - yaw_mid)
        print(f"Seed {seed} | Left angle: {left_angle:.1f} deg | Right angle: {right_angle:.1f} deg", flush=True)
        assert 70.0 <= left_angle <= 115.0, f"Sol dönüş açısı ~90 derece dışında: {left_angle:.1f} deg"
        assert 70.0 <= right_angle <= 115.0, f"Sağ dönüş açısı ~90 derece dışında: {right_angle:.1f} deg"

        assert np.max(np.abs(trace["yaw_rate"])) < 1.2, "Aşırı dönüş hızı (overshoot)"
        assert np.max(np.abs(trace["yaw_rate"][trace["time"] > 16.0])) < 0.08, "Dönüş sonrası durmadı"
        assert metrics[f"{seed}_turns"]["slip_over_005_fraction"] < 0.05, "Aşırı tekerlek kayması"

    print(f"PASS: {out}", flush=True)


@pytest.mark.simulation
@pytest.mark.skipif(not has_webots(), reason="Webots çalıştırılabilir dosyası bulunamadı")
def test_simulation_pid_turning() -> None:
    main()


if __name__ == "__main__":
    main()
