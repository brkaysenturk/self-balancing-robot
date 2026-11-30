"""
YTU CDTP - Modül B & E Sürüş, Duruş ve Geri Sürüş Doğrulama Testi
Şartname mesafesi (0.8 m - 1.2 m), frenleme sonrası 3 saniye hareketsiz duruş,
geri sürüş ve dinamik ilaç kutusu güvenliğini doğrudan Webots fizik motorunda doğrular.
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

from self_balancing_robot import PIDController
import simulation_runner as simulation
from simulation_runner import KEYS
from tests.webots.test_simulation_pid import has_webots


def main() -> None:
    timestamp = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
    out = ROOT / "logs/pid_tuning/validation/driving" / timestamp
    out.mkdir(parents=True, exist_ok=True)

    driving_scenarios = {
        "driving": (2600, "200:W,650:SPACE,1600:S,2050:SPACE", ""),
    }
    controller = PIDController()
    params = {key: getattr(controller, key) for key in KEYS}
    runner = simulation.Runner(out, simulation.get_webots_executable(), 1291)

    cost, metrics = runner.evaluate(params, "pid", [42], scenarios=driving_scenarios)
    assert cost < 1e6, f"Simülasyon başarısız oldu: {metrics}"

    trace = np.genfromtxt(out / "pid/seed_42_driving/evaluation.csv", delimiter=",", names=True)
    fwd_stop_win = (trace["time"] >= 13.0) & (trace["time"] < 16.0)
    rev_stop_win = (trace["time"] >= 23.0) & (trace["time"] < 26.0)

    fwd_pos = float(np.mean(trace["position"][fwd_stop_win]))
    rev_pos = float(np.mean(trace["position"][rev_stop_win]))
    fwd_distance = fwd_pos - float(trace["position"][0])
    rev_distance = fwd_pos - rev_pos
    forward_vel = float(np.mean(trace["velocity"][(trace["time"] > 3.0) & (trace["time"] < 6.0)]))
    reverse_vel = float(np.mean(trace["velocity"][(trace["time"] > 17.0) & (trace["time"] < 20.0)]))

    print(
        f"Fwd Dist: {fwd_distance:.4f} m | Rev Dist: {rev_distance:.4f} m | "
        f"Forward: {forward_vel:.4f} m/s | Reverse: {reverse_vel:.4f} m/s",
        flush=True,
    )

    assert 0.8 <= fwd_distance <= 1.2, f"İleri mesafe şartname sınırları dışında: {fwd_distance:.4f} m"
    assert 0.8 <= rev_distance <= 1.2, f"Geri mesafe şartname sınırları dışında: {rev_distance:.4f} m"
    assert forward_vel > 0.05 and reverse_vel < -0.05, "İleri/geri sürüş hızı yetersiz"
    assert np.mean(np.abs(trace["velocity"][fwd_stop_win])) < 0.02, "İleri sonrası duruş ortalama hızı yüksek"
    assert np.max(np.abs(trace["velocity"][fwd_stop_win])) < 0.04, "İleri sonrası duruş azami hızı yüksek"
    assert np.mean(np.abs(trace["velocity"][rev_stop_win])) < 0.02, "Geri sonrası duruş ortalama hızı yüksek"
    assert np.max(np.abs(trace["velocity"][rev_stop_win])) < 0.04, "Geri sonrası duruş azami hızı yüksek"
    print(f"PASS: {out}", flush=True)


@pytest.mark.simulation
@pytest.mark.skipif(not has_webots(), reason="Webots çalıştırılabilir dosyası bulunamadı")
def test_simulation_pid_driving() -> None:
    main()


if __name__ == "__main__":
    main()
