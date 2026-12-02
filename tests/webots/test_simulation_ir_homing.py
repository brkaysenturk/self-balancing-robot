"""
YTU CDTP - Modül C & E 38 kHz IR Alıcı-Verici İstasyona Otonom Yanaşma Doğrulama Testi
Robotun 30 cm yaklaşma konisi içerisinden (açısal ve yanal kaçıklıklı başlangıç konumundan)
2x TSOP2238 IR alıcısı ve 38 kHz IR verici fener nirengisiyle istasyona yönelip
ilaç kutusunu düşürmeden hedef mesafede otonom duruşunu Webots fizik motorunda doğrular.
"""

import csv
from datetime import datetime
import math
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]

from self_balancing_robot import CONFIG  # noqa: E402
from tests.webots._helpers import (  # noqa: E402
    build_clean_webots_env,
    has_webots,
    run_webots_world,
)


def run_single_pose(pose_str: str, steps: int = 2400, out_dir: Path | None = None) -> None:
    if out_dir is not None:
        run_dir = out_dir / pose_str.replace(",", "_")
    else:
        run_dir = ROOT / "logs" / "validation" / "homing" / datetime.now().strftime("%Y-%m-%d_%H-%M-%S_%f")
    run_dir.mkdir(parents=True, exist_ok=True)
    eval_path = run_dir / "evaluation.csv"
    telem_path = run_dir / "telemetry.csv"

    env = build_clean_webots_env(
        {
            "PID_LOG_PATH": str(telem_path),
            "PID_EVALUATION_PATH": str(eval_path),
            "WEBOTS_TEST_STEPS": str(steps),
            "TEST_INIT_POSE": pose_str,
            "TEST_DRIVE_COMMANDS": "100:H",
        }
    )

    print("=" * 70)
    print(f"Modül C & E: 38 kHz IR Alıcı-Verici Yanaşma Testi | Başlangıç: {pose_str}")
    print("=" * 70)

    res = run_webots_world(port=1288, env=env, timeout=75)

    if res.stderr:
        print(res.stderr)

    assert res.returncode == 0, f"Webots hata kodu ile kapandı: {res.returncode}"
    assert "Robot devrildi" not in res.stdout, "Robot yanaşma sırasında devrildi!"
    assert "Ilac kutusu hazneden dustu" not in res.stdout, "İlaç kutusu yanaşma sırasında düştü!"
    assert "[IR DOCKED]" in res.stdout, f"Robot ({pose_str}) hedef sürede IR istasyonuna yanaşıp duramadı!"

    with eval_path.open(encoding="utf-8") as f:
        rows = list(csv.DictReader(f))

    tail_rows = [r for r in rows if float(r["time"]) >= (steps * 0.01 - 2.5)]
    tail_vel = max(abs(float(r["velocity"])) for r in tail_rows)
    final_y = float(rows[-1]["position"])
    final_x = float(rows[-1]["position_x"])
    final_yaw_rad = float(rows[-1]["yaw"])
    final_yaw_deg = abs(final_yaw_rad) * 180.0 / math.pi
    fwd_off = CONFIG.homing.receiver_forward_offset_m
    final_front_y = final_y + fwd_off * math.cos(final_yaw_rad)
    max_front_y = max(
        float(r["position"]) + fwd_off * math.cos(float(r["yaw"]))
        for r in rows
    )
    max_abs_x_in_funnel = max(
        (
            abs(float(r["position_x"]))
            for r in rows
            if float(r["position"]) + fwd_off * math.cos(float(r["yaw"])) >= 1.380
        ),
        default=0.0,
    )

    print(
        f"[{pose_str}] Son Ön Y: {final_front_y:.3f} m | Tepe Ön Y: {max_front_y:.3f} m (< 1.448 m) | "
        f"Huni İçi Max |X|: {max_abs_x_in_funnel * 100:.2f} cm (< 1.40 cm) | "
        f"Son |X|: {abs(final_x) * 100:.2f} cm | Son |Yaw|: {final_yaw_deg:.1f} deg | "
        f"Son 2.5s Hız: {tail_vel:.4f} m/s"
    )
    assert 1.418 <= final_front_y <= 1.448, (
        f"Yanaşma duruş konumu şarj tamponu temas bölgesi dışında: {final_front_y:.3f} m"
    )
    assert max_front_y <= 1.448, (
        f"İstasyon tamponuna çarpma tespit edildi! Tepe Ön Kenar Y: {max_front_y:.4f} m (Sınır: 1.448 m)"
    )
    assert max_abs_x_in_funnel <= 0.014, (
        f"Mavi yan kılavuzlara çarpma tespit edildi! Huni içi Max |X|: {max_abs_x_in_funnel * 100:.2f} cm (Sınır: 1.40 cm)"
    )
    assert final_yaw_deg <= 6.0, (
        f"Robot istasyonda çapraz kaldı! Son |Yaw|: {final_yaw_deg:.2f} deg (Sınır: 6.0 deg)"
    )
    assert tail_vel < 0.04, f"İstasyonda duruş hızı sönümlenmedi: {tail_vel:.4f} m/s"


def run_homing_test(out_dir: Path | None = None) -> None:
    run_single_pose("-0.10,1.12,-0.22", steps=2200, out_dir=out_dir)
    run_single_pose("0.14,1.12,0.28", steps=2600, out_dir=out_dir)
    run_single_pose("-0.14,1.14,0.96", steps=2600, out_dir=out_dir)
    print("\n[BASARILI] Tüm 38 kHz IR Alıcı-Verici İstasyona Otonom Yanaşma Testleri Tamamlandı!")


@pytest.mark.simulation
@pytest.mark.skipif(not has_webots(), reason="Webots çalıştırılabilir dosyası bulunamadı")
def test_simulation_ir_homing(tmp_path: Path) -> None:
    run_homing_test(out_dir=tmp_path)


if __name__ == "__main__":
    run_homing_test()
