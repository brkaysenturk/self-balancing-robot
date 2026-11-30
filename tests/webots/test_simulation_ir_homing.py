"""
YTU CDTP - Modül C & E 38 kHz IR Alıcı-Verici İstasyona Otonom Yanaşma Doğrulama Testi
Robotun 30 cm yaklaşma konisi içerisinden (açısal ve yanal kaçıklıklı başlangıç konumundan)
2x TSOP2238 IR alıcısı ve 38 kHz IR verici fener nirengisiyle istasyona yönelip
ilaç kutusunu düşürmeden hedef mesafede otonom duruşunu Webots fizik motorunda doğrular.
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

from self_balancing_robot import CONFIG
from tests.webots.test_simulation_pid import (
    get_webots_executable,
    has_webots,
    webots_subprocess_kwargs,
)


def run_single_pose(pose_str: str, steps: int = 2400) -> None:
    world_path = ROOT / "webots" / "worlds" / "self_balancing_robot.wbt"
    webots_exe = get_webots_executable()

    run_dir = ROOT / "logs" / "validation" / "homing" / datetime.now().strftime("%Y-%m-%d_%H-%M-%S_%f")
    run_dir.mkdir(parents=True, exist_ok=True)
    eval_path = run_dir / "evaluation.csv"
    telem_path = run_dir / "telemetry.csv"

    env = os.environ.copy()
    env["PYTHONUTF8"] = "1"
    env["PID_LOG_PATH"] = str(telem_path)
    env["PID_EVALUATION_PATH"] = str(eval_path)
    env["WEBOTS_TEST_STEPS"] = str(steps)
    env["TEST_INIT_POSE"] = pose_str
    env["TEST_DRIVE_COMMANDS"] = "100:H"
    env.pop("TEST_PUSH_COMMANDS", None)

    print("=" * 70)
    print(f"Modül C & E: 38 kHz IR Alıcı-Verici Yanaşma Testi | Başlangıç: {pose_str}")
    print("=" * 70)

    res = subprocess.run(
        [
            webots_exe,
            "--port=1288",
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
    final_yaw_deg = abs(float(rows[-1]["yaw"])) * 180.0 / 3.141592653589793
    final_front_y = final_y + CONFIG.homing.receiver_forward_offset_m
    max_front_y = max(float(r["position"]) + CONFIG.homing.receiver_forward_offset_m for r in rows)
    max_abs_x_in_funnel = max(
        (
            abs(float(r["position_x"]))
            for r in rows
            if float(r["position"]) + CONFIG.homing.receiver_forward_offset_m >= 1.380
        ),
        default=0.0,
    )

    # İstasyon dayanak tamponu ön yüzü Y = 1.453 m, iç düz mavi kılavuz açıklığı +/- 81 mm
    # (75 mm yarı-şasi genişliği çıkarıldığında yanal çarpışmasız koridor |X| <= 0.012 m).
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


def run_homing_test() -> None:
    # 1. Senaryo: Sol-yakın açılı yaklaşma (X = -10 cm, Y = 1.12 m, yaw = -12.6 deg) -> S-eğrisi
    run_single_pose("-0.10,1.12,-0.22", steps=2200)
    # 2. Senaryo: Sağ sınır yaklaşması (X = +14 cm, Y = 1.12 m, yaw = +16 deg) -> S-eğrisi
    run_single_pose("0.14,1.12,0.28", steps=2600)
    # 3. Senaryo: Şartname +/-45 deg koni sınırının üstünde +55 deg paylı yanal kaçık başlangıç
    run_single_pose("-0.14,1.14,0.96", steps=2600)
    print("\n[BASARILI] Tüm 38 kHz IR Alıcı-Verici İstasyona Otonom Yanaşma Testleri Tamamlandı!")


@pytest.mark.simulation
@pytest.mark.skipif(not has_webots(), reason="Webots çalıştırılabilir dosyası bulunamadı")
def test_simulation_ir_homing() -> None:
    run_homing_test()


if __name__ == "__main__":
    run_homing_test()
