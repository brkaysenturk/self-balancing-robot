"""
YTU CDTP - DC Motor & TB6612 Gerilim/PWM (Tork) Modeli Doğrulama Testi
Gerçekçi DC motor modeli (Ters EMK + Direnç + Redüktör Sürtünmesi) ve
ESP32 PWM / Gerilim tabanlı kontrolcünün statik denge ve yük güvenliği performansını doğrular.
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


def run_pid_test(out_dir: Path | None = None) -> None:
    telemetry_dir = out_dir if out_dir is not None else (ROOT / "logs" / "validation" / "pid_balance")
    telemetry_dir.mkdir(parents=True, exist_ok=True)
    timestamp = datetime.now().strftime("%Y-%m-%d_%H-%M-%S_%f")
    telemetry_path = telemetry_dir / f"pid_balance_{timestamp}.csv"

    env = build_clean_webots_env(
        {
            "PID_LOG_PATH": str(telemetry_path),
            "WEBOTS_TEST_STEPS": "3000",
            # t=15s (adım 1500) anında 1.5 N impuls dürtme kuvveti
            "TEST_PUSH_COMMANDS": "1500:1.5",
        }
    )

    print("=" * 65)
    print("Şartname Ö1.1: Gerilim/PWM 30s Statik Denge ve 1.5 N Yük Testi")
    print("=" * 65)

    res = run_webots_world(port=1280, env=env, timeout=75)

    print("=== WEBOTS CIKTISI ===")
    print(res.stdout)
    if res.stderr:
        print("=== UYARILAR / HATALAR ===")
        print(res.stderr)

    assert res.returncode == 0, f"Simulasyon sureci hata ile sonlandi! Cikis kodu: {res.returncode}"
    assert "Robot devrildi" not in res.stdout, "Robot simülasyonda devrildi!"
    assert "Ilac kutusu hazneden dustu" not in res.stdout, "Aspirin kutusu hazneden dustu!"

    assert telemetry_path.exists(), "Telemetri dosyasi olusturulamadi!"
    records = []
    with telemetry_path.open("r", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            records.append(
                {
                    "time_s": float(row["time_s"]),
                    "step": int(row["step"]),
                    "pitch_deg": float(row["pitch_deg"]),
                    "pos_m": float(row.get("pos_m", 0.0)),
                    "velocity": float(row["vel_meas_mps"]),
                    "cmd_left": float(row["cmd_left_volts"]),
                }
            )

    # TelemetryLogger step % 2 == 0 (50 Hz) kaydeder -> 3000 adimda ~1500 kesintisiz satir
    assert len(records) >= 1495, f"Eksik telemetri verisi! Alinan kayit: {len(records)}"
    assert all(records[i]["step"] - records[i - 1]["step"] == 2 for i in range(1, len(records))), (
        "Telemetri kaydinda eksik adim boslugu tespit edildi!"
    )
    assert records[-1]["time_s"] >= 29.8, f"Simulasyon suresi yetersiz: {records[-1]['time_s']}s"
    assert records[-1]["step"] >= 2990, f"Simulasyon adimi eksik: {records[-1]['step']}"

    static_records = [r for r in records if r["time_s"] < 14.5]
    avg_static_pitch = sum(abs(r["pitch_deg"]) for r in static_records) / len(static_records)
    print(f"\nIlk 14.5s Ortalama Eğim: {avg_static_pitch:.4f} derece")
    assert avg_static_pitch < 0.35, f"Statik denge acisi yuksek: {avg_static_pitch:.4f} deg"

    tail = [r for r in records if r["time_s"] >= 27.0]
    assert max(abs(r["velocity"]) for r in tail) < 0.03, "Durtme sonrasi hiz sonmedi"
    assert max(abs(r["pitch_deg"]) for r in records) < 15.0, "Asiri govde yatışı"

    # Şartname Ö1.4: +10 ve -10 derece başlangıç eğimlerinden 10 s içinde toparlanma
    for idx, init_deg in enumerate((10.0, -10.0), start=1):
        tilt_path = telemetry_dir / f"pid_tilt_{int(init_deg)}_{timestamp}.csv"
        env_tilt = build_clean_webots_env(
            {
                "PID_LOG_PATH": str(tilt_path),
                "WEBOTS_TEST_STEPS": "1000",
                "TEST_INIT_PITCH_DEG": f"{init_deg:.1f}",
            }
        )
        res_tilt = run_webots_world(port=1280 + idx, env=env_tilt, timeout=75)
        assert res_tilt.returncode == 0, (
            f"{init_deg:+.0f} deg toparlanma testi hata kodu ile sonlandi: {res_tilt.returncode}"
        )
        assert "Robot devrildi" not in res_tilt.stdout, (
            f"Robot {init_deg:+.0f} deg baslangic egiminden devrildi!"
        )
        assert "Ilac kutusu hazneden dustu" not in res_tilt.stdout, (
            f"Ilac kutusu {init_deg:+.0f} deg baslangic egiminde dustu!"
        )
        with tilt_path.open("r", encoding="utf-8") as f_tilt:
            tilt_rows = [
                {
                    "time_s": float(row["time_s"]),
                    "pitch_deg": float(row["pitch_deg"]),
                    "velocity": float(row["vel_meas_mps"]),
                }
                for row in csv.DictReader(f_tilt)
            ]
        tail_tilt = [r for r in tilt_rows if r["time_s"] >= 8.0]
        assert tail_tilt and max(abs(r["pitch_deg"]) for r in tail_tilt) < 2.0, (
            f"{init_deg:+.0f} deg toparlanma sonrasi egim sönmedi"
        )
        assert max(abs(r["velocity"]) for r in tail_tilt) < 0.05, (
            f"{init_deg:+.0f} deg toparlanma sonrasi hiz sönmedi"
        )

    print("\n[BASARILI] Şartname Ö1.1 (30s Denge + 1.5 N) ve Ö1.4 (+10/-10 deg Toparlanma) Tamamlandı!")


def run_passive_instability_pretest(out_dir: Path | None = None) -> None:
    """Şartname Bölüm 4.1: Motorlar enerjisizken +10/-10 deg eğimden 5 s içinde pasif kalamama."""
    telemetry_dir = out_dir if out_dir is not None else (ROOT / "logs" / "validation" / "passive_pretest")
    telemetry_dir.mkdir(parents=True, exist_ok=True)
    timestamp = datetime.now().strftime("%Y-%m-%d_%H-%M-%S_%f")

    for idx, init_deg in enumerate((10.0, -10.0), start=1):
        telemetry_path = telemetry_dir / f"passive_{int(init_deg)}_{timestamp}.csv"
        env = build_clean_webots_env(
            {
                "PID_LOG_PATH": str(telemetry_path),
                "WEBOTS_TEST_STEPS": "500",
                "TEST_INIT_PITCH_DEG": f"{init_deg:.1f}",
                "ROBOT_PASSIVE_TEST": "1",
            }
        )
        res = run_webots_world(port=1292 + idx, env=env, timeout=60)
        assert res.returncode == 1, (
            f"Pasif on test ({init_deg:+.0f} deg) devrilme kodu 1 donmedi (rc={res.returncode}):\n"
            f"{res.stdout}\n{res.stderr}"
        )
        assert telemetry_path.exists(), (
            f"Pasif on test ({init_deg:+.0f} deg) telemetri CSV olusturmadi (baslangic cokmesi?):\n"
            f"{res.stdout}\n{res.stderr}"
        )
        with telemetry_path.open("r", encoding="utf-8") as f:
            records = list(csv.DictReader(f))
        assert records, f"Pasif on test ({init_deg:+.0f} deg) telemetri kaydi bos!"
        last_step = int(records[-1]["step"])
        assert last_step < 500, (
            f"Pasif on test ({init_deg:+.0f} deg) 5s icinde devrilmedi (step={last_step})"
        )
        assert all(
            abs(float(r["cmd_left_volts"])) < 1e-6 and abs(float(r["cmd_right_volts"])) < 1e-6
            for r in records
        ), f"Pasif on test ({init_deg:+.0f} deg) sirasinda motor gerilimi sifir degil!"
        peak_signed_pitch = max(
            (float(r["pitch_deg"]) for r in records),
            key=abs,
        )
        assert abs(peak_signed_pitch) > abs(init_deg) + 10.0 and (peak_signed_pitch * init_deg > 0.0), (
            f"Pasif on test ({init_deg:+.0f} deg) beklenen yonde devrilme gostermedi: "
            f"peak_pitch={peak_signed_pitch:+.2f} deg"
        )


@pytest.mark.simulation
@pytest.mark.skipif(not has_webots(), reason="Webots çalıştırılabilir dosyası bulunamadı")
def test_simulation_passive_instability_pretest(tmp_path: Path) -> None:
    run_passive_instability_pretest(out_dir=tmp_path)


@pytest.mark.simulation
@pytest.mark.skipif(not has_webots(), reason="Webots çalıştırılabilir dosyası bulunamadı")
def test_simulation_pid_balance(tmp_path: Path) -> None:
    run_pid_test(out_dir=tmp_path)


if __name__ == "__main__":
    run_pid_test()
