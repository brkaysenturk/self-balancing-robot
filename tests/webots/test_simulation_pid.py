"""
YTU CDTP - DC Motor & TB6612 Gerilim/PWM (Tork) Modeli Doğrulama Testi
Gerçekçi DC motor modeli (Ters EMK + Direnç + Redüktör Sürtünmesi) ve
ESP32 PWM / Gerilim tabanlı kontrolcünün statik denge ve yük güvenliği performansını doğrular.
"""

import csv
from datetime import datetime
import os
import shutil
import subprocess

import pytest


def get_webots_executable() -> str:
    """Webots çalıştırılabilir dosya yolunu sistem ve ortam değişkenlerinden bulur."""
    env_path = os.environ.get("WEBOTS_EXECUTABLE") or os.environ.get("WEBOTS_HOME")
    if env_path:
        if os.path.isfile(env_path):
            return env_path
        candidate_win = os.path.join(env_path, "msys64", "mingw64", "bin", "webots.exe")
        if os.path.isfile(candidate_win):
            return candidate_win
        candidate_nix = os.path.join(env_path, "bin", "webots")
        if os.path.isfile(candidate_nix):
            return candidate_nix

    which_path = shutil.which("webots")
    if which_path and os.path.isfile(which_path):
        return which_path

    candidates = [
        r"C:\Program Files\Webots\msys64\mingw64\bin\webots.exe",
        "/usr/local/bin/webots",
        "/usr/bin/webots",
        "/snap/bin/webots",
        "/Applications/Webots.app/Contents/MacOS/webots",
    ]
    for candidate in candidates:
        if os.path.exists(candidate):
            return candidate

    raise FileNotFoundError(
        "Webots çalıştırılabilir dosyası bulunamadı! Lütfen WEBOTS_EXECUTABLE ortam değişkenini ayarlayın."
    )


def has_webots() -> bool:
    """Webots çalıştırılabilir dosyasının sistemde kurulu olup olmadığını kontrol eder."""
    try:
        get_webots_executable()
        return True
    except FileNotFoundError:
        return False


def webots_subprocess_kwargs() -> dict[str, int]:
    """Windows üzerinde masaüstünü kilitlememek için düşük işlem önceliği bayrağı döndürür."""
    if os.name == "nt":
        return {"creationflags": getattr(subprocess, "BELOW_NORMAL_PRIORITY_CLASS", 0)}
    return {}


def run_pid_test() -> None:
    project_root = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
    world_path = os.path.join(project_root, "webots", "worlds", "self_balancing_robot.wbt")
    webots_exe = get_webots_executable()

    telemetry_dir = os.path.join(project_root, "logs", "validation", "pid_balance")
    os.makedirs(telemetry_dir, exist_ok=True)
    timestamp = datetime.now().strftime("%Y-%m-%d_%H-%M-%S_%f")
    telemetry_path = os.path.join(telemetry_dir, f"pid_balance_{timestamp}.csv")

    env = os.environ.copy()
    env["PID_LOG_PATH"] = telemetry_path
    env["WEBOTS_TEST_STEPS"] = "3000"
    # t=15s (adım 1500) anında 1.5 N impuls dürtme kuvveti
    env["TEST_PUSH_COMMANDS"] = "1500:1.5"
    env.pop("TEST_DRIVE_COMMANDS", None)
    env.pop("TEST_INIT_PITCH_DEG", None)
    env.pop("ROBOT_PASSIVE_TEST", None)

    print("=" * 65)
    print("Şartname Ö1.1: Gerilim/PWM 30s Statik Denge ve 1.5 N Yük Testi")
    print("=" * 65)

    res = subprocess.run(
        [
            webots_exe,
            "--port=1280",
            "--batch",
            "--no-rendering",
            "--minimize",
            "--mode=fast",
            "--stdout",
            "--stderr",
            world_path,
        ],
        env=env,
        capture_output=True,
        text=True,
        timeout=75,
        **webots_subprocess_kwargs(),
    )

    print("=== WEBOTS CIKTISI ===")
    print(res.stdout)
    if res.stderr:
        print("=== UYARILAR / HATALAR ===")
        print(res.stderr)

    assert res.returncode == 0, f"Simulasyon sureci hata ile sonlandi! Cikis kodu: {res.returncode}"
    assert "Robot devrildi" not in res.stdout, "Robot simülasyonda devrildi!"
    assert "Ilac kutusu hazneden dustu" not in res.stdout, "Aspirin kutusu hazneden dustu!"

    assert os.path.exists(telemetry_path), "Telemetri dosyasi olusturulamadi!"
    records = []
    with open(telemetry_path, "r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for row in reader:
            records.append({
                "time_s": float(row["time_s"]),
                "step": int(row["step"]),
                "pitch_deg": float(row["pitch_deg"]),
                "pos_m": float(row.get("pos_m", 0.0)),
                "velocity": float(row["vel_meas_mps"]),
                "cmd_left": float(row["cmd_left_volts"]),
            })

    assert len(records) >= 1350, f"Eksik telemetri verisi! Alinan kayit: {len(records)}"
    assert records[-1]["time_s"] >= 29.8, f"Simulasyon suresi yetersiz: {records[-1]['time_s']}s"
    assert records[-1]["step"] >= 2990, f"Simulasyon adimi eksik: {records[-1]['step']}"

    # İlk 14 saniye statik denge ortalama eğimi
    static_records = [r for r in records if r["time_s"] < 14.5]
    avg_static_pitch = sum(abs(r["pitch_deg"]) for r in static_records) / len(static_records)
    print(f"\nIlk 14.5s Ortalama Eğim: {avg_static_pitch:.4f} derece")
    assert avg_static_pitch < 0.35, f"Statik denge acisi yuksek: {avg_static_pitch:.4f} deg"

    tail = [r for r in records if r["time_s"] >= 27.0]
    assert max(abs(r["velocity"]) for r in tail) < 0.03, "Durtme sonrasi hiz sonmedi"
    assert max(abs(r["pitch_deg"]) for r in records) < 15.0, "Asiri govde yatışı"

    # Şartname Ö1.4: +10 ve -10 derece başlangıç eğimlerinden 10 s içinde toparlanma
    for idx, init_deg in enumerate((10.0, -10.0), start=1):
        tilt_path = os.path.join(telemetry_dir, f"pid_tilt_{int(init_deg)}_{timestamp}.csv")
        env_tilt = os.environ.copy()
        env_tilt["PID_LOG_PATH"] = tilt_path
        env_tilt["WEBOTS_TEST_STEPS"] = "1000"
        env_tilt["TEST_INIT_PITCH_DEG"] = f"{init_deg:.1f}"
        env_tilt.pop("TEST_PUSH_COMMANDS", None)
        env_tilt.pop("TEST_DRIVE_COMMANDS", None)
        env_tilt.pop("ROBOT_PASSIVE_TEST", None)
        res_tilt = subprocess.run(
            [
                webots_exe,
                f"--port={1280 + idx}",
                "--batch",
                "--no-rendering",
                "--minimize",
                "--mode=fast",
                "--stdout",
                "--stderr",
                world_path,
            ],
            env=env_tilt,
            capture_output=True,
            text=True,
            timeout=75,
            **webots_subprocess_kwargs(),
        )
        assert res_tilt.returncode == 0, (
            f"{init_deg:+.0f} deg toparlanma testi hata kodu ile sonlandi: {res_tilt.returncode}"
        )
        assert "Robot devrildi" not in res_tilt.stdout, (
            f"Robot {init_deg:+.0f} deg baslangic egiminden devrildi!"
        )
        assert "Ilac kutusu hazneden dustu" not in res_tilt.stdout, (
            f"Ilac kutusu {init_deg:+.0f} deg baslangic egiminde dustu!"
        )
        with open(tilt_path, "r", encoding="utf-8") as f_tilt:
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


def run_passive_instability_pretest() -> None:
    """Şartname Bölüm 4.1: Motorlar enerjisizken +10/-10 deg eğimden 5 s içinde pasif kalamama."""
    project_root = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
    world_path = os.path.join(project_root, "webots", "worlds", "self_balancing_robot.wbt")
    webots_exe = get_webots_executable()
    telemetry_dir = os.path.join(project_root, "logs", "validation", "passive_pretest")
    os.makedirs(telemetry_dir, exist_ok=True)
    timestamp = datetime.now().strftime("%Y-%m-%d_%H-%M-%S_%f")

    for idx, init_deg in enumerate((10.0, -10.0), start=1):
        env = os.environ.copy()
        env["PID_LOG_PATH"] = os.path.join(telemetry_dir, f"passive_{int(init_deg)}_{timestamp}.csv")
        env["WEBOTS_TEST_STEPS"] = "500"
        env["TEST_INIT_PITCH_DEG"] = f"{init_deg:.1f}"
        env["ROBOT_PASSIVE_TEST"] = "1"
        env.pop("TEST_PUSH_COMMANDS", None)
        env.pop("TEST_DRIVE_COMMANDS", None)
        res = subprocess.run(
            [
                webots_exe,
                f"--port={1292 + idx}",
                "--batch",
                "--no-rendering",
                "--minimize",
                "--mode=fast",
                "--stdout",
                "--stderr",
                world_path,
            ],
            env=env,
            capture_output=True,
            text=True,
            timeout=60,
            **webots_subprocess_kwargs(),
        )
        assert "Robot devrildi" in res.stdout or res.returncode != 0, (
            f"Pasif on test ({init_deg:+.0f} deg) basarisiz: Robot enerjisizken 5 s icinde devrilmedi!"
        )


@pytest.mark.simulation
@pytest.mark.skipif(not has_webots(), reason="Webots çalıştırılabilir dosyası bulunamadı")
def test_simulation_passive_instability_pretest() -> None:
    run_passive_instability_pretest()


@pytest.mark.simulation
@pytest.mark.skipif(not has_webots(), reason="Webots çalıştırılabilir dosyası bulunamadı")
def test_simulation_pid_balance() -> None:
    run_pid_test()


if __name__ == "__main__":
    run_pid_test()
