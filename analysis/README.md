# Analiz, Optimizasyon ve Doğrulama Araçları (`analysis/`)

Bu klasör; iki tekerlekli denge robotunun Webots R2025a fizik motoru üzerindeki kaskad PID optimizasyon araçlarını, izole simülasyon puanlayıcısını ve 300 DPI akademik doğrulama grafik motorunu içerir.

## Dizin İçeriği

- **`comparison/plot_tuned_system.py`:** Webots R2025a üzerinde tüm doğrulama ve gürbüzlük senaryolarını koşturarak `figures/python/` altında sekiz adet 300 DPI doğrulama grafiği üretir:
  - `python_fig1_static_balance_and_push_recovery.png` (Modül A & E: 30s denge ve +/-1.5 N dürtme yanıtı)
  - `python_fig2_driving_and_position_hold.png` (Modül B & E: 0.8–1.2 m sürüş, 3s duruş ve geri sürüş)
  - `python_fig3_differential_turning_and_slip.png` (Modül B: Diferansiyel PI dönüş ve kayma analizi)
  - `python_fig4_sensor_fusion_and_motor_characteristics.png` (2-durumlu `[pitch, gyro_bias]` Kalman filtresi ve JGB37 motor karakteristiği)
  - `python_fig5_ir_homing_docking_response.png` (Modül C & E: Salt sensör tabanlı 38 kHz TSOP2238 + TCRT5000 IR yanaşma yanıtı)
  - `python_fig6_ir_homing_2d_scurve_map.png` (Modül C & E: Kuş bakışı 2D S-eğrisi yörünge ve Dual-Beam optik koridor haritası)
  - `python_fig7_power_budget_and_current_safety.png` (Model tabanlı güç bütçesi, TB6612FNG / 3A cam sigorta emniyeti ve 3S 2000 mAh pil ömrü)
  - `python_fig8_robustness_domain_randomization.png` (Düşük pil 10.5V, +10% kütle ve +1° IMU ofseti altında gürbüzlük analizi)
- **`comparison/plot_advanced_analysis.py`:** Sim-to-Real donanım sadakati, frekans alanı kararlılık marjları ve bütünleşik Modül E görev figürlerini üretir:
  - `python_fig9_hardware_fidelity_sim_to_real.png` (İdeal 0 ms vs. donanım-sadakatli plant altında kontrolcü kıyası)
  - `python_fig10_frequency_stability_margins.png` (100 Hz z-düzlemi kutupları ve donanım gecikmesi altında Bode faz/kazanç marjları)
  - `python_fig11_integrated_mission_module_e.png` (Modül A -> B -> C -> D -> E kesintisiz bütünleşik görev zaman çizelgesi)
- **`comparison/plot_before_after.py`:** Önceki temel Webots CSV izlerini (`--before-dir` veya `BEFORE_TRACES_DIR`) iyileştirilmiş sistemin Webots çıktılarıyla kıyaslayarak `figures/python/before_after_comparison.png` grafiğini üretir.
- **`comparison/plot_pid_vs_lqi.py`:** Kaskad PID ile 5 durumlu ayrık zamanlı LQI kontrolcüsünü aynı Webots senaryolarında kıyaslayarak `figures/python/pid_vs_lqi_comparison.png` grafiğini üretir.
- **`comparison/plot_webots_optuna_before_after.py`:** 6-modüllü kanonik Webots Optuna boru hattından (`logs/optuna/canonical/`) `webots_optuna_before_after_all6.png` ve `webots_optuna_convergence_all6.png` panolarını üretir.
- **`comparison/plot_dob_and_backlash_audit.py`:** `+2.0 mm` CoM kayması / `+1.5°` IMU ofseti altında DOB aktif/pasif karşılaştırması (`python_fig12_dob_offset_rejection.png`) ile `0..8.25°` dişli boşluğu taramasını (`python_fig13_bench_backlash_sweep.png`) üretir.
- **`comparison/plot_hardware_overlay.py`:** `logs/hardware/*.csv` altına eklenecek gerçek ESP32 loglarını Webots ikiziyle üst üste çizer (log yoksa güvenle çıkar).
- **`controllers/lqi/design_lqi.py`:** Robot kütlesi, ağırlık merkezi, eylemsizlik momenti ve JGB37 motor sabitlerinden DARE çözücüsüyle 5 durumlu LQI kazançlarını (`lqi_gains.json`) hesaplar.
- **`optuna_registry.py`:** Alttan yukarı 2 aşamalı Optuna çalışmalarının (`STUDY_ORDER = ("fusion", "pid", "lqi", "dob", "turning", "homing")`) SSOT kayıt defteri, kanonik yol yöneticisi (`logs/optuna/canonical/`) ve `schema_version: "2.0"` `*_python_presweep.json` / `*_webots_optuna_results.json` aktarım yardımcıları (`fusion` varsayılan olarak `--base-controller both` yani ortak `PID+LQI` ile çalışır).
- **`run_optuna_pipeline.py`:** Ana 2 aşamalı Optuna orkestratörü (`--stage {presweep,webots,all}`, `--study`, `--presweep-trials`, `--webots-trials`, `--workers`, `--fresh`, `--dry-run`, `--local-refine`). Aşama 1 ve Aşama 2 ayrı zamanlarda çalıştırılsa bile kanonik yoldan birbirini otomatik bulur; `--no-rendering` + 30 denemelik temiz Webots parti yenileme ve `90 s` stall watchdog ile kararlı çalışır.
- **`run_all_webots_optuna.py`:** Tüm çalışmaları kanonik ayarlarla çalıştıran kısa Webots Optuna sarmalayıcısı (`run_optuna_pipeline.py --stage webots --study all`).
- **`controllers/optimize_controllers.py` ve `controllers/optuna_suite/`:** Modüler Optuna TPE optimizasyon paketi (`scenarios.py`, `runtime_builders.py`, `scoring.py`, `webots_evaluator.py`, `runner.py`) ve `optimize_controllers.py` CLI giriş noktası. `--target {pid, lqi, dob, lqi_dob, pid_dob, fusion, turning, homing}` kipleriyle ve `--base-controller {pid, lqi, both}` seçeneğiyle Kaskad PID, Auto-LQI, paylaşılan `DOB`, ortak `PID+LQI` Kalman füzyonu (`fusion`), diferansiyel PI dönüş (`turning`), 38 kHz IR yanaşma (`homing`) ve birleşik yapıları optimize eder. Onaylı kaynak kazançlarını otomatik olarak değiştirmez.
- **`controllers/python_plant_sim.py`:** Aşama 1 hızlı Python Optuna ön-taraması için aynı üretim kontrolcülerini, `DCMotorModel`, `HardwarePlantModel`, `SensorFusion`, `IRHomingController` ve `score_run_bundle` maliyet fonksiyonunu kullanan doğrusal-olmayan RK4 dinamik simülatör (`FastPythonPlantEvaluator`).
- **`controllers/pid/simulation_runner.py`:** İzole geçici proje kopyası oluşturarak Webots'u koşturan, tam örnekleme/kutu/eğim/kayma denetimlerini yapan ve maliyet puanı hesaplayan modül.
- **`controllers/pid/pid_candidate_params.json`:** v2.3 öncesi tarihsel 830 g / M4 şasi aday PID kayıt dosyası (aktif v2.3 SSOT kazançları `self_balancing_robot/config.py` Trial `#154` içindedir).
- **`controllers/pid/pid_optuna_results.json`:** Arşivlenmiş v1.0 çok tohumlu deney karşılaştırma kaydı (aktif v2.3 kazançları `self_balancing_robot/config.py` ve `logs/optuna/canonical/` altındadır).
- **`matlab/` ve `figures/matlab/`:** Tek kaynak (`ssot_params.json` <- `config.py` + `design_lqi.py`) MATLAB R2025b & Simulink/Stateflow/MPC/Simscape doğrulama paketi ([analysis/matlab/README.md](matlab/README.md)). `run_all_matlab_analysis.m` ile 9 adet 300 DPI akademik figür (`matlab_fig1..9_*.png`), `robot_mil_stateflow.slx`, `robot_simscape_multibody.slx` ve `matlab_verification_summary.json` üretir.

## Kullanım

```bash
# Tüm 300 DPI doğrulama grafiklerini Webots üzerinden yeniden üret
python -B analysis/comparison/plot_tuned_system.py

# Öncesi / sonrası karşılaştırma grafiğini üret
python -B analysis/comparison/plot_before_after.py --before-dir <before_traces_dizini>

# Kaskad PID vs. 5-Durumlu LQI tasarımı ve karşılaştırma grafiğini üret
python -B analysis/controllers/lqi/design_lqi.py
python -B analysis/comparison/plot_pid_vs_lqi.py

# Birleşik Optuna optimizasyon paketi (PID, Auto-LQI DARE, DOB, Fusion, Turning, Homing)
python -B analysis/controllers/optimize_controllers.py --target lqi --backend python --trials 120
python -B analysis/controllers/optimize_controllers.py --target lqi --backend webots --seed-from logs/optuna/lqi_stage1 --trials 60
python -B analysis/controllers/optimize_controllers.py --target lqi_dob --trials 25 --seeds 42 73
python -B analysis/controllers/optimize_controllers.py --target pid --include-trim --trials 25
python -B analysis/controllers/optimize_controllers.py --target pid_dob --trials 25
python -B analysis/controllers/optimize_controllers.py --target dob --base-controller lqi --trials 20 --fast

# Analiz & Optuna Panolarını Güncelle (v2.3 Kanonik)
python -B analysis/comparison/plot_webots_optuna_before_after.py --canonical-all6
python -B analysis/comparison/plot_advanced_analysis.py
python -B analysis/generate_diagrams.py

# Ana sistematik 2 aşamalı Optuna boru hattı (kanonik yollar: logs/optuna/canonical/, portlar 1420..1455)
python -B analysis/run_optuna_pipeline.py --dry-run --study all
python -B analysis/run_optuna_pipeline.py --stage presweep --study all --fast
python -B analysis/run_optuna_pipeline.py --stage webots --study pid,fusion --workers 2
python -B analysis/run_optuna_pipeline.py --stage all --study all --workers 2

# SSOT MATLAB R2025b & Simulink/Stateflow/MPC/Simscape doğrulama paketi (matlab_fig1..9)
python -B analysis/matlab/export_ssot_params.py
& 'C:\Program Files\MATLAB\R2025b\bin\matlab.exe' -batch "addpath('analysis/matlab'); run_all_matlab_analysis"
```

Ayrıntılı yöntem ve model varsayımları için [docs/pid_optimization.md](../docs/pid_optimization.md) ve [docs/voltage_model.md](../docs/voltage_model.md) belgelerine bakın.
