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
- **`comparison/plot_webots_optuna_before_after.py`:** Paralel Webots Optuna taramalarından (`webots_optuna_before_after_comparison.png`, `webots_optuna_convergence_all3.png`) ve 6-modüllü v2.0 boru hattından (`webots_optuna_before_after_all6.png`, `webots_optuna_convergence_all6.png`) Öncesi/Sonrası ile TPE yakınsama panolarını üretir.
- **`controllers/lqi/design_lqi.py`:** Robot kütlesi, ağırlık merkezi, eylemsizlik momenti ve JGB37 motor sabitlerinden DARE çözücüsüyle 5 durumlu LQI kazançlarını (`lqi_gains.json`) hesaplar.
- **`optuna_registry.py`:** Tüm 2 aşamalı Optuna çalışmalarının (`pid`, `lqi`, `dob`, `fusion`, `turning`, `homing`, `lqi_dob`, `pid_dob`) SSOT kayıt defteri, kanonik yol yöneticisi (`logs/optuna/canonical/`) ve `schema_version: "2.0"` `*_python_presweep.json` / `*_webots_optuna_results.json` aktarım yardımcıları.
- **`run_optuna_pipeline.py`:** Ana 2 aşamalı Optuna orkestratörü (`--stage {presweep,webots,all}`, `--study`, `--presweep-trials`, `--webots-trials`, `--workers`, `--fresh`, `--dry-run`, `--local-refine`). Aşama 1 ve Aşama 2 ayrı zamanlarda çalıştırılsa bile kanonik yoldan birbirini otomatik bulur; özetleri `pipeline_summary.json` ve `pipeline_summary.md` olarak kaydeder.
- **`run_all_webots_optuna.py`:** Tüm çalışmaları kanonik ayarlarla çalıştıran kısa Webots Optuna sarmalayıcısı (`run_optuna_pipeline.py --stage webots --study all`).
- **`controllers/optimize_controllers.py` ve `controllers/optuna_suite/`:** Modüler Optuna TPE optimizasyon paketi (`scenarios.py`, `runtime_builders.py`, `scoring.py`, `webots_evaluator.py`, `runner.py`) ve `optimize_controllers.py` CLI giriş noktası. `--target {pid, lqi, dob, lqi_dob, pid_dob, fusion, turning, homing}` kipleriyle Kaskad PID, Auto-LQI (`DARE` `Q/R` ağırlık araması), paylaşılan açısal-momentum `DOB`, 2-durumlu Kalman sensör füzyonu (`fusion`), diferansiyel PI dönüş (`turning`), 38 kHz IR yanaşma (`homing`) ve birleşik yapıları hem `--backend python` (hızlı Aşama 1 ön-tarama) hem de `--backend webots` (gerçek fizik motoru Aşama 2) üzerinde optimize eder; `--presweep-json` / `--seed-from` ve `--local-refine` ile Aşama 1 sonuçlarını Aşama 2'ye aktarır. Onaylı kaynak kazançlarını otomatik olarak değiştirmez.
- **`controllers/python_plant_sim.py`:** Aşama 1 hızlı Python Optuna ön-taraması için aynı üretim kontrolcülerini, `DCMotorModel`, `HardwarePlantModel`, `SensorFusion`, `IRHomingController` ve `score_run_bundle` maliyet fonksiyonunu kullanan doğrusal-olmayan RK4 dinamik simülatör (`FastPythonPlantEvaluator`).
- **`controllers/pid/simulation_runner.py`:** İzole geçici proje kopyası oluşturarak Webots'u koşturan, tam örnekleme/kutu/eğim/kayma denetimlerini yapan ve maliyet puanı hesaplayan modül.
- **`controllers/pid/pid_candidate_params.json`:** Aktif 830 g / M4 şasi için tam hassasiyetli referans PID kazançları.
- **`controllers/pid/pid_optuna_results.json`:** Aktif referans kazançları (`active_830g_m4_params`) ve önceki 760 g çok tohumlu deney karşılaştırma özetini koruyan kayıt dosyası.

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

# Ana sistematik 2 aşamalı Optuna boru hattı (kanonik yollar: logs/optuna/canonical/, portlar 1420..1455)
python -B analysis/run_optuna_pipeline.py --dry-run --study all
python -B analysis/run_optuna_pipeline.py --stage presweep --study all --fast
python -B analysis/run_optuna_pipeline.py --stage webots --study pid,fusion --workers 3
python -B analysis/run_optuna_pipeline.py --stage all --study all --workers 3
python -B analysis/run_all_webots_optuna.py --workers 3
```

Ayrıntılı yöntem ve model varsayımları için [docs/pid_optimization.md](../docs/pid_optimization.md) ve [docs/voltage_model.md](../docs/voltage_model.md) belgelerine bakın.
