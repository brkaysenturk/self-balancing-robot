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
- **`comparison/plot_before_after.py`:** Önceki temel Webots CSV izlerini (`--before-dir` veya `BEFORE_TRACES_DIR`) iyileştirilmiş sistemin Webots çıktılarıyla kıyaslayarak `figures/python/before_after_comparison.png` grafiğini üretir.
- **`controllers/pid/optimize_pid_controller.py`:** Altı kaskad PID kazancını (`KP_VOLT`, `KD_VOLT`, `KV_VEL`, `KP_POS`, `KI_POS`, `KP_VEL_DRIVE`) doğrudan Webots fizik koşularıyla arayan çok tohumlu Optuna TPE betiği.
- **`controllers/pid/simulation_runner.py`:** İzole geçici proje kopyası oluşturarak Webots'u koşturan, tam örnekleme/kutu/eğim/kayma denetimlerini yapan ve maliyet puanı hesaplayan modül.
- **`controllers/pid/pid_candidate_params.json`:** Aktif 830 g / M4 şasi için tam hassasiyetli referans PID kazançları.
- **`controllers/pid/pid_optuna_results.json`:** Aktif referans kazançları (`active_830g_m4_params`) ve önceki 760 g çok tohumlu deney karşılaştırma özetini koruyan kayıt dosyası.

## Kullanım

```bash
# Tüm 300 DPI doğrulama grafiklerini Webots üzerinden yeniden üret
python -B analysis/comparison/plot_tuned_system.py

# Öncesi / sonrası karşılaştırma grafiğini üret
python -B analysis/comparison/plot_before_after.py --before-dir <before_traces_dizini>

# Doğrudan Webots Optuna kazanç araması (varsayılan: 100 aday)
python -B analysis/controllers/pid/optimize_pid_controller.py --trials 100
```

Ayrıntılı yöntem ve model varsayımları için [docs/pid_optimization.md](../docs/pid_optimization.md) ve [docs/voltage_model.md](../docs/voltage_model.md) belgelerine bakın.
