# Denge Robotu — MATLAB R2025b ve Simulink/Stateflow/MPC/Simscape Doğrulama Paketi (`analysis/matlab/`)

Bu dizin, iki tekerlekli denge robotunun tek kaynak (SSOT) mimarisiyle (`self_balancing_robot/config.py` + `analysis/controllers/lqi/design_lqi.py` -> `ssot_params.json`) çalışan akademik seviyedeki MATLAB R2025b kontrol teorisi, gürbüzlük, Simulink/Stateflow MIL, kısıtlı MPC, Simscape Multibody ve Kalman/DOB analiz paketini içerir.

> **Tekrar Üretilebilirlik (PowerShell):**
> ```powershell
> python -B analysis/matlab/export_ssot_params.py
> & 'C:\Program Files\MATLAB\R2025b\bin\matlab.exe' -batch "addpath('analysis/matlab'); run_all_matlab_analysis"
> ```
> Tüm MATLAB betikleri parametrelerini yalnızca `analysis/matlab/ssot_params.json` üzerinden okur ve Python durum-uzayı matrisleriyle (`A_c`, `B_c`, `A_d`, `B_d`) `2.842e-14` (`< 1e-9`) eşleşme denetimi yapar.

---

## 1. Dizin İçeriği ve Dosya Rolleri

| Dosya | Görev / İşlev | Ürettiği Çıktı |
|---|---|---|
| `export_ssot_params.py` | `CONFIG` (`mechanics`, `control`, `motor`, `fusion`, `homing`) ve `PlantParameters` matrislerini SSOT JSON olarak dışa aktarır | `ssot_params.json` |
| `load_ssot_params.m` | `ssot_params.json` dosyasını okur, `odometry_vel_alpha = 0.10` dış hız filtresi dahil ayrık durum-uzayı matrislerini kurar ve Python eşleşmesini doğrular | Ortak MATLAB SSOT yapısı |
| `control_stability_analysis.m` | 100 Hz `z`-düzlemi kutup yerleşimi, `8 ms` gerçek donanım gecikmeli (`5 ms` IMU + `3 ms` eyleyici) Bode/Nyquist/Disk Margin ve doğrusal olmayan +10 derece / 1.5 N itme / 1.0 m sürüş yanıtları | `matlab_fig1..3_*.png` |
| `robust_nonlinear_stability_analysis.m` | Ayrık `S(z)`/`T(z)` duyarlılık zirveleri, `Robust Control Toolbox` 27 köşeli (`m_body +/- 15%`, `L_com +/- 12%`, `R_total +/- 15%`) Disk Margin + `robstab` `mu`-marjı, `1.5 derece` dişli boşluğu Describing Function (`-1/N(A)`) ve `+/- 36 derece` RoA | `matlab_fig4..5_*.png` |
| `build_robot_mil_stateflow.m` & `run_robot_mil_verification.m` | `Robot_Mission_Safety_FSM` Stateflow güvenlik durum makinesini ve 100 Hz kapalı çevrim Simulink modelini kurup 4 otomatik MIL güvenlik testini koşturur | `robot_mil_stateflow.slx`, `matlab_fig6_*.png` |
| `mpc_vs_controllers_benchmark.m` | `MPC Toolbox` kısıtlı doğrusal MPC (`Hp=25`, `Hc=5`, `+/- 12 V`, `+/- 36 derece`) ile Kaskad PID (`T#118`), 5-Durumlu LQI (`T#120`) ve LQI+DOB (`T#63`) kıyaslaması | `matlab_fig7_*.png` |
| `simscape_robot_dynamics.m` | SSOT kütle/atalet geometrisiyle programatik Simscape Multibody modeli kurup Euler-Lagrange çapraz kontrolü ve JGB37-520 / 3A sigorta emniyet katsayılarını hesaplar | `robot_simscape_multibody.slx`, `matlab_fig8_*.png` |
| `kalman_dob_fusion_analysis.m` | `idare()` Riccati analiziyle SSOT `Trial #71` vs. `v2.1` Kalman gürültü-gecikme Pareto'su, gyro bias yakınsaması ve `DOB Trial #63` Q-filtre zayıflatması | `matlab_fig9_*.png` |
| `system_id_robot.m` | ESP32 donanım veya Webots telemetri CSV loglarından birleşik 2-DOF gri-kutu sistem tanılama, ölü bölge/gecikme/boşluk kestirimi ve FOPDT/SOPDT motor modeli doğrulaması | `identified_model.mat`, `matlab_fig10_system_id_result.png` |
| `run_all_matlab_analysis.m` | Çevrimdışı 6 doğrulama modülünü sırayla çalıştırır, 9 adet 300 DPI PNG figürünü doğrular ve sayısal özeti kaydeder (`system_id_robot.m` isteğe bağlı loglarla ayrıca çalıştırılır) | `matlab_verification_summary.json` |

---

## 2. Doğrulanmış Sayısal Sonuçlar (`matlab_verification_summary.json`)

> **Not (v2.3 Arşiv Anlık Görüntüsü):** `ssot_params.json` güncel v2.3 `config.py` (`Trial #154 / #145 / #115 / #97`) ile senkronizedir; aşağıdaki sayısal ölçütler ve `matlab_fig1..9` / `matlab_verification_summary.json` çıktıları ise son tam MATLAB R2025b koşusunun anlık görüntüsünü yansıtır (`run_all_matlab_analysis.m` yeniden çalıştırıldığında v2.3 için güncellenir).

- **Python <-> MATLAB SSOT Matris Eşleşmesi:** Azami fark `2.842e-14` (`< 1e-9` eşiği).
- **Açık Çevrim & Kapalı Çevrim Kararlılık (`control_stability_analysis.m`):**
  - Açık çevrim kararsız kutup: `s = +8.8678 rad/s`.
  - **Kaskad PID (`Trial #118`, `8 ms` gecikme + `v_filt`):** `max|z| = 0.99363`, `HF GM = 6.14 dB (@ 122.08 rad/s)`, `LF GM = -14.87 dB`, `PM = 54.41 derece (@ 55.29 rad/s)`, `Disk PM = 32.95 derece`, `Disk GM = 5.29 dB`; `1.5 N` itme tepe açısı `2.52 derece`, 5 s sürüş mesafesi `1.188 m`.
  - **5-Durumlu LQI (`Trial #120`, `8 ms` gecikme + `v_filt`):** `max|z| = 0.99780`, `HF GM = 2.80 dB (@ 127.22 rad/s)`, `LF GM = -9.26 dB`, `PM = 31.40 derece (@ 91.28 rad/s)`, `Disk PM = 16.06 derece`, `Disk GM = 2.47 dB`; `1.5 N` itme tepe açısı `2.63 derece`, 5 s sürüş mesafesi `1.134 m`.
- **27-Köşeli Gürbüzlük & Doğrusal Olmayan Analiz (`robust_nonlinear_stability_analysis.m`):**
  - Duyarlılık zirveleri: `PID Ms = 2.150 (Mt = 1.454)`, `LQI Ms = 3.994 (Mt = 3.126)`.
  - `m_body (+/- 15%)`, `L_com (+/- 12%)`, `R_total (+/- 15%)` 27 köşe taramasında **0/27 kararsız köşe** (`PID max|z| = 0.99381`, en kötü `Disk PM = 26.24 derece`; `LQI max|z| = 0.99781`, en kötü `Disk PM = 8.23 derece`).
  - Fiziksel `ureal` (`11x11` afin ZOH LFT) `robstab` `mu`-kararlılık alt sınırı: `PID = 2.874`, `LQI = 1.415`.
  - `+/- 36 derece` faz düzlemi Çekim Bölgesi (RoA): Hem PID hem LQI için `%98.3`.
- **Simulink + Stateflow MIL (`run_robot_mil_verification.m`):**
  - **4/4 güvenlik ve görev MIL doğrulaması geçti:** (1) Modül A->B->C->D tam sekans + şarj LED'i, (2) `|pitch| > 36.0 derece` kalıcı `ESTOP_FALL` mandalı (`motor_en = 0`), (3) tek adımlık I2C parazit bağışıklığı ve 3 ardışık hatada `I2C_FAULT`, (4) ayrılışta `0.000 s` (`< 2.0 s`) içinde şarj LED'i sönmesi.
  - Simulink `+10 derece` toparlanma (`8 ms` gecikmeli sürekli zaman tesisi): `PID Pitch RMS = 2.431 derece`, `LQI Pitch RMS = 3.050 derece`.
- **Kısıtlı MPC Kıyaslaması (`mpc_vs_controllers_benchmark.m`):**
  - Donanım-sadakatli (`1.5 derece` backlash dahil) tesiste `+10 derece` RMS / `1.5 N` tepe / gerilim değişim hızı / ana bilgisayar x86-64 işlem süresi:
    - **Cascade PID (`T#118`):** `0.866 derece` / `2.405 derece` / `2.23 V/s` / `0.002 ms/adım`
    - **5-Durumlu LQI (`T#120`):** `0.908 derece` / `2.639 derece` / `2.77 V/s` / `0.004 ms/adım`
    - **LQI + DOB (`T#63`):** `0.897 derece` / `2.939 derece` / `2.76 V/s` / `0.004 ms/adım`
    - **Constrained MPC:** `1.067 derece` / `4.393 derece` / `1.82 V/s` / `0.339 ms/adım` (`10 ms` bütçesinin altında ancak LQI/PID'e göre x86-64 üzerinde ~85-170x daha maliyetli).
- **Simscape Multibody Çapraz Doğrulaması (`simscape_robot_dynamics.m`):**
  - Simscape Multibody vs. Euler-Lagrange azami farkı: `max|dQ_x| = 0.1106 N`, `max|dQ_theta| = 0.0054 N*m`.
  - Motor başına tepe tork: `0.0777 N*m` (`12 V` durma torku `0.739 N*m` ile `9.5x`, `3 A` sigorta sınırı ile `5.6x` emniyet katsayısı).
- **Kalman DARE & DOB (`kalman_dob_fusion_analysis.m`):**
  - `Trial #71` DARE kararlı durum açı standart sapması `0.3259 derece` (`v2.1`: `0.3523 derece`), bias RMSE `0.1352 deg/s`; `Trial #63` DOB Q-filtre kesim frekansı `0.41 Hz` (`2.5796 rad/s`, gerçek kaskat `Q_mom * Q_dob` ile birlikte çizilir).

---

## 3. Sistem Tanılama (`system_id_robot.m`)

`system_id_robot.m` betiği, çevrimdışı SSOT paketinden bağımsız olarak gerçek donanım (`logs/hardware/**/*.csv`, `logs/telemetry/hardware/**/*.csv`) veya Webots dijital ikiz (`logs/pid_tuning/validation/driving/**/telemetry.csv`, `logs/validation/**/telemetry.csv`, `logs/telemetry/**/*.csv`) telemetri kayıtlarından birleşik iki tekerlekli ters sarkaç sistem tanılaması yapar.

- **Desteklenen Formatlar & İşaret Kuralı:**
  - **Webots `TelemetryLogger` CSV:** `time_s`, `pitch_deg`, `pitch_rate_dps`, `vel_meas_mps`, `cmd_left_volts`, `cmd_right_volts` sütunlarını kanonik ileri duruma (`theta_fwd = -deg2rad(pitch_deg)`, `u_total_fwd = -0.5 * (cmd_left_volts + cmd_right_volts)`) dönüştürür.
  - **ESP32 Serial Plotter (`[T]` modu) CSV / `Key:Value` Logu:** `Pitch_Deg`, `Vel_mps`, `PWM_L`, `PWM_R` alanlarını okuyup doğrudan ESP32 işaret kuralıyla (`theta_fwd = +deg2rad(Pitch_Deg)`, `u_total_fwd = +0.5 * (PWM_L + PWM_R) * (V_battery / max_pwm)`) işler.
- **Gri-Kutu Fiziksel Tanılama & Doğrusal Olmayan Teşhisler:**
  - `fminsearch` ve kayan ufuk (rolling-horizon) öngörüsü ile `[L_com, I_body, kt_scale, b_visc, tau_lag_s]` parametrelerini kestirir ve SSOT açık çevrim kararsız kutbuyla karşılaştırır.
  - Yön değişimlerinden taşıyıcı gecikme (`delay_ms`) ve dişli boşluğu (`backlash_deg`), sıfır hız kalkışlarından kırılma ölü bölgesi (`deadband_v`) kestirir; yeterli uyarım yoksa `docs/hardware_measurements.md` masaüstü referanslarına geri düşer ve veri kaynağını (`ESP32 Hardware Telemetry` vs. `Webots Digital Twin Telemetry`) + gözlenebilirlik uyarısını açıkça raporlar.
  - `Control System Toolbox` ile tekerlek hızı FOPDT/SOPDT ve birleşik `G_u_to_v`, `G_u_to_theta` modellerini kurar; `System Identification Toolbox` yüklüyse `iddata` + `n4sid` çapraz kontrolü yapar.
- **Çalıştırma (İsteğe Bağlı / Donanım veya Simülasyon Loguyla):**
  ```powershell
  & 'C:\Program Files\MATLAB\R2025b\bin\matlab.exe' -batch "addpath('analysis/matlab'); system_id_robot"
  # veya belirli bir ESP32 donanım loguyla:
  & 'C:\Program Files\MATLAB\R2025b\bin\matlab.exe' -batch "addpath('analysis/matlab'); system_id_robot('logs/hardware/esp32_run.csv')"
  ```
- **Çıktılar:** `analysis/figures/matlab/matlab_fig10_system_id_result.png` ve `analysis/matlab/identified_model.mat`. (`run_all_matlab_analysis.m` içine dahil edilmemiştir.)
