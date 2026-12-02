# PID ve Çoklu Modül Ayarı: 2 Aşamalı Webots Optuna Boru Hattı

Mevcut aktif v2.3 kazançları `self_balancing_robot/config.py` (SSOT) ve `esp32/robot/include/robot_config.h` içinde korunur ve kontrolcüler tarafından okunur:
- **Kaskad PID (`Trial #154` + `max_pitch_target = 0.040`):** `KP_VOLT = 24.7725`, `KD_VOLT = 0.6354`, `KV_VEL = 0.6864`, `KP_POS = 0.3392`, `KP_VEL_DRIVE = 0.8252`, `KI_VEL_TRIM = 0.0757` (`wb_pid = 1.7866`).
- **5-Durumlu LQI (`Trial #145`):** `k_x = 11.4386`, `k_v = 28.3310`, `k_theta = 29.2071`, `k_theta_dot = 0.9776`, `k_i = 3.8641` (`wb_lqi = 1.8822`).
- **Paylaşılan DOB (`Trial #115`, varsayılan kapalı):** `dob_omega = 0.3871`, `dob_q_omega = 2.5796`, `dob_max_slew_rad_s = 0.0075`, `dob_max_angle_rad = 0.0294` (`wb_dob = 2.3420`).
- **Dönüş ve Düz Gidiş Yönelim (`Trial #91`):** `KP_TURN = 1.6694`, `KI_TURN = 11.5009`, `KP_YAW_HOLD = 4.3313`, `TURN_FRICTION_TANH_GAIN = 13.5592`, `TURN_DAMPING_KE_RATIO = 0.3815`, `MAX_TURN_VOLTS = 3.00 V` (`wb_trn = 1.9034`).
- **38 kHz IR Homing (`Trial #19` + etkin `dock_align_tolerance_rad`):** `kp_ir_turn = 7.0622`, `kp_bearing_turn = 4.1886`, `cruise_speed_mps = 0.1029`, `creep_speed_mps = 0.0814`, `max_homing_turn_rate = 1.5643`, `dock_align_tolerance_rad = 0.0539` (`wb_hom = 1.3553`).
- **Sensör Füzyonu (`Trial #97` — düzeltilmiş montaj-ofsetli ortak `PID+LQI`):** `kf_q_angle = 5.4957e-7`, `kf_q_bias = 2.7912e-8`, `kf_r_accel = 0.001508`, `rate_ema_alpha = 0.9837` (`wb_fus = 3.0938`).

> **Not (v2.3 İki Aşamalı Şartname Uyumlu Optuna Boru Hattı):** Sistemdeki tüm ayarlanabilir bloklar için [analysis/optuna_registry.py](../analysis/optuna_registry.py) SSOT kayıt defteri (`STUDY_ORDER = ("fusion", "pid", "lqi", "dob", "turning", "homing")`) ve [analysis/run_optuna_pipeline.py](../analysis/run_optuna_pipeline.py) ana orkestratörü kullanılır. Simülasyon ve Optuna boru hattı tekil ve her zaman gerçekçi donanım modeliyle (`5 ms` IMU gecikmesi, `3 ms` eyleyici gecikmesi, `1.5 derece` dişli boşluğu, `1320 PPR` nicemleme, `0.20 Ohm` pil iç direnci) çalışır. Birleşik senaryo paketi şartname isterleriyle birebir uyumludur (`tilt_pos10`/`tilt_neg10` +/-10 derece 10 s toparlanma, `+/-1.5 N` itme, simetrik `0.8-1.2 m` ileri/geri sürüş ve `3 s` duruş, `~90 derece` dönüş, `30 cm` / `+55 derece` marjlı 3 pozlu IR homing; şartname dışı `4.0 N` testi kaldırılmıştır). `fusion` çalışması `--base-controller both` ile hem `PID` hem `LQI` üzerinde ortak puanlanır ve `est_err_arr` montaj-ofseti düzeltmesiyle (`pitch_deg - (true_pitch_deg + domain_pitch_offset_deg)`) gerçek Kalman kestirim hatasını ölçer; paralel Webots işçileri `--no-rendering`, 30 denemelik temiz parti yenileme (`max_trials_per_worker_batch = 30`) ve `90 s` stall watchdog kullanır:
>
> ```text
> python -B analysis/run_optuna_pipeline.py --dry-run --study all
> python -B analysis/run_optuna_pipeline.py --stage presweep --study all --fast
> python -B analysis/run_optuna_pipeline.py --stage webots --study pid,fusion --workers 2
> python -B analysis/run_all_webots_optuna.py --workers 2
> ```
>
> Tekil hedefler için `analysis/controllers/optimize_controllers.py` doğrudan `--backend python` veya `--backend webots --presweep-json <dosya>` bayraklarıyla çalıştırılabilir. Tüm çıktılar `logs/optuna/` altına yazılır ve `self_balancing_robot/config.py` otomatik değiştirilmez.

## Kullanım

```text
python -m pip install -e ".[test]"
python -B analysis/run_optuna_pipeline.py --stage all --study pid --workers 3
python -B analysis/controllers/optimize_controllers.py --target pid --backend webots --workers 3
```

Webots kurulu olmalıdır; otomatik bulunamazsa `WEBOTS_EXECUTABLE` ile yolunu belirtin.
Tekil çalışmalarda `--out-dir` ve `--port` belirtilebilir (`analysis/controllers/optimize_controllers.py`).

Her aday, `analysis/controllers/pid/simulation_runner.py` ve `analysis/controllers/optimize_controllers.py`
üzerinden gerçek Webots fizik motorunda denge, iki yönlü 1.5 N / 80 ms itme, ileri/geri sürüş-frenleme,
dönüş ve sağlamlık senaryolarında ölçülür. Boyuta ölçekli deneme bütçesi (Webots `30 * d`, Python presweep `60 * d`) ve çok değişkenli
Optuna TPE örneklemesi kullanılır; çalışma süresi Webots hızına bağlıdır.

Kutu/eğim, tam örnekleme ve kayma denetimleri korunur. Puan, ağırlıklı senaryo maliyetlerini
(eğim RMS, hız hatası, duruş sonu hızı, gerilim, gerilim değişimi ve tahmini pil akımı) içerir.
Gerilim terimi enerji ölçümü değildir. Bu karşılaştırma istatistiksel üstünlük garantisi vermez.

Sonuçlar `logs/optuna/` altında (`canonical/` veya tarihli klasörlerde) `trials.json`, `best_params.json`,
`report.json`, `study.db` ve ham doğrulama çıktılarıyla saklanır.
Sürüş ve dönüş regresyonları sırasıyla `logs/pid_tuning/validation/driving/` ve
`logs/pid_tuning/validation/turning/` altında kendi tarihli koşu klasörlerine yazılır.
Aktif kazançlar `self_balancing_robot/config.py` içinde otomatik değiştirilmez.
Adayı uygulamadan önce denge, fiziksel mesafe ve dönüş testleri ayrıca çalıştırılmalıdır.
Arama sırasında çıktı klasörüne `STOP` dosyası koymak mevcut aday tamamlandıktan sonra aramayı durdurur.

## Korunan geçmiş sonuçlar

`analysis/controllers/pid/pid_candidate_params.json` geçmiş deneyin tam hassasiyetli
kazançlarını, `analysis/controllers/pid/pid_optuna_results.json` ise geçmiş hibrit yöntemin sonuç özetini korur.
Bunlar yeni doğrudan Webots aramasının sonucu değildir. Aktif kaynak değerlerinin
yuvarlanmış hali değiştirilmemiştir. Eski ham deney kayıtları silinmemiştir.

## Donanım hazır olduğunda

Motor direnci, boşta hız/ters EMK, PWM ölü bölgesi, sürücü gerilim kaybı ve yük altındaki
akım ölçülecek. Enkoderin gerçek sayım/tur değeri ve düşük hız ölçümü, bataryanın yük
altındaki gerilimi, IMU eksenleri/ofseti, kütle ve ağırlık merkezi doğrulanacak.
Bu ölçümlerden sonra motor modeli güncellenecek ve donanımda canlı telemetriyle yeniden ayar yapılacak.
Mevcut sabit 12 V, sürekli enkoder açısı ve beyaz gürültü varsayımları donanım doğrulaması değildir.
Eşzamanlı sürüş/dönüş, otonom şarj ve gerçek donanım bu aramanın kapsamı dışındadır.
