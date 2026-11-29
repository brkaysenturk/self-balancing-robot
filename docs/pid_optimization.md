# PID ayarı: doğrudan Webots

Mevcut aktif v2.0 kazançları `self_balancing_robot/config.py` (SSOT) içinde korunur ve `PIDController` tarafından okunur:
`KP_VOLT = 66.0000`, `KD_VOLT = 0.7800`, `KV_VEL = 0.7800`,
`KP_POS = 0.4800`, `KP_VEL_DRIVE = 0.4000`, `KI_VEL_TRIM = 0.0320`.
Dönüş ve düz gidiş yönelim kazançları `KP_TURN = 0.2718`, `KI_TURN = 4.6741`, `KP_YAW_HOLD = 4.5478`, `MAX_TURN_VOLTS = 3.00 V` değerlerindedir.

> **Not (v2.0 İki Aşamalı Sistematik Optuna Boru Hattı):** Sistemdeki tüm ayarlanabilir bloklar (`pid`, `lqi`, `dob`, `fusion`, `turning`, `homing`, `lqi_dob`, `pid_dob`) için [analysis/optuna_registry.py](../analysis/optuna_registry.py) SSOT kayıt defteri ve [analysis/run_optuna_pipeline.py](../analysis/run_optuna_pipeline.py) ana orkestratörü kullanılır. Simülasyon ve Optuna boru hattı tekil ve her zaman gerçekçi donanım modeliyle (`5 ms` IMU gecikmesi, `3 ms` eyleyici gecikmesi, `1.5 derece` dişli boşluğu, `1320 PPR` nicemleme, `0.20 Ohm` pil iç direnci) çalışır; Webots `PID` araması ek olarak `4.0 N` darbe sönümleme (`push_4n`) ve `0.8-1.2 m` sürüş mesafesi (`driving_pid`) kabul koşullarını da zorunlu tutar. Aşama 1 (`--stage presweep`), `analysis/controllers/python_plant_sim.py` ile hızlı Python Optuna ön-taraması yapıp `logs/optuna/canonical/` altına `schema_version: "2.0"` `<study>_python_presweep.json` yazar. Aşama 2 (`--stage webots`), bu dosyayı otomatik bularak mevcut SSOT tabanını (Trial #0) ve en iyi top-K adayı (Trial #1..K) paralel Webots Optuna aramasına (portlar `1420..1455`) tohumlar:
>
> ```text
> python -B analysis/run_optuna_pipeline.py --dry-run --study all
> python -B analysis/run_optuna_pipeline.py --stage presweep --study all --fast
> python -B analysis/run_optuna_pipeline.py --stage webots --study pid,fusion --workers 3
> python -B analysis/run_all_webots_optuna.py --workers 3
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
dönüş ve sağlamlık senaryolarında ölçülür. Boyuta ölçekli deneme bütçesi (`20 * d`) ve çok değişkenli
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
