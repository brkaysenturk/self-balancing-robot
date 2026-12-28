# İki Tekerlekli Ev İçi Hasta Destek ve İlaç Taşıma Denge Robotu

## Yıldız Teknik Üniversitesi — Elektrik-Elektronik Fakültesi

Çok Disiplinli Tasarım Projesi (ÇDTP)

[![Release: v3.0](https://img.shields.io/badge/Release-v3.0%20Production-16a34a.svg)](https://github.com/brkaysenturk/self-balancing-robot/releases/tag/v3.0)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)
[![Python 3.10-3.14](https://img.shields.io/badge/Python-3.10--3.14-blue.svg)](https://www.python.org/)
[![CI](https://github.com/brkaysenturk/self-balancing-robot/actions/workflows/ci.yml/badge.svg)](https://github.com/brkaysenturk/self-balancing-robot/actions/workflows/ci.yml)
[![Tests](https://img.shields.io/badge/Tests-119%20passed-brightgreen.svg)](tests/)
[![Hardware](https://img.shields.io/badge/Hardware-ESP32%20DevKit%20V1-002B49.svg)](https://www.espressif.com/)
[![Simulation](https://img.shields.io/badge/Simulation-Webots%20R2025a-red.svg)](https://cyberbotics.com/)
[![MATLAB](https://img.shields.io/badge/MATLAB%20%26%20Simulink-R2025b-0076A8.svg)](analysis/matlab/)
[![Sensors](https://img.shields.io/badge/Sensors-MPU6050%206--DoF-00AEEF.svg)](https://invensense.tdk.com/)
[![Control](https://img.shields.io/badge/Control-PID%20%2B%205--State%20LQI-orange.svg)](self_balancing_robot/)
[![Comms](https://img.shields.io/badge/Comms-ESP--NOW%202.4GHz-brightgreen.svg)](https://www.espressif.com/en/solutions/low-power-solutions/esp-now)

Bu proje; Yıldız Teknik Üniversitesi Elektrik-Elektronik Fakültesi Çok Disiplinli Tasarım Projesi (ÇDTP) kapsamında geliştirilen, **ters sarkaç (Inverted Pendulum) prensibiyle iki tekerleği üzerinde aktif dengelenen, giyilebilir eldiven arayüzüyle yönlendirilen ve ev içinde standart bir ilaç kutusunu otonom olarak taşıyıp şarj istasyonuna yanaşan mobil sağlık asistanı robotudur**.

> **English Overview:** Autonomous Two-Wheeled Self-Balancing Indoor Patient Support and Medicine Carrier Robot developed as a senior multidisciplinary design project at Yildiz Technical University. Production release `v3.0` runs on the weighed `1100 g / 2.5 cm` hardware-fidelity plant (`5 ms` IMU lag, `3 ms` actuator lag, `1.5 deg` backlash, `1320 PPR` encoder quantization, `0.20 Ohm` 3S battery sag) with active inverted pendulum stabilization selectable live between cascade dual-loop PID (`Trial #164`: `KP_VOLT = 25.4201`, `KD_VOLT = 0.9766`) and discrete-time 5-state LQI (`Trial #111`), an optional shared angular-momentum Disturbance Observer (`Trial #115`, disabled by default), capped-innovation 2-state `[pitch, gyro_bias]` Kalman sensor fusion (`Trial #97`), differential yaw hold/turning (`Trial #38`), Wi-Fi SoftAP/STA HTTP WebPanel (`:80`) + WebSocket bridge (`:81`) + NVS tuning + 50 Hz RAM CSV logging, ESP-NOW gesture teleoperation (`esp32/glove/`), pulse-pair (`2x600 us @ 1.2 / 2.4 ms`) 38 kHz dual-beam IR station (`esp32/station/`) and `TCRT5000` (2.5 cm) homing with magnetic dock motor cutoff, and Webots R2025a / C++ parity verification across `119` tests (`113` non-simulation + `6` Webots).

---

## Proje ve Şartname Geliştirme Durumu

| Şartname Modülü | Kapsam | Durum | Doğrulama Ortamı |
| :--- | :--- | :--- | :--- |
| **Modül A (Statik Denge)** | Pasif kararsızlık ön-testi, dış desteksiz 30 saniye dik denge, `+10/-10 derece` toparlanma (10 s) ve 1.5 N darbe sönümleme | **DOĞRULANDI** | Webots R2025a (`tests/webots/test_simulation_pid.py`) |
| **Modül B (Sürüş & Duruş)** | 0.8 m – 1.2 m mesafe katetme, 3 sn hareketsiz duruş ve geri sürüş | **DOĞRULANDI** | Webots R2025a (`tests/webots/test_simulation_pid_driving.py`) |
| **Modül B (Giyilebilir Eldiven)** | ESP32 + MPU-6050 ile ESP-NOW üzerinden kablosuz el jesti kontrolü | **YAZILIM HAZIR** | `esp32/glove/eldiven_verici/` + robot alıcısı (`esp32/robot/`) |
| **ESP32 Robot Firmware** | FreeRTOS çift çekirdekli 100 Hz PID/LQI (+ opsiyonel DOB), WebPanel `:80` / WS `:81`, `VBAT_ADC`, Kalman füzyonu, 4x enkoder (1320 PPR) ve çift-darbe 38 kHz IR homing | **ÜRETİM HAZIR (v3.0)** | `esp32/robot/` ve `component_test/` |
| **Modül C (Otonom IR Yanaşma)** | Çift hüzmeli `2x600 us` 38 kHz IR istasyon (`esp32/station/`), 2x TSOP2238 ve TCRT5000 (2.5 cm) + manyetik dock motor kesici | **SİMÜLASYON DOĞRULANDI; YAZILIM HAZIR** | Webots R2025a (`tests/webots/test_simulation_ir_homing.py`) ve `esp32/station/` |
| **Modül D (Şarj Göstergesi)** | Fiziksel temasla şarj başlangıcı/ayrılış durum LED'i | **DONANIM ŞEMASI HAZIR** | Katman 4 durum LED devresi |
| **Modül E (İlaç Kutusu Taşıma)** | Standart kapalı karton ilaç (Aspirin) kutusunun düşmeden taşınması | **DOĞRULANDI** | Katman 4 dinamik hazne + yerel eksen denetimi |
| **DC Motor Tork/PWM Modeli** | TB6612 PWM, JGB37 Ters-EMK, armatür direnci ve sürekli kalkış ölü bölgesi | **DOĞRULANDI** | Webots R2025a (`tests/webots/test_simulation_pid.py`) |
| **Modül 5.2 (Mobil Doğrulama)** | Telefon kamerasıyla süre, eğim ve konum ölçüm arayüzü | **PLANLAMA AŞAMASINDA** | Harici değerlendirme arayüzü |


---

## İçindekiler

1. [Sistem Ne Yapar?](#1-sistem-ne-yapar)
2. [Sistem Bir Bakışta](#2-sistem-bir-bakışta)
3. [Güncel Sistem Mimarisi](#3-güncel-sistem-mimarisi)
4. [Mekanik ve Şasi Mimarisi](#4-mekanik-ve-şasi-mimarisi)
5. [Donanım ve Elektriksel Mimari](#5-donanım-ve-elektriksel-mimari)
6. [Yazılım ve Kontrol Mimarisi](#6-yazılım-ve-kontrol-mimarisi)
7. [Fiziksel Güvenlik ve Emniyet Kalkanları](#7-fiziksel-güvenlik-ve-emniyet-kalkanları)
8. [Doğrulama ve Simülasyon Testleri](#8-doğrulama-ve-simülasyon-testleri)
9. [Hızlı Başlangıç ve Kullanım](#9-hızlı-başlangıç-ve-kullanım)
10. [Dizin Yapısı](#10-dizin-yapısı)
11. [Dokümantasyon ve Proje Hafızası](#11-dokümantasyon-ve-proje-hafızası)
12. [Lisans ve Telif Hakkı](#12-lisans-ve-telif-hakkı)

---

## 1. Sistem Ne Yapar?

Sistem, ev veya hastane ortamında yatağa bağımlı bir hastanın ihtiyacı olan ilacı tek bir hareketle güvenle ulaştırır:

1. **Dengeler (Modül A):** Dış destek almadan dik konumda aktif dengesini sağlar; otomatik regresyon testlerinde 1.5 N (80 ms) ve etkileşimli `P` tuşu testinde 4.0 N harici itme darbelerinde devrilmeden dik konuma geri döner.
2. **Yönlendirilir (Modül B):** Hastanın veya refakatçinin giydiği kablosuz kontrol eldivenindeki eğim komutlarıyla (İleri, Geri, Sola Dön, Sağa Dön, Dur) 1 metre menzilde sarsıntısız seyreder.
3. **Taşır (Modül E):** Şartname Madde 5.3'e uygun standart kapalı bir karton ilaç (Aspirin / Parol) kutusunu Katman 4 üzerindeki düşme önleyici kaset yuvasında güvenle taşır.
4. **Homing ve Docking (Modül C):** Görev bitiminde 30 cm yarıçaplı yaklaşma bölgesinden 38 kHz diferansiyel IR nirengisiyle şarj istasyonunu bulur, hizalanır ve yanaşır.
5. **Otomatik Şarj (Modül D):** İnsan müdahalesi olmadan 5 saniye içinde fiziksel temas pedleriyle şarjı otomatik başlatır; durum LED'i ile doğrular.
6. **İzlenir (Modül 5.2):** Akıllı telefon kamerasıyla görev süresi, eğim açısı ve kat edilen mesafe harici arayüz üzerinden doğrulanır.

---

## 2. Sistem Bir Bakışta

| Alt Sistem | Uygulama | Görevi |
| :--- | :--- | :--- |
| **Gövde & Şasi** | 150 × 100 mm 4 katmanlı 5 mm Beyaz Dekota, 4x M4 tij | Darbe emici, rijit kutu kafes ve 36×12 mm dikey kablo bacası (Katman 1–3) |
| **Sensör Füzyonu** | GY-521 MPU-6050 (X=0, Y=0 merkezinde), 2-Durumlu Kalman Filtresi | `[pitch, gyro_bias]` durum kestirimi + tekerlek kol ivmesi telafisi |
| **Kontrol Mimarisi** | v3.0 Kaskad PID (#164) <-> 5-Durumlu LQI (#111) + Opsiyonel DOB (#115) | Canlı `[M]`/`[O]` darbesiz geçişli 100 Hz denge, konum tutma ve enkoderli PI dönüş (#38) |
| **Tahrik Sistemi** | 2x JGB37-520 12V DC Redüktörlü Motor, 4x Enkoder (1320 PPR), 85 mm Tekerlek | Yüksek torklu diferansiyel sürüş ve düşük hız M/T odometrisi |
| **Sürücü & Güç** | TB6612FNG Pertinaks (85 × 48 mm, Katman 1 merkezde 3 cm hatla EMI izolasyonu) + ESP32 Pertinaks (70 × 35 mm) dahili 3.3V/GND baraları + XL4016 8A | 12V motor ve 5V lojik besleme hatları, Katman 2'de 2x WAGO 221-415 (`+12 V` / `Ana GND`) |
| **Batarya Paketi** | 3S1P 18650 Li-ion (11.1V, 2000 mAh) + 3S 10A BMS + 3A Cam Sigorta | Gerçek donanım yükünde (~1.0 A) ~1.5–2 saat; düz zemin ideal modelinde (~0.18–0.23 A) 8.6–11.4 saat |
| **Kablosuz İletişim** | ESP-NOW 2.4 GHz Doğrudan MAC Katmanı (1-2 ms gecikme) | Router/Wi-Fi gerektirmeyen güvenilir eldiven-robot linki |
| **Giyilebilir Eldiven** | ESP32 + MPU-6050 sensörlü esnek eldiven | Operatör el eğimini anlık 5 sürüş komutuna dönüştürür |
| **Dijital İkiz** | Webots R2025a, ayrık dinamik ilaç kutusu, düz zemin ve oda | Fiziksel donanıma zarar vermeden simülasyonda doğrulama |

---

## 3. Güncel Sistem Mimarisi

![İki Tekerlekli Denge Robotu Sistem Mimarisi](docs/assets/self_balancing_robot_architecture.svg)

Sistem dört ana katmandan oluşur. Üst katmanlar stratejik referans üretir, alt katmanlar bu referansı refleks düzeyinde eyleme dönüştürür ([Sistem Mimarisi](docs/assets/self_balancing_robot_architecture.svg) | [Durum Akışı](docs/assets/self_balancing_robot_flowchart.svg)):

```text
[Klavye / ESP-NOW komutları + [M] PID/LQI + [O] DOB]
                   |
[Dış döngü: hız hedefi / duruşta konum tutma + integral]
                   |
  [Hedef eğim] <---+--- [2-durumlu Kalman + Opsiyonel DOB]
                   |
   [Kaskad PD veya 5-Durumlu LQI: gerilim komutu]
                   |
[Sürtünme telafisi + %85 ters EMK ileri beslemesi]
                   |
[Enkoderli PI dönüş kontrolü + denge öncelikli sınır]
                   |
         [PWM nicemlemesi: 10 bit (0..1023)]
                   |
      [DC motor / TB6612: gerilim -> tork]
                   |
    [Webots fizik ve zemin teması / ESP32 20 kHz PWM]
```

### Katmanların Sorumlulukları

1. **Giyilebilir Arayüz (Eldiven):** Operatörün el hareketlerini ölçer, filtreler ve ESP-NOW (`GlovePacket_t`) üzerinden 6 komut kimliğinden (`5` sürüş komutu: İleri, Geri, Sol, Sağ, Dur + `HOMING`) birini 20 Hz hızında yayınlar.
2. **Dış Döngü (Navigasyon & Konum):** Hedef hız komutundan gövde yatış açısı referansı üretir; durulduğunda anında koordinat çıpası atarak konumu kilitler.
3. **İç Döngü (Denge Refleksi):** 100 Hz hızında gövde açısını ve açısal hızını denetleyerek robotun yerçekimine yenilmesini engeller.
4. **Fiziksel Eyleme (Motor & Şasi):** Ters EMK ileri beslemesi ve sürtünme telafisi uygulanarak motorlara tork komutu iletilir.

---

## 4. Mekanik ve Şasi Mimarisi

Şasi ölçüleri, montaj kolaylığı, batarya/regülatör yerleşimi ve ağırlık merkezi dengesi dikkate alınarak **150 mm Genişlik × 100 mm Derinlik (15 × 10 cm Dekota)** standardında tasarlanmıştır:

- **Doğal Tampon Koruma:** 85 mm çapındaki tekerlekler, 100 mm şasi derinliğinin içinde kalır; şasi tekerleklerin önünden ve arkasından 7.5'ar mm taşarak engellere karşı doğal tampon görevi görür.
- **Geniş Donanım ve Koridor Alanı:** 150 mm plaka genişliği sayesinde Katman 2'de 3S 18650 batarya, XL4016 regülatör (`37 × 60 mm`) ve 5'li WAGO 221-415 dağıtıcıları genişçe yerleşir; motorlar arasında açık kablo koridoru kalır.
- **Dikey Kablo Bacası (Conduit Riser):** Katman 1–3 boyunca birebir aynı hizada açılan 36 × 12 mm şaft sayesinde hiçbir kablo dışarı sarkmaz; Katman 4 yekparedir ve tekerleklere dolanma riski sıfırdır.
- **Kesintisiz M4 Tij (Gijon) Kafesi:** Titreşimle gevşeyen pirinç distanslar yerine, tabandan tavana uzanan 4 adet paslanmaz M4 tij (Ø4.4 mm delikler, Ø4.0 mm tij), pul ve somunlarla sıkıştırılarak monolitik kutu kafes (box-truss) yapısı elde edilmiştir. Tij delikleri plaka köşelerinden 8 mm içeridedir (`X = +/- 67 mm`, `Y = +/- 42 mm`).

### 4 Katmanın İşlev Dağılımı

1. **Katman 1 (Taban / Base Deck):** Alt-montaj JGB37 motor L-braketleri, TB6612FNG Pertinaks (`85 × 48 mm`, soket + 470 uF + 10k + 3x klemens + 3.3V/GND barası), ön orta TCRT5000 (2.5 cm), şarj temas pedleri ve 36×12 mm kablo bacası.
2. **Katman 2 (Güç / Power Deck):** 3S 18650 Li-ion batarya paketi + BMS (`70 × 75 mm`, 4x 4×18 mm cırt bant yarığı), XL4016 8A regülatör (`37 × 60 mm`), 2x 5'li WAGO 221-415 (`+12 V` ve `Ana GND`), KCD11 switch ve 3A cam sigorta.
3. **Katman 3 (Beyin / Brain Deck):** ESP32 Pertinaks (`70 × 35 mm`, soket + 3.3V/GND header barası), MPU-6050 (tam merkez X=0, Y=0, 2x M3 vidalı rijit montaj), 2x TSOP2238 IR gözleri ve 36×12 mm kablo bacası.
4. **Katman 4 (Tavan / Top Deck):** 80 × 26 mm Aspirin kaset yuvası (tam kesilmeyen kaset iç sınırı), durum LED'i ve yekpare deliksiz tavan plakası.

---

## 5. Donanım ve Elektriksel Mimari

### Güç Dağıtım Hattı

- **12V Ham Batarya Hattı:** Batarya (+) ➔ Katman 2 Sigorta (3A) ➔ KCD11 Switch ➔ Katman 1 TB6612 `VM` pini & Katman 2 XL4016 `IN(+)`.
- **5V Güç Hattı:** XL4016 5.0V çıkışı ➔ Katman 3 ESP32 `VIN` pini.
- **3.3V Lojik & Sensör Hattı:** ESP32 dahili 3.3V LDO ➔ MPU-6050 `VCC`, TB6612 `VCC`, Manyetik Enkoder beslemeleri (ESP32 GPIO 34/35/36/39 pinleri 5V dayanımlı olmadığı için 3.3V zorunludur) ve TSOP2238 `VS` (pin 2; pin 3 GND, pin 1 OUT). Besleme uygunluğu satın alınan parçanın veri sayfası revizyonuyla doğrulanmalıdır.

**IR donanım mimarisi ve sınırı:** Robotta 2x TSOP2238 dijital burst alıcısı, şarj istasyonunda ise ortasında 28 mm mat siyah Dekota ışık ayırıcı bölme (`DOCK_IR_SEPTUM`, `Z = 168 mm` yüksekliğinde) bulunan **2x 38 kHz IR LED** (Sol `%12.5` kısa burst, Sağ `%27.5` uzun burst, Orta Koridor `%40` birleşik burst) kullanılır. Simülasyonda Supervisor hilesi olmadan yalnızca TSOP2238 paket/yoğunluk bilgisi ve TCRT5000 yakınlığıyla 4-bit 5-bölge S-eğrisi (`corridor_bias = +/-0.65, +/-0.42, 0.0`) izlenir (`SCAN -> ALIGN -> APPROACH -> CREEP -> DOCK`). Donanımda ise TSOP2238 çıkışları `CHANGE` kesmeli mikrosaniye darbe genişliği çözücüsüyle ayrıştırılır; elektriksel şarj ve burst eşikleri donanım prototipinde ayrıca sınanacaktır.

### EMI İzolasyon Kararı

Motor sürücü (TB6612FNG) Katman 1 tabanına yerleştirilmiştir. Bu sayede motorlara giden yüksek akımlı (12V, 2-3A) 20 kHz PWM hatları sadece **3 cm** boyunda kalmış; ESP32 ve MPU-6050 üzerindeki elektromanyetik parazit (EMI) sıfırlanmıştır.

---

## 6. Yazılım ve Kontrol Mimarisi

Tek simülasyon modeli gerilim/PWM komutundan motor torku üretir. Çekirdek paket Webots'tan bağımsızdır:

- [config.py](self_balancing_robot/config.py): SSOT merkezi konfigürasyon (`CONFIG` / `RobotConfig`); mekanik, PID/DOB, motor, sensör füzyonu ve IR yanaşma parametreleri.
- [pid_controller.py](self_balancing_robot/pid_controller.py): v3.0 `1100 g / 2.5 cm` şartname uyumlu Webots Optuna kazançlı (Trial #164) kaskad denge/sürüş kontrolü ve enkoder geri beslemeli PI dönüş kontrolü (Trial #38).
- [lqi_controller.py](self_balancing_robot/lqi_controller.py): Webots Optuna Trial #111 kazançlı 5-durumlu ayrık zamanlı LQI tam durum geri beslemeli kontrolcü ve canlı darbesiz (`sync_from`) geçiş katmanı.
- [disturbance_observer.py](self_balancing_robot/disturbance_observer.py): Temas noktası açısal momentumu tabanlı paylaşılan Q-filtreli bozucu gözlemleyicisi (Trial #115, `enable_dob = False` varsayılan).
- [hardware_plant.py](self_balancing_robot/hardware_plant.py): Birleşik donanım faz gecikmesi (`5 ms` IMU DLPF+I2C, `3 ms` eyleyici tau), 30:1 dişli boşluğu (`1.5 derece`), `1320 PPR` enkoder nicemleme ve `0.20 Ohm` 3S pil iç direnci çökmesi modeli (varsayılan her zaman aktif).
- [dc_motor_model.py](self_balancing_robot/dc_motor_model.py): JGB37 motor direnci, ters EMK, redüktör ve sürtünme modeli.
- [ir_homing.py](self_balancing_robot/ir_homing.py): Salt donanım paketi/yoğunluğu tabanlı diferansiyel IR nirengisi, olduğu yerde radar tarama (scan) ve 5-bölge S-eğrisi + TCRT5000 (2.5 cm) yanaşma kontrolcüsü.
- [sensor_fusion.py](self_balancing_robot/sensor_fusion.py): 2-durumlu `[pitch, gyro_bias]` Kalman filtresi + kol ivmesi telafisi.
- [telemetry.py](self_balancing_robot/telemetry.py): Gerçek ve kestirilmiş eğim, hız, konum ve gerilim telemetrisi.
- [webots_env.py](self_balancing_robot/webots_env.py): Çapraz platform Webots yürütücü, sanal ortam ve `runtime.ini` çözümleyicisi.
- [webots_self_balancing_robot.py](webots/controllers/webots_self_balancing_robot/webots_self_balancing_robot.py): Webots dijital ikiz adaptörü; sensörleri okur, simülasyon gürültüsünü ekler, HUD üzerinden `[M]`/`[O]` canlı kontrol sunar ve motorlara fiziksel tork uygular.
- [launcher.py](self_balancing_robot/launcher.py) / [robot_launcher.py](robot_launcher.py) / [main.bat](main.bat): Webots simülasyonunu (`--controller pid|lqi`, `--dob`, `--no-dob`, `--no-rendering`), test paketini (`--mode test`), Webots `runtime.ini` kurulumunu (`--mode setup-webots`, `--python`) ve 300 DPI grafik üretimini (`--mode plots`, `--batch`) tek komuttan başlatan kök çalıştırıcı.

### 6.1 Durum Akışı ve Kontrol Döngüsü

![İki Tekerlekli Denge Robotu Durum Akışı ve Kontrol Döngüsü](docs/assets/self_balancing_robot_flowchart.svg)

İç döngü 100 Hz hızında seçili kontrolcüyle (v3.0 Kaskad PID Trial #164: `KP_VOLT = 25.4201`, `KD_VOLT = 0.9766`, `KV_VEL = 0.9957`, `KP_POS = 0.4300`, `KP_VEL_DRIVE = 0.9954`, `KI_VEL_TRIM = 0.0725`, `max_pitch_target = 0.040`; veya 5-Durumlu LQI Trial #111: `k_x = 12.4370`, `k_v = 31.0978`, `k_theta = 26.3069`, `k_theta_dot = 0.9549`, `k_i = 5.8755`) gerilim üretir. Sürüşte hız hatası hedef eğimi belirler; duruşta histerezisli konum tutma, hız sönümleme ve kalıcı sapmaları telafi eden `pitch_trim` / `z_integral` ile opsiyonel açısal-momentum `DOB` (Trial #115, `[O]` ile canlı açılır, varsayılan kapalı) kullanılır. Yüzde 85 ters EMK ileri beslemesi, sürtünme telafisi ve 10-bit PWM (`max_pwm = 1023`) nicemlemesi uygulanır. Dönüş hızı enkoderlerle takip edilir (`Trial #38`: `kp_turn = 1.4081`, `ki_turn = 11.0468`, `kp_yaw_hold = 4.9710`, `turn_friction_tanh_gain = 5.0335`, `turn_damping_ke_ratio = 0.1812`); gerilim doyumunda dengeye öncelik verilir.

Mevcut kazançlar korunur; yeni ayar yalnız doğrudan Webots koşularıyla ([run_optuna_pipeline.py](analysis/run_optuna_pipeline.py) ve [optimize_controllers.py](analysis/controllers/optimize_controllers.py)) yapılır. Katsayılar ve optimizasyonun kapsamı [optimizasyon kılavuzunda](docs/pid_optimization.md), motor modelinin varsayımları [gerilim modeli belgesinde](docs/voltage_model.md) açıklanır.

---

## 7. Fiziksel Güvenlik ve Emniyet Kalkanları

1. **Devrilme Emniyet Kesicisi (Fall Protection):** Gövde açısı +/- 36 dereceyi aştığında motor PWM sinyalleri derhal sıfırlanır; motorların ve dişlilerin yanması engellenir.
2. **Donanımsal 3A Cam Sigorta:** Motor sıkışması veya kısa devre anında bataryayı korumak için 3A hızlı atan cam sigorta hattı keser.
3. **Dinamik İlaç Kutusu Kaseti:** 80 × 26 mm ölçülerinde 4 kenarlı dekota bariyer sayesinde ani fren veya dürtmelerde ilaç kutusu hazneden fırlamaz.
4. **Stiction Deadband Filtresi:** Düşük gerilim ve düşük motor hızındaki ölü bölge modellenir; kontrolcü sürtünme telafisi uygular. Bu yaklaşık model tam statik sürtünme çözümü değildir.

---

## 8. Doğrulama ve Simülasyon Testleri

### 8.1 Otomatik Test Paketi ve Şartname Doğrulaması

```bash
pytest                                       # Tüm 119 testi (113 birim/parite + 6 Webots simülasyon) koşar
pytest -m "not simulation"                   # Yalnızca 113 simülasyon-dışı testi hızlıca (~15 sn) koşar
python tests/webots/test_simulation_pid.py   # Bağımsız simülasyon test koşucuları (pasif ön-test + denge)
python tests/webots/test_simulation_pid_driving.py
python tests/webots/test_simulation_pid_turning.py
python tests/webots/test_simulation_ir_homing.py
python tests/webots/test_simulation_lqi.py
```

| Test | Kontrol edilen davranış |
| :--- | :--- |
| Pasif Kararsızlık & Denge | 0 V pasif düşüş ön-testi (< 5 s), 30 s statik denge, `+10/-10 derece` toparlanma (10 s), 1.5 N darbe ve kutu güvenliği |
| Sürüş | Simetrik ileri ve geri 0.8–1.2 m fiziksel mesafe, frenlemeden sonraki 3 saniye duruş ve kutu güvenliği |
| Dönüş | İki gürültü tohumunda `< 2 s` tepki ile yerinde ~90 derece (`70-115 derece`) sağ/sol dönüş, tuş bırakınca duruş ve kayma |
| IR Yanaşma | 30 cm yaklaşma konisi ve `+55 derece` emniyet marjı dahil 3 pozdan 2x TSOP2238 + TCRT5000 (2.5 cm) otonom yanaşma (`|X| <= 1.40 cm`, `|Yaw| <= 6.0 derece`) |
| Birim testleri | SSOT konfigürasyon tutarlılığı, motor fiziği, IR nirengi, ortak `PID+LQI` füzyon puanlaması ve dönüş doyum koruması |

Şartname mesafesi fizik motorundan ölçülür. Testlerin geçmesi gerçek donanımı, eşzamanlı sürüş/dönüşü veya tüm şartname modüllerini doğrulamaz. İleri sürüş, frenleme ve dönüş için farklı senaryolar kullanılır.

### 8.2 Kontrolcü Karşılaştırması (Kaskad PID vs. 5-Durumlu LQI & Optuna TPE)

![Kaskad PID vs 5-Durumlu LQI Karşılaştırması](analysis/figures/python/pid_vs_lqi_comparison.png)

![6 Alt Sistem İçin 2 Aşamalı Webots Optuna Öncesi ve Sonrası](analysis/figures/python/webots_optuna_before_after_all6.png)

![6 Alt Sistem Webots Optuna TPE Yakınsama Eğrileri](analysis/figures/python/webots_optuna_convergence_all6.png)

2 aşamalı kanonik Webots TPE optimizasyonu (`STUDY_ORDER = ("fusion", "pid", "lqi", "dob", "turning", "homing")`, Webots `30 * d`, Python presweep `60 * d`) sonucunda `v3.0` (`1100 g / 2.5 cm`) gerçekçi donanım modeli üzerinde **Sensör Füzyonu (Trial #97, üst tavanlı yenilik terimli)**, **Kaskad PID (Trial #164)** (`KP_VOLT = 25.4201`, `KD_VOLT = 0.9766`), **5-Durumlu LQI (Trial #111)** (`k_x = 12.4370`, `k_v = 31.0978`, `k_theta = 26.3069`, `k_theta_dot = 0.9549`, `k_i = 5.8755`) ile canlı `[M]` geçişi ve opsiyonel **DOB (Trial #115)** desteği sağlanmış; `turning` (**Trial #38**: `kp_turn = 1.4081`, `ki_turn = 11.0468`, `kp_yaw_hold = 4.9710`) ve `homing` (**Trial #19**, `1100 g` uyarlamalı `creep_speed_mps = 0.0700`) tüm şartname isterlerini net payla karşılamıştır.

### 8.3 Doğrulama ve Performans Figürleri (`analysis/figures/python/`)

Tüm grafikler IEEE/tez standardında (`Times New Roman` / `DejaVu Serif`, 300 DPI beyaz zemin) canlı Webots simülasyon çıktılarından [plot_tuned_system.py](analysis/comparison/plot_tuned_system.py), [plot_advanced_analysis.py](analysis/comparison/plot_advanced_analysis.py) ve kardeş betikler tarafından üretilir:

| Figür | Gösterdiği |
| :--- | :--- |
| `python_fig1_static_balance_and_push_recovery.png` | Modül A & E: 30 s statik denge, +/-1.5 N harici darbe sönümleme, konum sapması ve kutu emniyeti |
| `python_fig2_driving_and_position_hold.png` | Modül B & E: 0.8–1.2 m sürüş, 3 s hareketsiz konum kilidi ve geri sürüş |
| `python_fig3_differential_turning_and_slip.png` | Modül B: Enkoder geri beslemeli diferansiyel PI dönüş ve yanal kayma analizi |
| `python_fig4_sensor_fusion_and_motor_characteristics.png` | 2-durumlu `[pitch, gyro_bias]` Kalman füzyonu ve JGB37 motor PWM/tork karakteristiği |
| `python_fig5_ir_homing_docking_response.png` | Modül C & E: Salt sensör tabanlı 38 kHz TSOP2238 + TCRT5000 otonom yanaşma yanıtı |
| `python_fig6_ir_homing_2d_scurve_map.png` | Modül C & E: Kuş bakışı 2D S-eğrisi yaklaşma yörüngesi ve optik koridor haritası |
| `python_fig7_power_budget_and_current_safety.png` | Akım bütçesi, TB6612FNG / 3 A sigorta marjı ve 3S 2000 mAh batarya çalışma süresi |
| `python_fig8_robustness_domain_randomization.png` | 10.5 V düşük pil, +10% ek kütle ve +1.0 deg IMU ofseti altında dayanıklılık analizi |
| `python_fig9_hardware_fidelity_sim_to_real.png` | İdeal (0 ms) vs. Donanım-Sadakatli (5 ms IMU + 3 ms eyleyici + 1.5 deg boşluk) Sim-to-Real kıyası |
| `python_fig10_frequency_stability_margins.png` | Ayrık z-düzlemi kapalı çevrim kutupları ve donanım gecikmesi altında Bode faz/kazanç marjları |
| `python_fig11_integrated_mission_module_e.png` | Modül A -> B -> C -> D -> E kesintisiz bütünleşik ilaç taşıma ve otonom şarj yanaşma görevi |
| `pid_vs_lqi_comparison.png` | Kaskad PID ve 5-Durumlu LQI Webots senaryo karşılaştırması *(v2.3 güncel değerleri `config.py` / `lqi_gains.json` içindedir)* |
| `webots_optuna_before_after_all6.png` | 6 alt sistem için 2 aşamalı kanonik Webots Optuna Öncesi/Sonrası kıyaslaması |
| `webots_optuna_convergence_all6.png` | 6 alt sistem (PID, LQI, DOB, Turning, Homing, Joint Fusion) Optuna TPE yakınsama panosu |
| `before_after_comparison.png` | Önceki temel dengeleme vs. güncel ayarlanmış kontrolcü kıyaslaması |

![Statik Denge ve İtme Darbesi Toparlanması](analysis/figures/python/python_fig1_static_balance_and_push_recovery.png)

![Sürüş ve Konum Kilidi](analysis/figures/python/python_fig2_driving_and_position_hold.png)

![Diferansiyel Dönüş ve Kayma](analysis/figures/python/python_fig3_differential_turning_and_slip.png)

![Sensör Füzyonu ve Motor Karakteristiği](analysis/figures/python/python_fig4_sensor_fusion_and_motor_characteristics.png)

![IR Homing ve Yanaşma Yanıtı](analysis/figures/python/python_fig5_ir_homing_docking_response.png)

![2D S-Eğrisi IR Yaklaşma Haritası](analysis/figures/python/python_fig6_ir_homing_2d_scurve_map.png)

![Güç Bütçesi ve Akım Güvenliği](analysis/figures/python/python_fig7_power_budget_and_current_safety.png)

![Domain Randomization Dayanıklılık Analizi](analysis/figures/python/python_fig8_robustness_domain_randomization.png)

![Sim-to-Real Donanım Sadakati Analizi](analysis/figures/python/python_fig9_hardware_fidelity_sim_to_real.png)

![Frekans Alanı Faz ve Kazanç Marjları](analysis/figures/python/python_fig10_frequency_stability_margins.png)

![Bütünleşik Modül E İlaç Taşıma ve Yanaşma Görevi](analysis/figures/python/python_fig11_integrated_mission_module_e.png)

![Öncesi ve Sonrası Karşılaştırması](analysis/figures/python/before_after_comparison.png)

### 8.4 MATLAB R2025b & Simulink/Stateflow/MPC/Simscape Doğrulama Figürleri (`analysis/figures/matlab/`)

Tüm MATLAB analizleri `self_balancing_robot/config.py` ve `analysis/controllers/lqi/design_lqi.py` üzerindeki tek kaynaktan ([export_ssot_params.py](analysis/matlab/export_ssot_params.py) -> `ssot_params.json`, matris eşleşme farkı `2.842e-14`) beslenir. Doğrulama sonuçları ([analysis/matlab/README.md](analysis/matlab/README.md)):

- **Klasik & Ayrık Kararlılık (`8 ms` donanım gecikmesi + `odometry_vel_alpha = 0.10`):** Kaskad PID (`T#118`) `max|z| = 0.99873`, `PM = 31.50 derece`, `Disk PM = 16.14 derece`; 5-Durumlu LQI (`T#120`) `max|z| = 0.99891`, `PM = 47.23 derece`, `Disk PM = 27.80 derece`.
- **27-Köşeli Gürbüzlük (`m_body +/- 15%`, `L_com +/- 12%`, `R_total +/- 15%`):** Her iki kontrolcüde **0/27 kararsız köşe** (`robstab mu`: PID `1.534`, LQI `3.180`; `+/- 36 derece` RoA `%98.3`).
- **Simulink + Stateflow MIL (`robot_mil_stateflow.slx`):** **4/4 güvenlik/görev MIL testi geçti** (`ESTOP_FALL` mandalı, tek I2C parazit bağışıklığı, `< 2 s` şarj LED sönmesi).
- **Kısıtlı MPC & Simscape Multibody (`robot_simscape_multibody.slx`):** Kısıtlı MPC `0.295 ms/adım` (`1.25 V/s` düşük slew) üretirken PID `0.009 ms/adım` ve LQI `0.006 ms/adım` ile ESP32 100 Hz döngüsüne uygundur (`matlab_verification_summary.json`); Simscape Multibody Euler-Lagrange ile `0.1106 N` / `0.0054 N*m` içinde eşleşir (`12 V` durma torku `9.5x`, `3 A` sigorta `5.6x` emniyet payı). *(Not: `ssot_params.json` v2.3 ile güncellenmiştir; `matlab_fig1..9` ve özet JSON son tam MATLAB R2025b koşumunu yansıtır.)*

| Figür | Gösterdiği |
| :--- | :--- |
| `matlab_fig1_stability_root_locus.png` | 100 Hz `z`-düzlemi kutupları ve `8 ms` gecikmeli `Kp_volt`/`Kd_volt` kazanç süpürmesi |
| `matlab_fig2_stability_bode_nyquist.png` | `8 ms` gecikmeli açık çevrim Bode (GM/PM) ve Nyquist diyagramı (Disk PM) |
| `matlab_fig3_stability_step_push_response.png` | Doğrusal olmayan `+10 derece` toparlanma, `1.5 N` itme ve `1.0 m` sürüş kıyaslaması |
| `matlab_fig4_robust_zdomain_sensitivity.png` | `S(z)`/`T(z)` duyarlılık zirveleri ve 27 köşeli parametrik Disk Margin / `max|z|` analizi |
| `matlab_fig5_nonlinear_backlash_roa.png` | `1.5 derece` dişli boşluğu Describing Function (`-1/N(A)`) ve `+/- 36 derece` faz düzlemi RoA |
| `matlab_fig6_simulink_mil_stateflow.png` | `Robot_Mission_Safety_FSM` 4/4 MIL güvenlik testi ve Simulink `+10 derece` kapalı çevrim |
| `matlab_fig7_mpc_benchmark.png` | Kısıtlı doğrusal MPC vs. PID / LQI / LQI+DOB takip, slew ve işlem süresi kıyaslaması |
| `matlab_fig8_simscape_torque_inertia.png` | Simscape Multibody vs. Euler-Lagrange çapraz kontrolü ve JGB37 / 3A sigorta emniyeti |
| `matlab_fig9_kalman_dare_and_dob_rejection.png` | 2-durumlu Kalman (`T#71`) DARE Pareto'su, gyro bias yakınsaması ve DOB (`T#63`) Q-filtresi |

![MATLAB Ayrık Kutup ve Kazanç Analizi](analysis/figures/matlab/matlab_fig1_stability_root_locus.png)

![MATLAB Bode ve Nyquist Marjları](analysis/figures/matlab/matlab_fig2_stability_bode_nyquist.png)

![MATLAB 27-Köşeli Gürbüzlük Analizi](analysis/figures/matlab/matlab_fig4_robust_zdomain_sensitivity.png)

![MATLAB Simulink ve Stateflow MIL Doğrulaması](analysis/figures/matlab/matlab_fig6_simulink_mil_stateflow.png)

![MATLAB Kısıtlı MPC Kıyaslaması](analysis/figures/matlab/matlab_fig7_mpc_benchmark.png)

![MATLAB Simscape Multibody ve Tork Analizi](analysis/figures/matlab/matlab_fig8_simscape_torque_inertia.png)

---

## 9. Hızlı Başlangıç ve Kullanım

### Önbelleksiz çalışma

Proje ortamını Windows'ta `setup_env.bat`, Linux/macOS'ta `./setup_env.sh` ile kurun. Betikler `.env.example` dosyasından yerel `.env` ayar dosyası oluşturur (varsa mevcut ayarı korur), Python bytecode, Ruff ve pip önbelleklerini kurulum süresince kapatır ve `webots/controllers/*/runtime.ini` dosyalarını yerel sanal ortama bağlar. VS Code'da bu projeye ait yeni Windows terminalleri de aynı ayarları alır; `.pytest_cache` proje ayarından kapalıdır. Webots ana kontrolcüsü arayüzden başlatıldığında bytecode yazmaz. Webots'un ilk açılışta indirdiği resmi `EXTERNPROTO` dosyaları ve Matplotlib'in kullanıcı düzeyindeki font önbelleği bu ayarlardan bağımsızdır. Genel kullanıcı ayarları değiştirilmez.

### Gereksinimler ve Kurulum

1. **Python 3.10 - 3.14 ve Modüler Paketleme (`pyproject.toml`):**
   Çekirdek `self_balancing_robot` paketi **sıfır harici bağımlılığa** sahiptir (saf Python standart kütüphanesi). İhtiyaca göre yalnızca istediğiniz grubu veya tüm araçları kurabilirsiniz:
   - **Windows tek tık tam kurulum:** `setup_env.bat` (`.[all]` + `.env` + Webots `runtime.ini`)
   - **Linux / macOS tam kurulum:** `chmod +x setup_env.sh && ./setup_env.sh`
   - **Modüler `pip` kurulum seçenekleri:**
     - `pip install -e .` (yalnızca sıfır bağımlılıklı çekirdek paket ve `self-balancing-robot` başlatıcısı)
     - `pip install -e ".[analysis]"` (`numpy`, `matplotlib` — grafik ve analiz betikleri)
     - `pip install -e ".[optuna]"` (`numpy`, `optuna` — 2 aşamalı Optuna optimizasyonu)
     - `pip install -e ".[test]"` (`pytest`, `ruff`, `numpy`, `optuna`)
     - `pip install -e ".[firmware]"` (`platformio` — ESP32 derleme ve yükleme)
     - `pip install -e ".[all]"` (tüm Python araçları)
   - Sanal ortam dışı veya el ile kurulumlarda Webots `runtime.ini` dosyalarını yenilemek için:
     `python -B -m self_balancing_robot.launcher --mode setup-webots`
2. **Webots R2025a:**
   Simülasyon ortamı için [Cyberbotics Webots R2025a](https://cyberbotics.com/) kurulu olmalıdır. Harici 3B mesh veya model ağırlığı indirilmesi gerekmez; yalnızca resmi Webots R2025a `EXTERNPROTO` dosyalarını ilk açılışta önbelleğe almak için internet bağlantısı yeterlidir. Standart dışı bir konuma kurulduysa `WEBOTS_EXECUTABLE` veya `WEBOTS_HOME` ortam değişkeni tanımlanabilir.

### Webots Simülasyonunu Açma

```bash
main.bat                                     # Windows kök çalıştırıcı (PID, DOB kapalı)
main.bat --controller lqi --dob              # LQI + DOB ile başlatma
python -B robot_launcher.py --mode test      # Doğrudan test paketini koşma (Linux/macOS/Windows)
webots webots/worlds/self_balancing_robot.wbt

# Çapraz platform ESP32 firmware ve component_test derlemesi
python -B esp32/build_firmware.py --target all --action build

# SSOT MATLAB R2025b & Simulink/Stateflow/MPC/Simscape doğrulaması
python -B analysis/matlab/export_ssot_params.py
matlab -batch "addpath('analysis/matlab'); run_all_matlab_analysis"
# Windows'ta PATH'te değilse:
& 'C:\Program Files\MATLAB\R2025b\bin\matlab.exe' -batch "addpath('analysis/matlab'); run_all_matlab_analysis"
```

### Klavye ile Teleoperasyon Kontrolleri

Simülasyon penceresine tıkladıktan sonra aşağıdaki tuşlarla robot kontrol edilir:
- **W / Yukarı Ok:** İleri sürüş (güvenli nominal hız)
- **S / Aşağı Ok:** Geri sürüş (güvenli nominal hız)
- **A / Sol Ok:** Sola yumuşak dönüş (~31°/s)
- **D / Sağ Ok:** Sağa yumuşak dönüş (~31°/s)
- **H Tuşu:** Otonom 38 kHz IR alıcı-verici istasyona yanaşma modu (`IRHomingController`, 2x TSOP2238 + TCRT5000 2.5 cm)
- **M Tuşu:** Kontrolcüyü canlı ve darbesiz (bumpless) olarak değiştir (`PID <-> 5-Durumlu LQI`)
- **O Tuşu:** Paylaşılan açısal-momentum Bozucu Gözlemleyicisini (`DOB`) canlı aç/kapat (varsayılan: kapalı)
- **P Tuşu:** Robota 4.0 N harici bozucu itme kuvveti uygula
- **Boşluk (Space):** Dinamik fren yap ve durduğun noktaya konum kilidi at
- **R Tuşu:** Robotu ve ilaç kutusunu başlangıç konumuna ve dik dengeye sıfırla

---

## 10. Dizin Yapısı

```text
self-balancing-robot/
├── .github/workflows/ci.yml              # Python 3.10-3.13 + Windows test, ruff ve PlatformIO CI hattı
├── analysis/                             # Kontrol, telemetri ve Webots optimizasyon araçları
│   ├── README.md                         # Analiz ve doğrulama araçları kılavuzu
│   ├── optuna_registry.py                # 2 aşamalı Optuna SSOT kayıt defteri ve kanonik yol yöneticisi
│   ├── run_optuna_pipeline.py            # Ana 2 aşamalı Optuna orkestratörü (presweep -> webots)
│   ├── run_all_webots_optuna.py          # Kök tam-döngü Webots Optuna sarmalayıcısı
│   ├── thesis_style.py                   # Birleşik IEEE/tez 300 DPI grafik stili
│   ├── generate_diagrams.py              # Tez-tipi İngilizce SVG diyagram üreteci
│   ├── comparison/                       # Sistem dinamiği ve Webots grafik motoru
│   │   ├── plot_advanced_analysis.py     # Sim-to-Real (Fig 9), Bode/Kutup (Fig 10) ve Modül E (Fig 11) üreticisi
│   │   ├── plot_tuned_system.py          # 300 DPI akademik Webots doğrulama grafikleri üreticisi
│   │   ├── plot_before_after.py          # İyileştirme öncesi/sonrası karşılaştırma grafiği üreticisi
│   │   ├── plot_webots_optuna_before_after.py # Webots paralel Optuna Before/After + yakınsama panosu
│   │   └── plot_pid_vs_lqi.py            # Kaskad PID vs. 5-Durumlu LQI Webots kıyaslama grafiği üreticisi
│   ├── controllers/                      # PID, LQI ve DOB tasarım/optimizasyon araçları
│   │   ├── optuna_suite/                 # Modüler Optuna çekirdeği (scenarios, runtime_builders, scoring, webots_evaluator, runner)
│   │   ├── optimize_controllers.py       # Birleşik Webots/Python Optuna CLI giriş noktası (pid, lqi, dob, fusion, turning, homing)
│   │   ├── optuna_utils.py               # Boyuta ölçekli deneme bütçesi (30*d) ve startup deneme hesabı
│   │   ├── python_plant_sim.py           # Aşama 1 hızlı doğrusal-olmayan RK4 Python ikizi
│   │   ├── webots_optuna_runtime.py      # Kalıcı Webots <extern> oturum, SQLite WAL ve lock havuzu
│   │   ├── lqi/                          # DARE tabanlı 5-durumlu LQI sentezi (design_lqi.py, lqi_gains.json)
│   │   └── pid/                          # Webots simülasyon koşucusu (`simulation_runner.py`) ve referans PID JSON'ları
│   ├── figures/matlab/                   # 300 DPI MATLAB/Simulink figürleri (matlab_fig1..9)
│   ├── figures/python/                   # 300 DPI figürler (python_fig1-11, pid_vs_lqi, before_after, webots_optuna_*)
│   └── matlab/                           # SSOT MATLAB R2025b, Stateflow MIL, MPC, Simscape ve Kalman/DOB paketi
├── component_test/                       # ESP32 masaüstü (bench) bileşen doğrulama yazılımı
├── docs/                                 # Dokümantasyon ve şartnameler
│   ├── specs/                            # Şartname, akademik takvim ve tanıtım PDF'leri
│   ├── reports/                          # FR-1558 yönetim planı ve proje raporları
│   ├── cad/                              # Lazer kesim DXF, teknik SVG ve A4 PDF şablonları
│   ├── assets/                           # self_balancing_robot_architecture.svg, self_balancing_robot_flowchart.svg
│   ├── hardware_measurements.md          # Gerçek donanım masaüstü ölçüm ve montaj kaydı
│   ├── voltage_model.md                  # DC motor ve TB6612 gerilim/tork modeli varsayımları
│   └── pid_optimization.md               # Doğrudan Webots Optuna PID optimizasyon kılavuzu
├── esp32/                                # Gömülü yazılımlar (ESP32)
│   ├── build_firmware.py                 # Çapraz platform PlatformIO derleme/yükleme yardımcısı
│   ├── robot/                            # Denge robotu FreeRTOS / PID / LQI / DOB / WebPanel / WS / IR Homing firmware'i
│   ├── station/                          # Şarj istasyonu çift hüzmeli 38 kHz IR verici (ESP32-C3 / DevKit)
│   └── glove/                            # Giyilebilir eldiven ESP-NOW verici taslağı (eldiven_verici/)
├── logs/                                 # Tarihli telemetri, doğrulama ve deney kayıtları
│   ├── optuna/                           # Kanonik (`canonical/`) ve arşivli 2 aşamalı Optuna aramaları ve raporları
│   ├── telemetry/pid_balance/            # Webots varsayılan çalışma telemetrisi
│   ├── validation/                       # Test telemetrisi (`homing/`, `lqi_balance/`, `passive_pretest/`, `pid_balance/`)
│   ├── pid_tuning/validation/driving/    # Tarihli sürüş doğrulamaları
│   └── pid_tuning/validation/turning/    # Tarihli dönüş doğrulamaları
├── self_balancing_robot/                 # Bağımsız çekirdek robot yazılım paketi
│   ├── __init__.py                       # Paket dışa aktarımları
│   ├── _drive_base.py                    # Ortak odometri, kayan çıpa, sürtünme ve yönelim tutmalı PI dönüş sınıfı
│   ├── config.py                         # SSOT merkezi konfigürasyon (CONFIG / RobotConfig)
│   ├── dc_motor_model.py                 # JGB37 direnç, ters EMK, redüktör ve sürtünme modeli
│   ├── disturbance_observer.py           # Paylaşılan açısal-momentum Q-filtreli bozucu gözlemleyicisi
│   ├── hardware_plant.py                 # Donanım faz gecikmesi, dişli boşluğu, 1320 PPR ve pil çökmesi modeli
│   ├── ir_homing.py                      # Diferansiyel IR nirengi ve istasyona yanaşma kontrolcüsü
│   ├── launcher.py                       # Kök çalıştırıcı CLI modülü (sim / test / plots)
│   ├── lqi_controller.py                 # 5-durumlu ayrık zamanlı LQI (DARE) ve PI dönüş kontrolcüsü
│   ├── pid_controller.py                 # Gerilim tabanlı kaskad denge ve PI dönüş kontrolcüsü
│   ├── sensor_fusion.py                  # 2-durumlu Kalman eğim ve gyro bias kestirimi
│   ├── telemetry.py                      # Zaman serisi CSV telemetri kaydedicisi
│   └── webots_env.py                     # Çapraz platform Webots/venv/runtime.ini çözümleyicisi
├── tests/                                # Kategorize testler (platform, control, optimization, webots)
├── webots/                               # Webots R2025a dijital ikiz ortamı
│   ├── worlds/self_balancing_robot.wbt   # Dijital ikiz simülasyon dünyası
│   └── controllers/                      # Webots adaptörleri (webots_self_balancing_robot/ ve ir_beacon/)
├── main.bat                              # Windows kök başlatıcı betiği
├── robot_launcher.py                     # Python kök başlatıcı giriş noktası
├── pyproject.toml                        # Paket ve pytest yapılandırması
├── setup_env.bat                         # Windows venv oluşturma ve .[all] kurulumu
├── setup_env.sh                          # Linux/macOS venv oluşturma ve .[all] kurulumu
├── pyrightconfig.json                    # Pyright tip ve modül yolu yapılandırması
├── ruff.toml                             # Ruff lint yapılandırması
├── CITATION.cff                          # Akademik atıf üstverisi
├── CHANGELOG.md                          # Sürüm ve değişiklik geçmişi
├── AGENTS.md                             # Teknik hafıza, mimari kararlar ve proje arşivi
├── README.md                             # Proje ana dokümantasyonu
└── LICENSE                               # MIT
```

---

## 11. Dokümantasyon ve Proje Hafızası

- **Proje Teknik Hafızası & Karar Günlüğü:** [AGENTS.md](AGENTS.md)
- **Gerçek Donanım Ölçüm ve Montaj Kaydı:** [hardware_measurements.md](docs/hardware_measurements.md)
- **Analiz ve Doğrulama Araçları:** [analysis/README.md](analysis/README.md)
- **Sürüm Değişiklik Geçmişi:** [CHANGELOG.md](CHANGELOG.md)
- **Resmi Şartname Belgesi:** [YTU_EEF_CDTP_Ev_Ici_Ilac_Tasima_Denge_Robotu_TR_v14.pdf](docs/specs/YTU_EEF_CDTP_Ev_Ici_Ilac_Tasima_Denge_Robotu_TR_v14.pdf)
- **5 mm Dekota Kesim Şablonu (1:1 A4 PDF / DXF / SVG):** [dekota_kesim_sablonu_1e1_A4.pdf](docs/cad/dekota_kesim_sablonu_1e1_A4.pdf), [dekota_katman2_tek_1e1_A4.pdf](docs/cad/dekota_katman2_tek_1e1_A4.pdf), [dekota_katmanlari.dxf](docs/cad/dekota_katmanlari.dxf) ve [dekota_kesim_sablonu.svg](docs/cad/dekota_kesim_sablonu.svg)

---

## 12. Lisans ve Telif Hakkı

Bu proje [MIT Lisansı](LICENSE) kapsamında lisanslanmıştır. Yıldız Teknik Üniversitesi Elektrik-Elektronik Fakültesi ÇDTP bitirme projesi kapsamında geliştirilmiştir.
