# İki Tekerlekli Ev İçi Hasta Destek ve İlaç Taşıma Denge Robotu

## Kapsamlı Proje Hafızası, Mimari Kararlar ve Gelişim Dokümanı (AGENTS.md)

> Bu doküman; projenin en başından bugüne kadar geçirdiği tüm tasarım fazlarını, mekanik, elektronik ve kontrol teorisi kararlarını, "Neden böyle yaptık?" arşivini ve gelecekte açılacak yeni yapay zeka sohbetlerinin bağlamı hiç kaybetmemesi için gereken tam teknik hafızayı içerir.

---

## 1. Kesin Biçimlendirme ve İletişim Kuralları (STRICT)

- **ÖNBELLEK YAZMA:** `setup_env.bat` proje ortamını kurarken Python bytecode, Ruff ve pip önbelleklerini kapatır. VS Code proje terminalleri de bu önbellekleri kapatır; pytest disk önbelleği proje ayarında kapalıdır. Bilgisayarın genel ortam değişkenlerini veya başka projelerin önbelleklerini değiştirmeyin.
- **ASLA LATEX VEYA DOLAR İŞARETİ (`$`, `$$`) KULLANILMAYACAK:**
  Kullanıcı arayüzü LaTeX/MathJax render etmez; ham kod gibi görünür.
  Tüm matematik, açılar, birimler ve formüller düz metin (plain text) olarak yazılacaktır:
  Örnek: `45 derece`, `5.0 saniye`, `30 FPS`, `50 Hz`, `Kp = 0.16`, `v_max = A * w`, `+/- 45 derece`, `tau = 45 ms`.
- **DOKÜMANTASYONA VE COMMITLERE ANLIK KONUŞMA SAYILARI YAZILMAYACAK:**
- **GIT COMMIT DİLİ VE FORMATI (STRICT ENGLISH):** Tüm Git commit mesajları istisnasız İngilizce ve Conventional Commits formatında (`feat:`, `fix:`, `docs:`, `refactor:`, `chore:`, `test:`) yazılacaktır.
- **GITHUB RELEASE NOTLARI DİLİ VE TEK ŞABLON KURALI:**
  Tüm GitHub Release notları tek bir iki dilli (`Türkçe + English`) ortak şablonda yazılacaktır (`# vX.Y — <TR Başlık> / <EN Title>`, ardından `## Türkçe` ve `## English` bölümleri altında `Özet/Summary`, `Öne Çıkan Değişiklikler/Highlights`, `Doğrulama/Validation`).
- **MODÜL BAŞLIK DİLİ:** Tüm aktif Python modül docstring başlıkları (`"""..."""`) Türkçe yazılır.
- **DOSYA BAĞLANTILARI:** Kod ve tasarım dosyalarına her zaman GitHub markdown link formatında (`[dosya_adi](file:///c:/YTU/self-balancing-robot/...)`) tıklanabilir referans verilecektir.

---

## 2. Proje Tanımı ve Şartname İsterleri (YTÜ EEF ÇDTP)

- **Resmi Şartname Belgesi:** [YTU_EEF_CDTP_Ev_Ici_Ilac_Tasima_Denge_Robotu_TR_v14.pdf](file:///c:/YTU/self-balancing-robot/docs/specs/YTU_EEF_CDTP_Ev_Ici_Ilac_Tasima_Denge_Robotu_TR_v14.pdf)
- **Ana Hedef:** Kendi dengesini aktif olarak sağlayan iki tekerlekli robot (Inverted Pendulum); giyilebilir eldiven arayüzüyle yönlendirilerek standart bir ilaç (Aspirin vb.) kutusunu ev içinde taşır ve ardından insan müdahalesi olmadan otonom biçimde şarj istasyonuna yerleşip şarjı başlatır.

### Şartname Modülleri ve Başarı Metrikleri

1. **Modül A (Statik Denge):** Robotun dış destek almadan en az 30 saniye boyunca dik ve dengede kalması.
2. **Modül B (Robot Yönlendirmesi):** Giyilebilir eldiven üzerinden verilen kablosuz komutlarla (ileri, geri, sola dön, sağa dön, dur) 0.8 m – 1.2 m mesafe katetmesi.
3. **Modül C (Otonom Şarj):** 30 cm yarıçaplı 90 derece yaklaşma bölgesinden itibaren IR nirengisiyle istasyonu bulması, yanaşıp hizalanması ve 5 saniye içinde fiziksel temas pedleriyle şarjı otomatik başlatması.
4. **Modül D (Şarj Göstergesi):** Donanımsal durum LED'inin şarj başladığında yanması, ayrıldığında 2 saniye içinde sönmesi.
5. **Modül E (Bütünleşik Görev & İlaç Taşıma):** Standart kapalı bir ilaç (Aspirin / Parol) kutusunu düşürmeden tüm görevi tamamlaması.
6. **Modül 5.2 (Mobil Kamera Değerlendirme Uygulaması):** Telefon kamerasıyla robotun konumunu, eğimini ve süresini ölçen harici izleme/doğrulama arayüzü.

### 2.1. Takım İçi Görev Dağılımı ve Çalışma Kapsamı Sınırları

- **Kullanıcının / Bu Çalışmanın Kesin Görev Kapsamı:**
  1. **İki Tekerlekli Robotun Aktif Dengesi:** MPU-6050 sensör füzyonu ve FreeRTOS üzerinde 100 Hz kaskad gerilim/PWM PID döngüsü ile robotun dik ve stabil kalmasını sağlamak.
  2. **Robotun Yönlendirilmesi:** Gelen hareket komutlarıyla (ileri, geri, sağ, sol, dur) robotun dengesini bozmadan 0.8 m – 1.2 m kontrollü hareket etmesini sağlamak.
  3. **Otonom İstasyon Yanaşması:** Gelen yanaşma komutuyla (Homing) 30 cm mesafeden 38 kHz IR verici fenerini nirengi alarak şarj istasyonu dayanağına otonom yanaşıp durmak.
- **Kapsam Dışı Olan (Grup Arkadaşlarından Gelecek) Kısımlar:**
  - **Giyilebilir Eldiven Tasarımı ve Donanımı:** Eldivenin mekanik ve fiziksel üretimi kullanıcıya ait değildir; eldivenden robota yalnızca ESP-NOW üzerinden standart 5 sürüş komutu paketi iletilecektir.
  - **Şarj Devresi / İstasyon Elektriksel Tasarımı:** Şarj istasyonunun iç güç elektroniği, pilin nasıl ve kaç amperle şarj edileceği kullanıcı görev kapsamı dışındadır. Robotun görevi şarj pedlerini istasyon temas noktasına fiziksel olarak ulaştırmaktır.
- **Evde Test, Simülasyon ve Geliştirme Stratejisi:**
  - **Eldivensiz Bilgisayar Üzerinden Doğrudan Kontrol (Seri Port / Wi-Fi / Python Köprüsü):** Eldiven hazır olmasa dahi evdeki testlerde robot, bilgisayardan USB seri port veya yerel ağ/Wi-Fi üzerinden klavye komutlarıyla (W/A/S/D/Space/H) birebir yönlendirilebilecek bir kontrol arabirimi barındıracaktır.
  - **Adaptör ile Güç Beslemesi (Tethered Bench Testing):** Ev ortamındaki PID ayarı, motor sürücü ve sensör testlerinde Li-ion pil takma ve şarj etme zorunluluğu olmadan, doğrudan 12V 3A – 5A DC güç adaptörüyle kablolu (tethered) besleme ile güvenle çalışılacaktır. Yazılım ve güç mimarisi buna uygun yapılandırılacaktır.

---

## 3. Mekanik Mimari & Tasarım Kararları

### 3.1. Şasi Ölçüleri: 150 mm Genişlik × 100 mm Derinlik (15 × 10 cm Dekota)

- **Neden 150 × 100 mm?**
  - **Tekerlek Koruması (Doğal Tampon):** Tekerlek çapı 85 mm, şasi derinliği 100 mm'dir. Şasi, tekerleklerin önünden ve arkasından 7.5'ar mm taşarak engellere karşı güçlü tampon görevi görür.
  - **Geniş Güç ve Kontrol Alanı:** 150 mm genişlik sayesinde Katman 2'de 3S 18650 batarya + BMS (`70 × 75 mm`), XL4016 alüminyum soğutuculu regülatör (`37 × 60 mm`) ve 2x 5'li WAGO 221-415 (`+12 V` / `Ana GND`) rahatça yerleşir. Katman 3'te ise ESP32 Pertinaks (`70 × 35 mm`, dahili 3.3V/GND barası) ve yan USB bağlantısı için geniş montaj payı kalır.
  - **İlaç Kutusu Oranı:** Katman 4'teki 80 × 26 mm kaset yuvası plakanın tam ortasında dengeli durur; üst kat yüksek akımlı güç hatlarından tamamen arındırılmıştır.
  - **Hammadde Verimi:** 4 katmanın tamamı standart 35 × 50 cm Dekota tabakasından sıfır fire ve rahat kesim payıyla çıkar.

### 3.2. Malzeme Seçimi: 5 mm Beyaz Dekota (Forex)

- **Neden 5 mm Dekota?**
  - **Kırılmazlık:** Robot ilk PID denemelerinde devrildiğinde pleksi gibi çatlamaz, darbeyi emer.
  - **Evde Kolay İşleme:** Matkap gerekmeden tornavida veya maket bıçağıyla pürüzsüzce delinir ve kesilir.
  - **Kablo Gizleme:** Şeffaf pleksi iç kabloları gösterip dağınık dururken, mat beyaz dekota kabloları gizler ve medikal cihaz estetiği sunar.

### 3.3. Tij (Gijon) vs. Distans (Standoff) Kararı

- **Problem:** Modüler pirinç/naylon distanslar motor titreşimlerinde vida dişlerinden gevşer ve katmanlar üst üste eklendikçe gövdede esnemeye yol açar. Bu mekanik esneme MPU-6050 sensörüne yalancı açısal ivme basarak PID döngüsünü kararsızlaştırır.
- **Çözüm:** Taban katmanından en üst kata kadar uzanan **4 adet kesintisiz M4 paslanmaz çelik tij (gijon - 12.5 cm boy, Ø4.4 mm delikler)** kullanıldı. Her katman altından ve üstünden M4 pul ve somunla sıkıştırılarak monolitik kutu kafes (box-truss) yapısı elde edildi. Tij delikleri 150×100 mm plaka köşelerinden 8 mm içeridedir (`X = +/- 67 mm`, `Y = +/- 42 mm`).

### 3.4. Dikey Kablo Bacası (Conduit Riser) Mimarisi

- Katman 1–3 boyunca birebir aynı koordinatta (`X=0 mm`, `Y=-39 mm` / referansta `X=75 mm, Y=11 mm`) **36 mm × 12 mm** dikey kablo bacası açıldı (Katman 4 tavan plakası yekpare bırakılmıştır).
- Kablolar şasinin dışından sarkmaz; asansör bacası gibi içeriden yukarı çıkar. Tekerleklere dolanma veya dış engellere takılma riski sıfırdır.

### 3.5. 4 Katmanın İşlev Dağılımı

1. **Katman 1 (Taban / Base Deck):** Alt-montaj JGB37 Motor L-braketleri, **TB6612FNG Pertinaks (`85 × 48 mm`, soket + 470 uF + 10k + 3x klemens + 3.3V/GND bara)**, ön orta kenarda TCRT5000 (2.5 cm yakınlık sensörü), ön kenara sıfır şarj temas pedleri (2x 15×6 mm), Dikey kablo bacası (36×12 mm).
2. **Katman 2 (Güç / Power Deck):** 3S 18650 Li-ion batarya paketi + BMS (`70 × 75 mm`, 4x 4×18 mm cırt bant yarığı), XL4016 8A regülatör (`37 × 60 mm`, soğutuculu, spacer ile), sol kanatta 2x 5'li WAGO 221-415 (`+12 V` ve `Ana GND`), KCD11 Rocker Switch (19×13 mm, arka yüzeyde 5 mm Dekota için inceltme), 3A Panel Tipi Cam Sigorta (Ø12.2 mm), dikey kablo bacası (36×12 mm).
3. **Katman 3 (Kontrol / Brain Deck):** **ESP32 Pertinaks (`70 × 35 mm`, soket + 3.3V/GND header barası)**, **MPU-6050 (Tam merkez X=0, Y=0, 2x M3 vidalı rijit montaj)**, Ön kenarda 85 mm aralıklı 2x TSOP2238 IR gözleri, Dikey kablo bacası (36×12 mm).
4. **Katman 4 (Tavan / Top Deck):** **80 × 26 mm Aspirin/Parol kaset yuvası** (tam kesilmeyen kaset iç sınırı), Durum/Şarj LED'i (Ø5.0 mm) ve deliksiz yekpare tavan plakası.

---

## 4. Donanım & Güç Mimarisi (Power Budget)

### 4.1. Güç Dağıtım Hattı

- **Ana Batarya Hattı (12V Ham Güç):**
  - Batarya (+) ➔ Katman 2 Sigorta (3A) ➔ KCD11 Switch ➔ Katman 1 TB6612 `VM` pini & Katman 2 XL4016 `IN(+)`.
  - Kablo: 0.50 mm² veya 22 AWG çok damarlı montaj teli.
  - Batarya soketi: Kablolu XT60 Erkek (10 cm silikon kablolu).
- **5V Güç Hattı (XL4016 Step-Down Çıkışı):**
  - XL4016 5.0V çıkışı ➔ Katman 3 ESP32 `VIN` pini.
- **3.3V Lojik & Sensör Hattı (ESP32 Dahili LDO):**
  - ESP32 3.3V ➔ MPU-6050 `VCC`, TB6612 `VCC`, Manyetik Enkoder beslemeleri (ESP32 GPIO 34/35/36/39 pinleri 5V dayanımlı olmadığı için 3.3V zorunludur) ve TSOP2238 `VS` (pin 2; pin 3 GND, pin 1 OUT). 3.3 V uygunluğu alınan parçanın veri sayfası revizyonuyla doğrulanmalıdır.

### 4.2. TB6612 Taban Katmanı Kararı (EMI İzolasyonu)

- Motor sürücü (TB6612) Katman 3'ten Katman 1'e indirildi.
- **Kazanım:** Motorlara giden yüksek akımlı (12V, 2-3A) 20 kHz PWM hatları sadece **3 cm** boyunda kaldı. Yüksek akım hatları üst kata çıkmadığı için ESP32 ve MPU-6050 üzerindeki elektromanyetik parazit (EMI) sıfırlandı.

### 4.3. Batarya Tüketim Profili (3S 18650 Li-ion, 2000 mAh)

- Bekleme Akımı (Motorlar kapalı, ESP32 aktif): ~0.12 A
- Normal Denge Akımı (Ortalama seyir): ~0.85 A – 1.15 A (Ortalama 1.0 A)
- Dinamik Toparlanma / Ani İvme (Tepe akım): ~2.4 A – 3.2 A
- Kilitlenme (Stall eşiği): ~4.5 A – 5.0 A (3A sigorta ile korunur)
- **Çalışma Süresi:** Gerçek saha yükünde (`~1.0 A`) `2000 mAh / 1.0 A` = **yaklaşık 1.5 – 2.0 saat**; Webots düz zemin ideal modelinde (`estimate_battery_current`, ortalama `0.18–0.23 A`) yaklaşık `8.6 – 11.4 saat` teorik kestirim.

---

## 5. Kontrol & Gömülü Yazılım Mimarisi (Firmware)

### 5.1. Dinamik Model (Inverted Pendulum on Wheels)

- **Durum Değişkenleri:**
  - `theta`: Gövde eğim açısı (derece / radyan)
  - `theta_dot`: Gövde açısal hızı (derece/saniye)
  - `x`: Robot tekerlek konumu (metre, 4x 1320 PPR enkoderlerden entegre)
  - `v`: Robot tekerlek çizgisel hızı (metre/saniye)

### 5.2. Çift Döngülü Kaskad PID, 5-Durumlu LQI ve Opsiyonel DOB Kontrolü

- **İç ve Dış Döngü Seçenekleri (100 Hz / 10 ms):**
  - MPU-6050 verisi **2-durumlu `[pitch, gyro_bias]` Kalman filtresi** (`KF_Q_ANGLE = 5.4957e-7`, `KF_Q_BIAS = 2.7912e-8`, `KF_R_ACCEL = 0.001508`, `rate_ema_alpha = 0.9837`, üst tavanlı yenilik terimi `innov_term <= 25.0` — Optuna Trial #97) ile işlenir.
  - **Kaskad Gerilim PID (Varsayılan — v3.0 `1100 g / 2.5 cm` Trial #164 + `max_pitch_target = 0.040`):** `u_denge = Kp_theta * theta + Kd_theta * theta_dot`, `KP_VOLT = 25.4201`, `KD_VOLT = 0.9766`, `KV_VEL = 0.9957`, histerezisli konum/hız kaskadı (`KP_POS = 0.4300`, `KP_VEL_DRIVE = 0.9954`), yumuşak yeniden çıpalama (`HOLD_REANCHOR_VEL`) ve `pitch_trim` (`KI_VEL_TRIM = 0.0725`) ile çalışır.
  - **5-Durumlu Ayrık Zamanlı LQI (Trial #111):** `[pos_err, vel, theta_fwd, theta_dot_fwd, z_int]` tam durum geri beslemeli LQI kontrolcüsü (`lqi_k_x = 12.4370`, `lqi_k_v = 31.0978`, `lqi_k_theta = 26.3069`, `lqi_k_theta_dot = 0.9549`, `lqi_k_i = 5.8755`); canlı `[M]` tuşuyla `sync_from()` darbesiz geçiş sağlar.
  - **Opsiyonel Paylaşılan DOB (Optuna Trial #115 — Varsayılan Kapalı):** Temas noktası açısal-momentum gözlemleyicisi (`enable_dob = False`, `dob_omega = 0.3871`, `dob_q_omega = 2.5796`, `dob_max_slew_rad_s = 0.0075`, `dob_max_angle_rad = 0.0294`), canlı `[O]` tuşuyla her iki kontrolcü üzerinde darbesiz açılıp kapatılabilir (`wb_dob = 2.3879 -> 2.3420`).
  - **Enkoder Odometrisi & İleri Besleme:** 4x 1320 PPR enkoder verileriyle `%85` ters EMK ileri beslemesi ve denge öncelikli PI dönüş kontrolü uygulanır.

### 5.3. Kablosuz Haberleşme (ESP-NOW)

- Harici telsiz modülü (NRF24L01 / Bluetooth) yerine ESP32'nin yerel **ESP-NOW protokolü** kullanılır.
- 2.4 GHz doğrudan MAC adresi tabanlı paket iletimi.
- Gecikme süresi: **1 – 2 milisaniye** (Wi-Fi yönlendirici/router gerektirmez).
- Paket İçeriği (Eldiven ➔ Robot, `GlovePacket_t`): 6 `command_id` değeri (`0: STOP`, `1: FWD`, `2: REV`, `3: LEFT`, `4: RIGHT`, `5: HOMING`), `hand_pitch_deg`, `hand_roll_deg`, `checksum` (XOR) ve `sequence_num` alanları (`esp32/robot/include/robot_comm.h`).

---

## 6. Dizin Ağacı ve Dosya Yerleşimi

```text
self-balancing-robot/
├── .github/workflows/ci.yml              # Python 3.10-3.13 + Windows test, ruff ve PlatformIO CI matrisi
├── analysis/                             # Kontrol, telemetri ve Webots optimizasyon araçları
│   ├── README.md                         # Analiz ve doğrulama araçları kılavuzu
│   ├── optuna_registry.py                # 2 aşamalı Optuna SSOT kayıt defteri ve kanonik yol yöneticisi
│   ├── run_optuna_pipeline.py            # Ana 2 aşamalı Optuna orkestratörü (presweep -> webots)
│   ├── run_all_webots_optuna.py          # Kök tam-döngü Webots Optuna sarmalayıcısı
│   ├── thesis_style.py                   # Birleşik IEEE/tez 300 DPI grafik stili
│   ├── generate_diagrams.py              # Tez-tipi İngilizce SVG diyagram üreteci
│   ├── comparison/                       # Sistem dinamiği ve Webots doğrulama grafik motoru
│   │   ├── plot_tuned_system.py          # 300 DPI akademik Webots doğrulama grafikleri üreticisi
│   │   ├── plot_advanced_analysis.py       # Sim-to-Real (Fig 9), Bode/Kutup (Fig 10) ve Modül E (Fig 11) üreticisi
│   │   ├── plot_before_after.py          # Öncesi / sonrası karşılaştırma grafiği üreticisi
│   │   ├── plot_webots_optuna_before_after.py # Webots paralel Optuna Before/After + yakınsama panosu
│   │   └── plot_pid_vs_lqi.py            # Kaskad PID vs. 5-Durumlu LQI Webots kıyaslama grafiği
│   ├── controllers/                      # Kontrolcü tasarım ve optimizasyon araçları
│   │   ├── optuna_suite/                 # Modüler Optuna çekirdeği (scenarios, runtime_builders, scoring, webots_evaluator, runner)
│   │   ├── optimize_controllers.py       # Kalıcı <extern> paralel işçili Webots/Python Optuna CLI giriş noktası
│   │   ├── optuna_utils.py               # Boyuta ölçekli deneme bütçesi (30*d) ve startup deneme hesabı
│   │   ├── python_plant_sim.py           # Aşama 1 hızlı doğrusal-olmayan RK4 Python ikizi
│   │   ├── webots_optuna_runtime.py      # Kalıcı Webots <extern> oturum, SQLite WAL ve süreçler arası lock havuzu
│   │   ├── lqi/                          # DARE tabanlı 5-durumlu LQI sentezi (design_lqi.py, lqi_gains.json)
│   │   └── pid/                          # Webots simülasyon koşucusu (`simulation_runner.py`) ve referans PID JSON'ları
│   ├── figures/matlab/                   # 300 DPI MATLAB/Simulink figürleri (`matlab_fig1..9_*.png`)
│   ├── figures/python/                   # 300 DPI figürler (python_fig1-11, pid_vs_lqi, before_after, webots_optuna_*)
│   └── matlab/                           # SSOT MATLAB R2025b, Stateflow MIL, MPC, Simscape ve Kalman/DOB paketi
├── component_test/                       # ESP32 masaüstü (bench) bileşen doğrulama yazılımı
├── docs/                                 # Proje dokümantasyonu ve şartnameler
│   ├── README.md                         # Dokümantasyon dizin haritası
│   ├── specs/                            # Resmi şartname, takvim ve tanıtım PDF'leri
│   ├── reports/                          # FR-1558 yönetim planı ve proje raporları
│   ├── cad/                              # Lazer kesim DXF, teknik SVG ve A4 PDF şablonları (dekota_kesim_sablonu_1e1_A4.pdf, dekota_katman2_tek_1e1_A4.pdf)
│   ├── assets/                           # self_balancing_robot_architecture.svg, self_balancing_robot_flowchart.svg
│   ├── hardware_measurements.md          # Gerçek donanım masaüstü ölçüm ve montaj kaydı
│   ├── voltage_model.md                  # DC motor ve TB6612 gerilim/tork modeli varsayımları
│   └── pid_optimization.md               # Doğrudan Webots Optuna PID optimizasyon kılavuzu
├── esp32/                                # Gömülü yazılımlar (ESP32)
│   ├── build_firmware.py                 # Çapraz platform PlatformIO derleme/yükleme yardımcısı
│   ├── robot/                            # İki tekerlekli robot FreeRTOS / PID / LQI / DOB / WebPanel / WsBridge / IR Homing firmware'i
│   ├── station/                          # Şarj istasyonu çift hüzmeli 38 kHz IR verici (ESP32-C3 / DevKit)
│   └── glove/                            # Giyilebilir eldiven ESP-NOW verici taslağı (eldiven_verici/)
├── logs/                                 # Telemetri CSV, `logs/optuna/` ve test günlükleri
├── self_balancing_robot/                 # Bağımsız çekirdek robot yazılım paketi
│   ├── __init__.py                       # Paket dışa aktarımları
│   ├── _drive_base.py                    # Ortak odometri, kayan çıpa, hız-kapılı sürtünme ve yönelim tutmalı PI dönüş sınıfı
│   ├── config.py                         # SSOT merkezi konfigürasyon (CONFIG / RobotConfig)
│   ├── dc_motor_model.py                 # JGB37 armatür direnci, ters EMK, redüktör ve sürtünme modeli
│   ├── disturbance_observer.py           # Paylaşılan açısal-momentum Q-filtreli bozucu gözlemleyicisi
│   ├── hardware_plant.py                 # Donanım faz gecikmesi, dişli boşluğu, 1320 PPR ve pil çökmesi modeli
│   ├── ir_homing.py                      # 38 kHz IR verici, 2x TSOP2238 ve TCRT5000 yanaşma kontrolcüsü
│   ├── launcher.py                       # Kök çalıştırıcı CLI modülü
│   ├── lqi_controller.py                 # 5-durumlu ayrık zamanlı LQI (DARE) ve PI dönüş kontrolcüsü
│   ├── pid_controller.py                 # Gerilim tabanlı kaskad denge kontrolü ve PI dönüş kontrolcüsü
│   ├── sensor_fusion.py                  # 2-durumlu [pitch, gyro_bias] Kalman filtresi + kol telafisi
│   ├── telemetry.py                      # Zaman serisi CSV telemetri kaydedicisi
│   └── webots_env.py                     # Çapraz platform Webots/venv/`runtime.ini` çözümleyicisi
├── tests/                                # Kategorize testler (platform, control, optimization, webots)
├── webots/                               # Webots R2025a dijital ikiz ortamı
│   ├── worlds/self_balancing_robot.wbt   # Dijital ikiz simülasyon dünyası
│   └── controllers/                      # Webots adaptörleri (`webots_self_balancing_robot/` ve `ir_beacon/`)
├── main.bat                              # Windows kök başlatıcı betiği
├── robot_launcher.py                     # Python kök başlatıcı giriş noktası
├── pyproject.toml                        # Paket ve pytest yapılandırması
├── setup_env.bat                         # Windows Python sanal ortamı ve `.[all]` kurulumu
├── setup_env.sh                          # Linux/macOS Python sanal ortamı ve `.[all]` kurulumu
├── pyrightconfig.json                    # Pyright tip ve modül yolu yapılandırması
├── ruff.toml                             # Ruff lint yapılandırması
├── CITATION.cff                          # Akademik atıf üstverisi
├── CHANGELOG.md                          # Sürüm ve değişiklik geçmişi
├── AGENTS.md                             # Teknik hafıza ve mimari kararlar arşivi
├── README.md                             # Proje genel tanıtımı ve hızlı başlangıç kılavuzu
└── LICENSE                               # MIT
```

---

## 7. Webots Simülasyonu ve Gerilim Kontrolü

- **Simülasyon Dünyası:** [self_balancing_robot.wbt](file:///c:/YTU/self-balancing-robot/webots/worlds/self_balancing_robot.wbt)
- **Webots Adaptörü:** [webots_self_balancing_robot.py](file:///c:/YTU/self-balancing-robot/webots/controllers/webots_self_balancing_robot/webots_self_balancing_robot.py)
- **Çekirdek Paket (`self_balancing_robot`):**
  - Robot & Kontrolör Konfigürasyonu (SSOT): [config.py](file:///c:/YTU/self-balancing-robot/self_balancing_robot/config.py) (`CONFIG`, `RobotConfig`)
  - JGB37 & TB6612 Fiziksel Motor Modeli: [dc_motor_model.py](file:///c:/YTU/self-balancing-robot/self_balancing_robot/dc_motor_model.py) (`DCMotorModel`)
  - Gerilim Tabanlı Kaskad PID & PI Dönüş Kontrolcüsü: [pid_controller.py](file:///c:/YTU/self-balancing-robot/self_balancing_robot/pid_controller.py) (`PIDController`)
  - 5-Durumlu Ayrık Zamanlı LQI Kontrolcüsü: [lqi_controller.py](file:///c:/YTU/self-balancing-robot/self_balancing_robot/lqi_controller.py) (`LQIController`, `LQIGains`)
  - Paylaşılan Açısal-Momentum DOB: [disturbance_observer.py](file:///c:/YTU/self-balancing-robot/self_balancing_robot/disturbance_observer.py) (`DisturbanceObserver`)
  - Donanım Gecikme, Dişli Boşluğu & Pil Çökmesi Modeli: [hardware_plant.py](file:///c:/YTU/self-balancing-robot/self_balancing_robot/hardware_plant.py) (`HardwarePlantModel`)
  - 2-Durumlu Kalman Sensör Füzyonu: [sensor_fusion.py](file:///c:/YTU/self-balancing-robot/self_balancing_robot/sensor_fusion.py) (`SensorFusion`)
  - Zaman Serisi Telemetri Kaydedici: [telemetry.py](file:///c:/YTU/self-balancing-robot/self_balancing_robot/telemetry.py) (`TelemetryLogger`)
  - Sistem ve Durum Diyagramları: [self_balancing_robot_flowchart.svg](file:///c:/YTU/self-balancing-robot/docs/assets/self_balancing_robot_flowchart.svg), [self_balancing_robot_architecture.svg](file:///c:/YTU/self-balancing-robot/docs/assets/self_balancing_robot_architecture.svg)

### 7.1. Fiziksel ve Kinematik Modelleme

- **Koordinat Sistemi:** Webots ENU (+X Doğu/Sağ, +Y Kuzey/İleri, +Z Yukarı).
- **Şasi Ebatları:** 150 mm × 100 mm × 5 mm 4 katmanlı Dekota plaka.
- **Tekerlekler:** 85 mm çap (yarıçap R = 0.0425 m), 190 mm iz genişliği (35 mm tekerlek ile her yanda 2.5 mm açıklık), kauçuk zemin sürtünmesi (`coulombFriction 1.8`), tekerlek eklem viskoz sönümlemesi (`dampingConstant 0.001 N*m*s/rad`).
- **Taşıyıcı Kolonlar:** 4 adet M4 paslanmaz çelik tij (Ø4.0 mm tij / Ø4.4 mm delik, 122 mm boy, `X = +/- 67 mm, Y = +/- 42 mm`).
- **Kütle ve Ağırlık Merkezi:** `1100 g` ölçümlü tam donanım — gövde kütlesi `0.885 kg` (+ `0.025 kg` ilaç kutusu), tekerlekler `2x 0.095 kg` (toplam `1.100 kg`), toplam CoM mil ekseninden `2.5 cm` (`0.025 m`; Webots gövde `centerOfMass Z = 0.0272 m`, `i_body = 0.0021 kg*m^2`).
- **Bileşenler:** Taban katmanında TB6612FNG Pertinaks (`85 × 48 mm`, 3.3V/GND bara dahil), TCRT5000 (2.5 cm) ve JGB37 motorlar, Katman 2'de 3S 18650 Li-ion batarya + BMS (`70 × 75 mm`), XL4016 regülatör (`37 × 60 mm`), 2x WAGO 221-415 (`+12 V`/`Ana GND`), KCD11 switch ve 3A sigorta; Katman 3'te ESP32 Pertinaks (`70 × 35 mm`, 3.3V/GND header barası, üst WAGO kaldırıldı) ve tam geometrik merkezde 2x M3 vidalı MPU-6050 (X=0, Y=0); Katman 4'te 80 × 26 mm Aspirin ilaç kutusu kaseti ve durum LED'i. E-stop devrilme emniyet kesicisi 36.0 derecedir.

### 7.2. Kontrol ve Optimizasyon

- **İç ve Dış Döngü (100 Hz / 10 ms — v3.0 `1100 g / 2.5 cm` Webots Optuna Trial #164 + Füzyon Trial #97):** İç açı döngüsü 100 Hz PD ile gerilim üretir (`KP_VOLT = 25.4201`, `KD_VOLT = 0.9766`). Sürüşte hız hatası hedef eğime dönüştürülür (`KP_VEL_DRIVE = 0.9954`); duruşta yumuşak kayan çıpa konum orantılı kazancı (`KP_POS = 0.4300`), hız sönümleme (`KV_VEL = 0.9957`), dinamik hedef eğim tavanı (`max_pitch_target = 0.040 rad`) ve sürekli trim integrali (`KI_VEL_TRIM = 0.0725`) kullanılır.
- **5-Durumlu Ayrık Zamanlı LQI (Optuna Trial #111) ve Opsiyonel DOB (Trial #115):** [lqi_controller.py](file:///c:/YTU/self-balancing-robot/self_balancing_robot/lqi_controller.py) doğrudan Webots Optuna ile ayarlanan 5 durumlu katsayıları (`k_x = 12.4370`, `k_v = 31.0978`, `k_theta = 26.3069`, `k_theta_dot = 0.9549`, `k_i = 5.8755`, [lqi_gains.json](file:///c:/YTU/self-balancing-robot/analysis/controllers/lqi/lqi_gains.json) korunur) kullanır; canlı `[M]` tuşuyla PID ile darbesiz (`bumpless`) yer değiştirir. Paylaşılan açısal-momentum bozucu gözlemleyicisi ([disturbance_observer.py](file:///c:/YTU/self-balancing-robot/self_balancing_robot/disturbance_observer.py)) Trial #115 parametreleriyle (`omega = 0.3871`, `q_omega = 2.5796`, `max_slew_rad_s = 0.0075`, `max_angle_rad = 0.0294`) her iki kontrolcüye entegredir ve güvenlik için varsayılan olarak kapalıdır (`enable_dob = False`; canlı `[O]` ile açılıp kapatılır).
- **Motor Modeli ve İleri Besleme:** Gerilim komutu; hız-kapılı sürtünme telafisi (`stiction_tanh_gain = 1.5`) ve tekerlek başına yüzde 85 ters EMK ileri beslemesinden sonra 10-bit PWM (`max_pwm = 1023.0`) üzerinden [dc_motor_model.py](file:///c:/YTU/self-balancing-robot/self_balancing_robot/dc_motor_model.py) modeline uygulanır. Motor modeli armatür direnci, ters EMK, redüktör ve sürtünmeden fiziksel tork hesaplar; kaymayı Webots zemin teması çözer.
- **Denge Öncelikli PI Dönüş Kontrolü (Trial #38):** Sağ/sol dönüş, iki enkoderin yarı hız farkından PI geri beslemesiyle (`KP_TURN = 1.4081`, `KI_TURN = 11.0468`, `TURN_INTEGRAL_LIMIT = 2.60`, `MAX_TURN_VOLTS = 3.00 V`, `TURN_FRICTION_TANH_GAIN = 5.0335`, `TURN_DAMPING_KE_RATIO = 0.1812`) ve düz gidiş yönelim tutmayla (`kp_yaw_hold = 4.9710`) kontrol edilir. Gerilim doyumunda dengeye mutlak öncelik verilir. `TURN_SPEED = 1.2 rad/s` mevcut geometride yaklaşık 31 derece/saniye gövde dönüş hedefidir.
- **Doğrudan Paralel Webots Optimizasyonu:** Yeniden ayar yalnız doğrudan Webots ölçümleriyle yapılır: [run_optuna_pipeline.py](file:///c:/YTU/self-balancing-robot/analysis/run_optuna_pipeline.py) ve [optuna_registry.py](file:///c:/YTU/self-balancing-robot/analysis/optuna_registry.py) üzerinden alttan yukarı 2 aşamalı boru hattı (`STUDY_ORDER = ("fusion", "pid", "lqi", "dob", "turning", "homing")`; `fusion` varsayılan olarak ortak `PID+LQI` yani `base_controller = "both"` ile çalışır) yönetilir; [optimize_controllers.py](file:///c:/YTU/self-balancing-robot/analysis/controllers/optimize_controllers.py) (`--no-rendering`, 30 denemelik temiz işçi partisi `max_trials_per_worker_batch = 30`, `90 s` stall watchdog ve SQLite WAL) Optuna adaylarını (Webots `30 * d`, Python presweep `60 * d` deneme), [simulation_runner.py](file:///c:/YTU/self-balancing-robot/analysis/controllers/pid/simulation_runner.py) fizik koşularını ve puanlamayı yönetir. Mevcut kazançlar korunur; arama kaynak değerlerini otomatik değiştirmez.
- **Donanım Kalibrasyon Sınırları:** Gerçek donanım masaüstü ölçümleri [hardware_measurements.md](file:///c:/YTU/self-balancing-robot/docs/hardware_measurements.md) dosyasında kayıt altına alınmaktadır (tekerlek + kaplin `95 g`, 3S batarya + BMS `70 × 75 × 20 mm`, `R_ARMATURE = 4.2 Ohm`, MPU-6050/6500 `WHO_AM_I` + `1321.7 PPR` ve Aşama 2 TB6612/motor/enkoder masaüstü ölçümleri `DEADBAND_VOLTS = 0.628 V`, `KE_WHEEL = 0.3406`, `KT_MOTOR = KE_MOTOR = 0.01135`, motor asimetrisi `-0.86%`, dişli boşluğu `8.68 / 7.82 deg` tamamlanıp `config.py` ile `robot_config.h` içine işlendi; Bölüm 4 şasi montajı sonrası dinamik testler beklenmektedir). Henüz ölçülmemiş şasi-üstü sabitleri ölçülmüş veri saymayın.
- **Kayıtlar ve Belgeler:** Aktif 5-durumlu LQI katsayıları [lqi_gains.json](file:///c:/YTU/self-balancing-robot/analysis/controllers/lqi/lqi_gains.json) (`Trial #145`) içinde tutulur; [pid_candidate_params.json](file:///c:/YTU/self-balancing-robot/analysis/controllers/pid/pid_candidate_params.json) ve [pid_optuna_results.json](file:///c:/YTU/self-balancing-robot/analysis/controllers/pid/pid_optuna_results.json) tarihsel referans kayıtlarıdır, güncel canonical Optuna çıktıları ise `logs/optuna/canonical/` altındadır. Model varsayımları [voltage_model.md](file:///c:/YTU/self-balancing-robot/docs/voltage_model.md) ve optimizasyon yöntemi [pid_optimization.md](file:///c:/YTU/self-balancing-robot/docs/pid_optimization.md) belgelerindedir.
- **Teleoperasyon Tuşları:** W/S ileri/geri, A/D dönüş, Space frenleme, H otonom IR yanaşma, M canlı `PID <-> LQI` geçişi, O canlı `DOB` aç/kapa (varsayılan kapalı), P dış dürtme, R fizik ve kontrolcü sıfırlamasıdır. İtme sonrası eski konuma dönmek zorunlu değildir.

### IR Alıcı-Verici Donanım Kararı (2x TSOP2238 + TCRT5000 + Ortası Siyah Bölmeli 2x 38 kHz IR LED) ve Simülasyon Sınırı

- **Seçilen parçalar: Robotta 2x TSOP2238 (38 kHz, AGC2) + TCRT5000 (2.5 cm ön yakınlık, GPIO 13 DO aktif LOW; fiziksel tampon butonu yoktur) + İstasyonda Ortası Mat Siyah Bölmeli 2x 38 kHz IR LED.** CAD, mimari görseli, ESP32 firmware'i (`esp32/robot/`), kod ve belgelerde bu yapı esas alınır. TSOP38438 (AGC4) pin 2/3 sırası ve gövdesi farklı olduğundan doğrudan ikame değildir.
- **Çift Hüzmeli Optik Koridor (Dual-Beam Septum & 5-Bölge `corridor_bias`):** İstasyon üzerindeki 2 adet 38 kHz IR LED (`X = +/- 12 mm`, `Z = 168 mm` Katman 3 ile Katman 4 arasındaki açıklıkta), aralarındaki 28 mm mat siyah Dekota bölme (`DOCK_IR_SEPTUM`) ile fiziksel olarak ayrılır; Sol LED (`b"L"` / `%12.5` burst), Sağ LED (`b"R"` / `%27.5` burst) ile sürülür. Yalnızca donanım alıcı paketleri (`L`/`R`) ve sinyal şiddetinden 4-bit oy dengesi (`+/-0.65`, `+/-0.42`, `0.0` `corridor_bias`) ile S-eğrisi üretilir; son `5.5 cm` içinde paralel yakın-alan bükülmesini önlemek için düz kilit (`desired_turn = 0`) uygulanır ve Supervisor zemin gerçekliği kullanılmaz (`SCAN -> ALIGN -> APPROACH -> CREEP -> DOCK`).
- **Simülasyon sınırı:** Webots dünyasında `tcrt5000`, `tsop_left`, `tsop_right` ve istasyondaki çift IR verici (`ir_beacon`, kanal 1) etkinleştirilmiş olup `IRHomingController` 5 durumlu durum makinesiyle çalışır. Gerçek TSOP GPIO `CHANGE` darbe genişliği zamanlaması, TCRT5000 2.5 cm trimpot eşiği ve elektriksel şarj doğrulaması donanımda ayrıca sınanmalıdır.
- **CAD sınırı:** SVG alıcı daireleri yerleşim işaretidir. SVG ve DXF aynı milimetre geometrisinden üretilir. REFERENCE katmanı kesilmez; güncel tutucu/optik pencere imalatı için doğrulanmış değildir.

### 7.3. Doğrulama Testleri ve Pytest Entegrasyonu

- **Pytest Entegrasyonu:** Tüm simülasyon testleri pytest ortamına (`@pytest.mark.simulation` ve `has_webots()` kontrolü ile) bağlanmıştır. Webots kurulu sistemde `pytest -v` komutuyla **119 testin tamamı (113 simülasyon-dışı + 6 Webots simülasyon)** koşulabilir; CI ortamında veya hızlı çalıştırmada `pytest -m "not simulation"` ile 113 simülasyon-dışı test kısa sürede tamamlanır. Donanım faz gecikmesi (`5 ms` IMU DLPF+I2C), eyleyici gecikmesi (`3 ms`), `1.5 derece` dişli boşluğu, `1320 PPR` enkoder nicemlemesi ve `0.20 Ohm` 3S pil iç direnci çökmesi `HardwarePlantModel` ([hardware_plant.py](file:///c:/YTU/self-balancing-robot/self_balancing_robot/hardware_plant.py)) ile tüm simülasyon, Optuna ve doğrulama yollarında varsayılan ve birleşik olarak aktiftir (ESP32 tarafında paylaşılan [drive_base_helper.h](file:///c:/YTU/self-balancing-robot/esp32/robot/include/drive_base_helper.h) ve `robot_config.h` SSOT kazançları birebir eşzamanlıdır).
- **Pasif Kararsızlık & Statik Denge Testi ([test_simulation_pid.py](file:///c:/YTU/self-balancing-robot/tests/webots/test_simulation_pid.py)):** Şartname Madde 4.1 pasif kararsızlık ön-testi (0 V torkla devrilme < 5 s), 30 saniye statik denge, `+10/-10 derece` başlangıç eğiminden 10 s içinde toparlanma, 1.5 N / 80 ms itme ve ilaç kutusu güvenliği; devrilme veya emniyet ihlalinde erken çıkış yapılır.
- **Sürüş ve Duruş Testi ([test_simulation_pid_driving.py](file:///c:/YTU/self-balancing-robot/tests/webots/test_simulation_pid_driving.py)):** Simetrik ileri ve geri 0.8–1.2 m fiziksel mesafe, her duruş sonrasında 3 saniye sabit kalma ve ilaç kutusu güvenliği.
- **Dönüş Testi ([test_simulation_pid_turning.py](file:///c:/YTU/self-balancing-robot/tests/webots/test_simulation_pid_turning.py)):** İki gürültü tohumunda (42, 142) `< 2 s` tepki ile yerinde ~90 derece (`70-115 derece`) iki yönlü dönüş, duruş, kutu güvenliği ve tekerlek kayması.
- **5-Durumlu LQI ve Canlı Geçiş Testi ([test_simulation_lqi.py](file:///c:/YTU/self-balancing-robot/tests/webots/test_simulation_lqi.py)):** `ROBOT_CONTROLLER=lqi` başlatma, 1.5 N itme sönümleme ve `[M]` tuşuyla `LQI <-> PID` darbesiz geçiş doğrulaması.
- **IR Alıcı-Verici İstasyona Yanaşma Testi ([test_simulation_ir_homing.py](file:///c:/YTU/self-balancing-robot/tests/webots/test_simulation_ir_homing.py)):** 30 cm yaklaşma konisi içinden 3 başlangıçla (sol çapraz, sağ sınır, `+55 derece` emniyet marjı `"-0.14,1.14,0.96"`) Optuna Trial #19 + `1100 g` uyarlamalı kazançlarıyla (`kp_ir_turn = 7.0622`, `kp_bearing_turn = 4.1886`, `cruise_speed_mps = 0.1029`, `creep_speed_mps = 0.0700`, `max_homing_turn_rate = 1.5643`, `dock_align_tolerance_rad = 0.0539`) çarpışmasız yanaşma (`max_front_y <= 1.448 m`, huni içi `|X| <= 1.40 cm`, son `|Yaw| <= 6.0 derece`).
- **Birim Testleri:** [test_config_consistency.py](file:///c:/YTU/self-balancing-robot/tests/platform/test_config_consistency.py), [test_chassis_geometry.py](file:///c:/YTU/self-balancing-robot/tests/platform/test_chassis_geometry.py), [test_mode_hud.py](file:///c:/YTU/self-balancing-robot/tests/webots/test_mode_hud.py), [test_portability.py](file:///c:/YTU/self-balancing-robot/tests/platform/test_portability.py), [test_launcher_and_telemetry.py](file:///c:/YTU/self-balancing-robot/tests/platform/test_launcher_and_telemetry.py), [test_webots_controllers.py](file:///c:/YTU/self-balancing-robot/tests/webots/test_webots_controllers.py), [test_dc_motor_model.py](file:///c:/YTU/self-balancing-robot/tests/control/test_dc_motor_model.py), [test_sensor_fusion.py](file:///c:/YTU/self-balancing-robot/tests/control/test_sensor_fusion.py), [test_pid_controller.py](file:///c:/YTU/self-balancing-robot/tests/control/test_pid_controller.py), [test_lqi_controller.py](file:///c:/YTU/self-balancing-robot/tests/control/test_lqi_controller.py), [test_disturbance_observer.py](file:///c:/YTU/self-balancing-robot/tests/control/test_disturbance_observer.py), [test_hardware_plant.py](file:///c:/YTU/self-balancing-robot/tests/control/test_hardware_plant.py), [test_cpp_python_parity.py](file:///c:/YTU/self-balancing-robot/tests/control/test_cpp_python_parity.py), [test_ir_homing.py](file:///c:/YTU/self-balancing-robot/tests/control/test_ir_homing.py), [test_pid_optimizer.py](file:///c:/YTU/self-balancing-robot/tests/optimization/test_pid_optimizer.py), [test_two_stage_pipeline.py](file:///c:/YTU/self-balancing-robot/tests/optimization/test_two_stage_pipeline.py) ve [test_unified_optimizer.py](file:///c:/YTU/self-balancing-robot/tests/optimization/test_unified_optimizer.py).
- **SSOT MATLAB R2025b & Simulink/Stateflow/MPC/Simscape Doğrulama Paketi ([analysis/matlab/](file:///c:/YTU/self-balancing-robot/analysis/matlab/README.md)):** [export_ssot_params.py](file:///c:/YTU/self-balancing-robot/analysis/matlab/export_ssot_params.py) tüm `CONFIG` ve `PlantParameters` sabitlerini `ssot_params.json` dosyasına aktarır (`v2.3` senkronlu); [load_ssot_params.m](file:///c:/YTU/self-balancing-robot/analysis/matlab/load_ssot_params.m) `odometry_vel_alpha = 0.10` dış hız filtresi dahil `A_c/B_c/A_d/B_d` matrislerini `2.842e-14` eşleşme hassasiyetiyle doğrular. [run_all_matlab_analysis.m](file:///c:/YTU/self-balancing-robot/analysis/matlab/run_all_matlab_analysis.m) 9 adet 300 DPI figür (`matlab_fig1..9`), `robot_mil_stateflow.slx` (`4/4` Stateflow MIL güvenlik testi geçti), `robot_simscape_multibody.slx` (Euler-Lagrange farkı `0.1106 N` / `0.0054 N*m`, `12 V` durma torku `9.5x`, `3 A` sigorta `5.6x`), 27-köşeli gürbüzlük (`0/27` kararsız köşe; `PID PM = 31.50 deg`, `Disk PM = 16.14 deg`, `robstab mu = 1.534`; `LQI PM = 47.23 deg`, `Disk PM = 27.80 deg`, `robstab mu = 3.180`; `+/- 36 deg` RoA `%98.3`) ve kısıtlı MPC (`0.295 ms/adım` vs. `LQI 0.006 ms/adım`) kıyaslamasını [matlab_verification_summary.json](file:///c:/YTU/self-balancing-robot/analysis/matlab/matlab_verification_summary.json) içine kaydeder (özet ve `matlab_fig1..9` son tam MATLAB R2025b koşumunu yansıtır).
- **Telemetri ve Kutu Denetimi:** Eğim telemetrisinde `pitch_deg` gerçek fizik açısı, `pitch_est_deg` 2-durumlu Kalman filtresi kestirimidir. Gerilim komut sütunları volt birimindedir (`cmd_left_volts`, `cmd_right_volts`). Kutu güvenliği robotun yerel ekseninde denetlenir. Eşzamanlı sürüş/dönüş ve gerçek donanım bu testlerle doğrulanmış sayılmaz.

---

## Release ve Repo Standartları (YTÜ Repo Serisi)

- **Sürüm Formatı:** Tüm projelerde yeni sürümler için sürüm numarası 2 haneli `X.Y` olarak tutulur (etiket: `vX.Y`; `v2.3+` sürümlerinde 3 haneli `X.Y.Z` kullanılmaz).
- **Git Etiket ve Release Commit Kuralı:**
  - Etiketler daima annotated olarak oluşturulur: `git tag -a vX.Y -m "Release vX.Y: ..."`.
  - Release commit mesajı standardı: `chore(release): bump vX.Y and sync release metadata`.
- **Eşzamanlı Güncellenecek Dosyalar:** Her sürümde `pyproject.toml` (`version = "X.Y"`), `self_balancing_robot/__init__.py` (`__version__ = "X.Y"`), `CITATION.cff` (`version: X.Y` ve `date-released`), `CHANGELOG.md` (`## [X.Y] - YYYY-MM-DD`; tarihsel `<= 2.2.0` girişleri özgün `X.Y.Z` başlıklarını korur) ve `README.md` release rozeti (`Pre-release` için turuncu `#f59e0b`, `Production` için yeşil) birlikte senkronize edilir.
- **Ortak Grafik, Diyagram ve Yardımcı Yerleşimi:**
  - Çekirdek ortam çözümleyici (`webots_env.py`) ana çekirdek paket içinde (`self_balancing_robot/webots_env.py`) tutulur.
  - Test yardımcıları kuralı: Pytest fixture'lar için `conftest.py`, açıkça import edilen yardımcılar için `_helpers.py` (`tests/webots/_helpers.py`) kullanılır.
  - Python 300 DPI tez stili: `analysis/thesis_style.py`
  - İngilizce SVG mimari/akış diyagram üreteci: `analysis/generate_diagrams.py`
  - MATLAB R2025b ortak grafik yardımcıları (`analysis/matlab/`): `apply_thesis_theme.m`, `create_thesis_figure.m`, `save_thesis_figure.m` ve toplu yürütücü `run_all_matlab_analysis.m`.
