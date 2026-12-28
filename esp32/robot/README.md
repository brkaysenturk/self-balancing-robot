# ESP32 Gerçek Zamanlı Denge Robotu Gömülü Yazılımı (`esp32/robot/`)

Bu dizin, Yıldız Teknik Üniversitesi ÇDTP İki Tekerlekli Hasta Destek ve İlaç Taşıma Denge Robotunun **ESP32 DevKit V1** üzerinde çalışan, FreeRTOS tabanlı gerçek zamanlı gömülü kontrol yazılımını içerir.

Simülasyonda ([Webots R2025a](../../webots/worlds/self_balancing_robot.wbt)) `1100 g / 2.5 cm` donanım-sadakatli plant üzerinde doğrulanan v3.0 kaskad PID (`25.4201 / 0.9766`, Trial #164), 5-durumlu ayrık zamanlı LQI (Optuna Trial #111), opsiyonel paylaşılan açısal-momentum bozucu gözlemleyicisi (`DOB` Trial #115, varsayılan kapalı), 2-durumlu Kalman eğim kestirimi (Trial #97, üst tavanlı yenilik terimi), diferansiyel dönüş (Trial #38), motor ters EMK ileri beslemesi (masaüstü ölçümlü `KE_MOTOR = 0.01135`, `DEADBAND_VOLTS = 0.628 V`), batarya gerilim ölçümü (`VBAT_ADC`), Wi-Fi WebPanel/WsBridge arayüzü ve çift-darbe (`2x600 us @ 1.2 / 2.4 ms`) 38 kHz IR yanaşma + `TCRT5000` (2.5 cm) algoritmaları bu yazılımda C/C++ donanım koduna dönüştürülmüştür. Tüm kazançlar Python `config.py` (SSOT) ile [robot_config.h](include/robot_config.h) arasında birebir eşzamanlıdır.

---

## 1. Mimari ve FreeRTOS Çift Çekirdek Dağılımı

ESP32'nin çift çekirdekli (Dual-Core Xtensa LX6) mimarisi tam kapasiteyle kullanılır:

```text
       ESP32 CORE 1 (En Yüksek Öncelik - 100 Hz / 10 ms Katı Deterministik)
  +-------------------------------------------------------------------------+
  |  1. MPU-6050 I2C Burst Okuma (400 kHz, < 0.4 ms)                        |
  |  2. 2-Durumlu [pitch, gyro_bias] Kalman Füzyonu + Kol İvmesi Düzeltmesi |
  |  3. 4x Quadrature Enkoder Odometrisi (1320 PPR, M/T Düşük Hız Kestirimi)|
  |  4. 36.0 Derece Devrilme Kilitlemeli (Latching) E-Stop Denetimi         |
  |  5. Canlı Seçilebilir v3.0 Kaskad PID (#164) veya 5-Durumlu LQI (#111)    |
  |  6. Opsiyonel Açısal-Momentum DOB (Varsayılan Kapalı, [O] Tuşu)         |
  |  7. Ters EMK İleri Beslemesi (%85) ve Kalkış Sürtünme Telafisi           |
  |  8. TB6612FNG 20 kHz Donanımsal LEDC PWM Çıkışı (v2 / v3 API Uyumlu)    |
  +-------------------------------------------------------------------------+

       ESP32 CORE 0 (Düşük Öncelik - 20 Hz / 50 ms İletişim ve Telemetri)
  +-------------------------------------------------------------------------+
  |  1. USB Seri Port Klavye Dinleyici (W/S/A/D/Space/H/M/O/R/E/T)          |
  |  2. Wi-Fi SoftAP/STA WebPanel (HTTP :80, NVS, 50 Hz RAM CSV Telemetri)  |
  |  3. WebSocket Telemetri ve Kontrol Köprüsü (WsBridge, Port 81)          |
  |  4. ESP-NOW Doğrulamalı Paket Alıcısı (XOR Checksum + Sıra Tekilleyici) |
  |  5. Batarya Gerilim Okuma (VBAT ADC), Durum / Şarj LED'i & CSV Yayını   |
  +-------------------------------------------------------------------------+
```

---

## 2. Dizin Yapısı ve Modüller

```text
esp32/robot/
├── include/
│   ├── robot_config.h        # SSOT: Pinler, 4x PPR (1320), PID/LQI/DOB/Kalman/IR sabitleri
│   ├── types.h               # Durum makineleri, CTRL_PID/CTRL_LQI, XOR paketleri ve telemetri
│   ├── sensor_fusion.h       # 2-durumlu [pitch, gyro_bias] Kalman filtresi başlığı
│   ├── mpu6050_driver.h      # 400 kHz donanımsal I2C MPU-6050 sürücüsü
│   ├── motor_driver.h        # TB6612FNG 20 kHz LEDC PWM motor sürücüsü
│   ├── encoder_reader.h      # JGB37 4x quadrature kesme (M/T hız) ve odometri başlığı
│   ├── drive_base_helper.h   # Ortak sürüş tabanı, kayan çıpa ve Back-EMF headroom yardımcıları
│   ├── disturbance_observer.h# Paylaşılan açısal-momentum DOB (Trial #115, varsayılan kapalı)
│   ├── pid_controller.h      # Kaskad PID (v3.0 SSOT), pitch trim histerezisi ve LQI handoff
│   ├── lqi_controller.h      # 5-durumlu ayrık LQI (Trial #111) ve PID handoff kontrolcüsü
│   ├── ir_homing.h           # Modül C: 38 kHz TSOP2238 + TCRT5000 (2.5 cm) IR yanaşma
│   ├── robot_comm.h          # Seri port klavye ([M]/[O] dahil), Wi-Fi ve ESP-NOW köprüsü
│   ├── web_panel.h           # HTTP :80 kontrol paneli, NVS kazanç kaydı ve 50 Hz RAM CSV
│   ├── ws_bridge.h           # WebSocket :81 telemetri ve teleoperasyon köprüsü
│   └── wifi_secrets.example.h# Yerel Wi-Fi STA şablonu (wifi_secrets.h gitignored)
├── src/
│   ├── sensor_fusion.cpp     # 2-durumlu Kalman + ivmeölçer kol kompanzasyonu
│   ├── mpu6050_driver.cpp    # 14-byte burst read ve jiroskop kalibrasyonu
│   ├── motor_driver.cpp      # TB6612FNG yön ve v2/v3 LEDC PWM üretimi
│   ├── encoder_reader.cpp    # 4x CHANGE IRAM kesmeleri ve M/T tekerlek hız hesabı
│   ├── disturbance_observer.cpp # Q-filtreli slew-rate sınırlı momentum DOB uygulaması
│   ├── pid_controller.cpp    # Gerilim kaskad PID, pitch_trim, DOB ve ters EMK
│   ├── lqi_controller.cpp    # 5-durumlu tam durum geri beslemeli LQI ve PI dönüş
│   ├── ir_homing.cpp         # Çift-darbe (2x600 us) CHANGE ISR + otomatik homing + TCRT5000 kilidi
│   ├── robot_comm.cpp        # Komut rampalama, portMUX kilidi ve telemetri formatlayıcı
│   ├── web_panel.cpp         # SoftAP/STA web arayüzü, canlı PID/LQI ayarı ve CSV indirme
│   ├── ws_bridge.cpp         # JSON ping/tel/cmd WebSocket işleyicisi
│   └── main.cpp              # FreeRTOS görevleri, manyetik dock motor kesici ve güvenli setup()
├── platformio.ini            # PlatformIO derleme ve yükleme yapılandırması
└── README.md                 # Bu kılavuz ve test dokümanı
```

Kardeş firmware dizinleri:
- `esp32/station/`: Şarj istasyonu çift hüzmeli 38 kHz IR verici (`ESP32-C3 SuperMini` varsayılan, `ESP32 DevKit V1` alternatif; `2x600 us @ 1.2 / 2.4 ms`).
- `esp32/glove/eldiven_verici/`: Giyilebilir eldiven ESP-NOW verici taslağı (`GlovePacket_t`, 20 Hz, `eldiven_verici.ino`).

---

## 3. Donanım ve Pin Bağlantı Haritası (ESP32 DevKit V1 - Shield'sız)

| Modül / Parça | ESP32 Pini | Pin Türü | İşlevi |
| :--- | :--- | :--- | :--- |
| **MPU-6050 SDA** | GPIO 21 | I2C Data | 400 kHz Fast-Mode I2C veri hattı |
| **MPU-6050 SCL** | GPIO 22 | I2C Clock | 400 kHz Fast-Mode I2C saat hattı |
| **TB6612 STBY** | GPIO 25 | Çıkış | Sürücü aktif (HIGH) / Acil kapatma (LOW) |
| **Sol Motor PWM** | GPIO 4 | LEDC PWM | Sol tekerlek 20 kHz donanımsal PWM (Kanal 0) |
| **Sol Motor AIN1**| GPIO 26 | Çıkış | Sol motor yön pini 1 |
| **Sol Motor AIN2**| GPIO 27 | Çıkış | Sol motor yön pini 2 |
| **Sağ Motor PWM** | GPIO 14 | LEDC PWM | Sağ tekerlek 20 kHz donanımsal PWM (Kanal 1) |
| **Sağ Motor BIN1**| GPIO 16 | Çıkış | Sağ motor yön pini 1 (RX2) |
| **Sağ Motor BIN2**| GPIO 17 | Çıkış | Sağ motor yön pini 2 (TX2) |
| **Sol Enkoder A** | GPIO 34 | Giriş / Kesme | Sol tekerlek Faz A (4x Quadrature CHANGE) |
| **Sol Enkoder B** | GPIO 35 | Giriş / Kesme | Sol tekerlek Faz B (4x Quadrature CHANGE) |
| **Sağ Enkoder A** | GPIO 36 | Giriş / Kesme | Sağ tekerlek Faz A (VP, 4x Quadrature CHANGE) |
| **Sağ Enkoder B** | GPIO 39 | Giriş / Kesme | Sağ tekerlek Faz B (VN, 4x Quadrature CHANGE) |
| **Sol TSOP2238**  | GPIO 18 | Giriş (Pullup)| Sol 38 kHz IR alıcı (CHANGE çift-darbe çözme) |
| **Sağ TSOP2238**  | GPIO 33 | Giriş (Pullup)| Sağ 38 kHz IR alıcı (CHANGE çift-darbe çözme) |
| **Batarya Voltaj ADC (VBAT)** | GPIO 32 | Giriş (ADC1_CH4) | 3S Li-ion gerilim bölücü ölçümü (`VBAT_DIVIDER_RATIO = 5.68`) |
| **TCRT5000 Yakınlık** | GPIO 13 | Giriş (Pullup) | Ön alt 2.5 cm IR yakınlık (DO Aktif LOW; tampon butonu yok) |
| **Şarj Temas Algılama (Opsiyonel)** | GPIO 19 | Giriş (Pulldown) | `ENABLE_CHG_DETECT_PIN=1` olduğunda şarj pedi HIGH algılama |
| **Durum LED'i**   | GPIO 2 | Çıkış | Katman 4 şarj / durum gösterge LED'i |

---

## 4. Şasisiz Masaüstü (Bench) Test Kılavuzu

Fiziksel gövde henüz toplanmamış olsa dahi sistemin yüzde 80'i masada doğrulanabilir:

### Test 1: MPU-6050 ve Eğim Filtresi Doğrulaması
1. ESP32'yi USB ile bilgisayara bağlayın.
2. MPU-6050'yi breadboard üzerinde GPIO 21 (SDA) ve GPIO 22 (SCL) pinlerine bağlayın.
3. Seri port monitörünü (115200 baud) açın.
4. Başlangıçta robotun jiroskop ofsetini kalibre ettiğini görün (`GYRO_CALIBRATION_SAMPLES: 300`).
5. Sensörü elinizle öne ve arkaya eğdiğinizde seri ekrandaki `Egim: +X.XX deg` değerinin gecikmesiz ve gürültüsüz aktığını doğrulayın.
6. `T` tuşuna basarak Arduino Serial Plotter formatına geçip eğim grafiğini görsel olarak izleyin.

### Test 2: 36.0 Derece Kilitlemeli (Latching) Devrilme E-Stop Testi
1. MPU-6050'yi elinizle 36 dereceden fazla yatırın.
2. Seri ekranda modun derhal `ESTOP_FALL` durumuna kilitlendiğini (düzeltilse bile motorların kapalı kaldığını) ve durum LED'inin hızlıca (5 Hz) yanıp söndüğünü görün.
3. Yalnızca `R` tuşuna basarak kilidi çözün ve sistemi sıfırlayın.

### Test 3: Bilgisayar Klavye Komut Köprüsü Testi
Eldivene ihtiyaç duymadan USB seri terminal üzerinden aşağıdaki tuşlarla sürüşü doğrulayın:
- `W`: İleri sürüş emri (`+0.20 m/s`). Hedef eğimin öne doğru küçük ve pozitif bir açı ürettiğini (`Hedef: +1.4 derece` / `+0.025 rad`) gözlemleyin.
- `S`: Geri sürüş emri (`-0.20 m/s`).
- `A` / `D`: Sola / sağa dönüş emri (`+/- 1.20 rad/s`).
- `Boşluk (Space)`: Dinamik fren ve durulan noktada konum kilitleme.
- `H`: Otonom 38 kHz IR istasyon yanaşma modunu tetikleme.
- `M`: Aktif denge kontrolcüsünü canlı olarak değiştir (`PID <-> 5-Durumlu LQI`, darbesiz geçiş).
- `O`: Açısal-momentum Bozucu Gözlemleyicisini (`DOB`) canlı aç/kapat (varsayılan: kapalı).

### Test 4: Motor ve Enkoder Yön Doğrulaması
1. TB6612 motor sürücüsünü ve motorları bağlayın.
2. 12V 3A adaptör ile TB6612 `VM` hattını besleyin.
3. MPU-6050'yi öne eğdiğinizde her iki tekerleğin de ileriye doğru dönerek düşmeyi engellemeye çalıştığını gözünüzle teyit edin.
4. Tekerlekleri elinizle ileri çevirdiğinizde enkoder `Pos` değerinin 1320 PPR (4x quadrature) çözünürlükle pozitif yönde arttığını teyit edin.

---

## 5. Derleme ve Yükleme

### Çapraz Platform Yardımcı Betik (`esp32/build_firmware.py`)
```bash
python -B esp32/build_firmware.py --target robot --action build
python -B esp32/build_firmware.py --target station --action build
python -B esp32/build_firmware.py --target all --action build
python -B esp32/build_firmware.py --target robot --action upload-monitor
```

### PlatformIO (Doğrudan)
```bash
cd esp32/robot
pio run -t upload
pio device monitor -b 115200
```

