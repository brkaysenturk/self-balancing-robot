# Donanım Bileşen Testi (`component_test/`)

Bu klasör, **ESP32 DevKit V1 + MPU-6050 + TB6612FNG + JGB37 Motorlar (ve 4x Kuadratür Enkoderler)** için güvenli masaüstü (bench) doğrulama ve otomatik parametre ölçüm yazılımını içerir.

## Pin Bağlantıları (Ana Firmware ile Birebir Aynı)

| Bileşen | Pin | ESP32 GPIO | Not |
| :--- | :--- | :--- | :--- |
| **MPU-6050** | SDA / SCL | GPIO 21 / 22 | 3.3 V besleme, ortak GND |
| **TB6612FNG** | STBY | GPIO 4 | Başlangıçta LOW (güvenli, `10 kOhm` pull-down önerilir) |
| **TB6612FNG** | VCC | **3.3 V** | Lojik besleme (5 V bağlamayın) |
| **TB6612FNG** | VM | 12 V | Motor gücü, ortak GND |
| **Sol Motor** | PWMA / AIN1 / AIN2 | GPIO 25 / 26 / 27 | Kanal 0, 20 kHz PWM |
| **Sağ Motor** | PWMB / BIN1 / BIN2 | GPIO 14 / 16 / 17 | Kanal 1, 20 kHz PWM |
| **Sol Enkoder** | A / B | GPIO 34 / 35 | **3.3 V** besleme, 4x kuadratür (`1320` tik/tur) |
| **Sağ Enkoder** | A / B | GPIO 36 / 39 | **3.3 V** besleme, 4x kuadratür (`1320` tik/tur) |
| **Durum LED** | LED | GPIO 2 | Dahili mavi LED |

## Seri Port Komutları (115200 baud)

### IMU & Enkoder

- `i` : IMU canlı izleme (Pitch, Roll, Gyro, Accel)
- `c` : IMU jiroskop sıfır kalibrasyonu (sensör sabitken)
- `k` : I2C veri yolunu yeniden tara ve MPU-6050'yi başlat
- `n` : Sabit IMU gürültü (`gyro_noise_std`, `accel_noise_std`) ve yatay ofset ölçümü (`3.0 sn`)
- `v` : Motorlar dönerken titreşimli IMU gürültü ölçümü (`2.5 sn`, tekerlekler havada)
- `e` : Enkoder canlı 4x tick ve tur izleme (`1320` tik/tur)
- `z` : Enkoder sayaçlarını sıfırla
- `p` : Enkoder PPR hesaplayıcı (`1 / 5 / 10` tur döndürdükten sonra gerçek PPR değerini yazdırır)

### Manuel Motor & Denge Tepki Testleri

- `1` / `2` : Sol motor İLERİ / GERİ (`4 sn` otomatik duruş)
- `3` / `4` : Sağ motor İLERİ / GERİ (`4 sn` otomatik duruş)
- `5` / `6` : Her iki motor İLERİ / GERİ (`4 sn` sonunda `w_L`, `w_R` ve `%` fark özeti)
- `b` : IMU -> Motor denge tepki modu (tekerlekler havada, +/- 36 derece E-Stop)
- `f` : `b` modu motor tepki yönünü ters çevir (`+1` / `-1`)
- `+` / `-` : Test PWM gücünü `+/- 40` artır / azalt (varsayılan `360/1023`, aralık `20–880`)
- `[` / `]` : İnce Test PWM ayarı (`-/+ 10` PWM)

### Otomatik Parametre Tanımlama

- `d` : Otomatik kalkış ölü bölgesi (`DEADBAND_VOLTS`) ölçümü (Sol/Sağ ileri-geri sırayla rampa)
- `w` : 2-noktalı hız (`PWM=350` ve `600`), gerçek `KE_WHEEL`, `V_drop` ve `motor_asymmetry` testi (havada)
- `g` / `h` : Sol / Sağ redüktör dişli boşluğu (`gearbox_backlash_deg`) ölçümü (çıkış milini elle sabit tutarken)
- `t` : Motor basamak tepkisi testi (`0 -> 550 PWM`, ilk hareket gecikmesi ve `%63.2` zaman sabiti `tau`)
- `r` : Ölçülen tüm parametrelerin toplu `robot_config.h` / `config.py` özet raporu
- `Space` veya `s` : Tüm testleri ve motorları acil durdur (`STBY = LOW`)
- `m` : Menüyü yazdır

## Önerilen Masaüstü Test Sırası

1. **Aşama 1 (Sadece ESP32 + MPU-6050):** `k` -> `c` -> `i` (öne eğince `Pitch` pozitif artmalı) -> `n` (sabit gürültü kaydı).
2. **Aşama 2 (TB6612 + Motorlar + Enkoderler, tekerlekler havada):** `z` -> `e` ile elle tur çevirip `p` (PPR & enkoder yönü) -> `1`/`3` (motor yönü) -> `d` (deadband) -> `w` (`KE_WHEEL` & asimetri) -> `g`/`h` (dişli boşluğu) -> `t` (basamak tepkisi) -> `v` (titreşim gürültüsü) -> `b` (IMU denge tepkisi).
3. **Özet Çıktı:** Test sonunda `r` komutunu çalıştırıp çıkan tabloyu kopyalayın.

## Derleme ve Yükleme (PlatformIO)

En kolay yöntem olarak Windows'ta [run_test.bat](run_test.bat) dosyasına çift tıklayıp menüden yükleme ve seri monitörü tek tıkla başlatabilirsiniz.

Çapraz platform (Windows / Linux / macOS) derleme ve yükleme için kök dizinden:

```bash
python -B esp32/build_firmware.py --target component_test --action upload-monitor
```

Veya `component_test/` içinden doğrudan PlatformIO ile:

```bash
cd component_test
python -m platformio run -t upload
python -m platformio device monitor -b 115200
```
