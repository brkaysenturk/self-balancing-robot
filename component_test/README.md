# Donanım Bileşen Testi (`component_test/`)

Bu klasör, **ESP32 DevKit V1 + MPU-6050 + TB6612FNG + JGB37 Motorlar (ve Enkoderler)** için güvenli masaüstü (bench) doğrulama yazılımını içerir.

## Pin Bağlantıları (Ana Firmware ile Birebir Aynı)

| Bileşen | Pin | ESP32 GPIO | Not |
| :--- | :--- | :--- | :--- |
| **MPU-6050** | SDA / SCL | GPIO 21 / 22 | 3.3 V besleme, ortak GND |
| **TB6612FNG** | STBY | GPIO 4 | Başlangıçta LOW (güvenli) |
| **TB6612FNG** | VCC | **3.3 V** | Lojik besleme (5 V bağlamayın) |
| **TB6612FNG** | VM | 12 V | Motor gücü, ortak GND |
| **Sol Motor** | PWMA / AIN1 / AIN2 | GPIO 25 / 26 / 27 | Kanal 0, 20 kHz PWM |
| **Sağ Motor** | PWMB / BIN1 / BIN2 | GPIO 14 / 16 / 17 | Kanal 1, 20 kHz PWM |
| **Sol Enkoder** | A / B | GPIO 34 / 35 | **3.3 V** besleme |
| **Sağ Enkoder** | A / B | GPIO 36 / 39 | **3.3 V** besleme |
| **Durum LED** | LED | GPIO 2 | Dahili mavi LED |

## Seri Port Komutları (115200 baud)

- `i` : IMU canlı izleme (Pitch, Roll, Gyro, Accel)
- `c` : IMU jiroskop sıfır kalibrasyonu (sensör sabitken)
- `k` : I2C veri yolunu yeniden tara ve MPU-6050'yi başlat
- `1` / `2` : Sol motor İLERİ / GERİ
- `3` / `4` : Sağ motor İLERİ / GERİ
- `5` / `6` : İki motor İLERİ / GERİ
- `e` : Enkoder canlı tick ve yön izleme
- `b` : IMU -> Motor denge tepki modu (tekerlekler havada, +/- 36 derece E-Stop)
- `f` : `b` modu motor tepki yönünü ters çevir (+1 / -1)
- `+` / `-` : Test PWM gücünü artır / azalt (varsayılan 90/255)
- `Space` veya `s` : Tüm motorları durdur (`STBY = LOW`)
- `m` : Menüyü yazdır

## Derleme ve Yükleme (PlatformIO)

En kolay yöntem olarak [run_test.bat](file:///c:/YTU/self-balancing-robot/component_test/run_test.bat) dosyasına çift tıklayıp menüden yükleme ve seri monitörü tek tıkla başlatabilirsiniz.

Komut satırından manuel çalıştırmak için:

```bash
cd component_test
python -m platformio run -t upload
python -m platformio device monitor -b 115200
```
