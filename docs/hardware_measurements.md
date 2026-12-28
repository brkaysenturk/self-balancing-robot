# Gerçek Donanım Masaüstü (Bench) Ölçüm ve Montaj Kaydı

Bu dosya, fiziksel donanım parçalarının gerçek ölçümlerini ve montaj yönlerini kalıcı olarak saklar. Tüm bileşen testleri tamamlandığında bu veriler `esp32/robot/include/robot_config.h`, `self_balancing_robot/config.py` ve `analysis/controllers/lqi/design_lqi.py` dosyalarına işlenecektir.

---

## 1. Mekanik ve Güç Parçaları (Ölçüldü)

| Parametre | Ölçülen Değer | Mevcut Kod Tahmini | Not |
| :--- | :--- | :--- | :--- |
| Tekerlek çapı (`WHEEL_RADIUS_M`) | `85 mm` (`0.0425 m`) | `0.0425 m` | Birebir doğrulandı |
| Tekerlek kütlesi (vida dahil, kaplinsiz) | `75 g` | `70 g` | Mutfak terazisi |
| Pirinç kaplin kütlesi (tek) | `20 g` | — | Toplam tek tekerlek grubu `m_wheel = 95 g` (`0.095 kg`) |
| 3S 18650 Batarya + BMS boyutları | `70 x 75 x 20 mm` | `58 x 74 mm` | Katman 2 CAD + PDF güncellendi (`dekota_katman2_tek_1e1_A4.pdf`) |
| 3S 18650 Batarya + BMS kütlesi | `170–180 g` | — | Paket `150–160 g` + BMS `20 g` |
| Masaüstü güç adaptörü | `12.0 V / 5 A` | `12.0 V` | Regüleli SMPS |
| JGB37-520 motor etiketi | `12 V / 330 RPM` (`30:1`) | `30:1` | Etiketten görsel teyit edildi |
| JGB37-520 6-pin soket sırası & renkleri | `M1 (Kırmızı) - GND (Siyah) - C2 (Sarı) - C1 (Yeşil) - VCC/3V3 (Mavi) - M2 (Beyaz)` | — | Kullanıcı tarafından doğrulandı |
| Motor armatür direnci (`R_ARMATURE`) | `4.2 Ohm` (iki motor eş) | `4.20 Ohm` | `4.4 Ohm` okuma - `0.2 Ohm` prob direnci |

---

## 2. Aşama 1: MPU-6050 / GY-521 (Ölçüldü)

- **I2C Adresi / Çip ID:** `0x68`, `WHO_AM_I = 0x70` (MPU-6500 varyantı, firmware tarafından doğrudan desteklenir)
- **Jiroskop Ofseti (`Bias`):** `Gx = +6.91 deg/s`, `Gy = +2.08 deg/s`, `Gz = -1.70 deg/s` (açılışta otomatik sıfırlanır)
- **`gyro_noise_std`:** `0.00216 – 0.00367 rad/s` (kod varsayılanı `0.00200 rad/s`)
- **`accel_noise_std`:** `0.02615 – 0.02732 m/s^2` (kod varsayılanı `0.01200 m/s^2`)
- **Yerçekimi Normu:** `9.781 – 9.890 m/s^2` (beklenen `9.807 m/s^2`)

### Kesin Fiziksel Montaj Yönü (Katman 3 — Güncel Fiziksel Durum)

- **Gerçek Montaj (04.12):** Kullanıcı tarafından **siyah çip AŞAĞI, pinler YUKARI** bakacak şekilde (havada, yere değmeden) `M3` vidalarla rijit vidalandı.
- **Yazılım Notu:** Çip baş aşağı olduğu için `Z` ekseni ters (`-9.81 m/s^2`) okunacaktır; robotu bağladığımızda [mpu6050_driver.cpp](file:///c:/YTU/self-balancing-robot/esp32/robot/src/mpu6050_driver.cpp) içinde `raw_az` (ve `i` testiyle teyit edilecek `raw_ay / raw_gx`) işaretleri güncellenecektir. Sökmeye gerek yoktur.
- **Sabitleme kararı:** Jumper kablolar çekme yaptığı için çift taraflı bant yerine **2 adet M3 vida + somun ile Katman 3'e rijit vidalandı**, kablolar da hemen yanından sabitlenecek (strain relief).

---

## 3. Aşama 2: TB6612FNG + Motorlar + Enkoderler (Tamamlandı — Masaüstü)

- [x] **Her iki enkoder + ESP32 `34/35/36/39` pinleri + `ENCODER_PPR` doğrulandı:**
  - 5 tam tur testi: Sol `-6580` (`1316.0 PPR`), Sağ `+6637` (`1327.4 PPR`), ortalama **`1321.7 PPR`**.
  - **Sonuç:** Kodumuzdaki **`ENCODER_PPR = 1320.0`** (`11 × 30:1 × 4x`) değeri **%100 birebir doğrulandı!**
- [x] **`DEADBAND_VOLTS` (`[d]`):** Ortalama `53.5 PWM` -> **`0.628 V`** (Sol `:+72/-52`, Sağ `:+36/-54`; varsayılan `0.600 V`)
- [x] **`KE_WHEEL`, `KE_MOTOR`, `V_drop`, `motor_asymmetry` (`[w]`):**
  - `Nokta 1 (PWM 350, 4.11 V)`: `w_L = -11.15 rad/s (-106.4 RPM)`, `w_R = +11.19 rad/s (+106.9 RPM)`
  - `Nokta 2 (PWM 600, 7.04 V)`: `w_L = -19.69 rad/s (-188.1 RPM)`, `w_R = +19.86 rad/s (+189.7 RPM)`
  - **`KE_WHEEL`:** **`0.3406 V/(rad/s)`** (`Sol: 0.3431`, `Sağ: 0.3382`; varsayılan `0.3600`) -> **`KE_MOTOR = 0.01135 V/(rad/s)`**
  - **`V_drop` (Sürtünme düşümü):** Sol `0.282 V`, Sağ `0.320 V`
  - **`motor_asymmetry`:** **`-0.86%`** (`-0.0086`, iki motor neredeyse eş)
- [x] **`gearbox_backlash_deg` (`[g]` / `[h]`):**
  - Sol: `8.68 deg` (`27, 36, 28, 36, 29, 35` tik, ort. `31.83` tik @ `PWM=130`)
  - Sağ: `7.82 deg` (`25, 27, 27, 29, 27, 37` tik, ort. `28.67` tik @ `PWM=130`)
  - *(Not: Bilek/parmak esnemesi dahil üst sınır `~8.25 deg`; tekerlek/şasi yükü altında tekrar doğrulanabilir, yine de varsayılan `1.50 deg`'den belirgin yüksek.)*
- [x] **Basamak Tepkisi (`[t]`, `0 -> 550 PWM`):**
  - İki motorda da kararlı hız `18.06 / 18.28 rad/s`, ilk hareket gecikmesi **`10 ms`**, `%63.2` zaman sabiti **`tau = 70 ms`**.

---

## 4. Şasi Montajı Sonrası Yapılacak Son Ölçümler

- [ ] `MOTOR_L_DIR`, `MOTOR_R_DIR`, `ENC_L_DIR`, `ENC_R_DIR` (tekerlekler yerdeyken ileri yön doğrulaması)
- [ ] `v` komutu ile şasi üzerinde motor titreşimli IMU gürültüsü (`vib_gyro_std`)
- [ ] `b` komutu ile şasi üzerinde IMU -> motor denge tepki yönü + 36 derece E-Stop doğrulaması
- [x] Gerçek kütle (`m_body`, pil/ağırlık dahil) ve `com_height`: Toplam `1100 g` (`885 g` şasi + `25 g` ilaç kutusu + `2x 95 g` tekerlek = `1.100 kg`), toplam CoM mil yüksekliği `2.5 cm` (`0.025 m`; gövde+yük efektif `com_height = 0.0302 m`, Webots gövde `centerOfMass Z = 0.0272 m`, `i_body = 0.0021 kg*m^2`).
- [ ] `track_width` ve `PITCH_TRIM_STATIC_DEG` (son donanım montajı sonrası ince ayar)
- [ ] Modül C: `TCRT5000` (`2.5 cm` trimpot) ve `2x TSOP2238` darbe genişliği testi
