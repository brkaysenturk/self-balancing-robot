# Gerilim tabanlı motor modeli

Kontrolcü ortalama gerilim üretir; gerilim 10-bit işaretli PWM komutuna (`0 - 1023`) çevrilip yeniden gerilime dönüştürülerek fizik modeline uygulanır. Webots tekerlek torkunu ve zemin temasını çözer. (`ROBOT_HARDWARE_FIDELITY=1` etkinleştirildiğinde `HardwarePlantModel` IMU DLPF/I2C gecikmesi, 1. derece eyleyici gecikmesi, 30:1 dişli boşluğu, 1320 PPR nicemleme ve 3S pil iç direnci çökmesini ayrıca benzetimler.)

## Elektriksel model

I = (V - Ke * N * omega) / (R_armature + R_driver)
T = Kt * N * efficiency * I - T_friction

Varsayımlar: 12 V sabit batarya, 4.2 ohm armatür, 0.5 ohm sürücü yolu, 30:1 redüksiyon, Kt = Ke = 0.012 (motor mili, SI), yüzde 85 ileri sürüş verimi. Bunlar ölçümle kalibre edilmiş JGB37 verileri değildir. Akım sınırlaması varsayılan olarak kapalıdır; max_current yalnız ideal harici akım düzenleyicisini temsil eder.

Patinaj sınırı motor torkunu kırpmaz. Kaymayı Webots temas modeli hesaplar. 3 N*m Webots eyleyici tavanıdır; nominal motor torku veya güvenli sürekli çalışma değeri değildir. Olağan çalışma bu tavanın altında kalmalıdır.

Sıfır gerilim, modelde kısa devre frenini temsil eder; serbest dönüş değildir. Endüktans, PWM anahtarlama dalgalanması, batarya çökmesi, termal koruma ve çift yönlü redüktör verimi ayrıntılı modellenmez. Çok küçük hızda (`abs(wheel_omega) < breakaway_omega`) kullanılan ölü bölge, ani basamak sıçramasını önlemek için statik kesme bölgesi ile dinamik Coulomb/viskoz sürtünme arasında sürekli doğrusal harmanlama (continuous breakaway blending) uygular; tam bir statik sürtünme modeli değildir.

## Kontrol

Açı PD gerilim üretir; ek olarak `LQIController` üzerinden DARE tabanlı 5-durumlu ayrık zamanlı LQI kontrolcüsü (Trial #71) ve varsayılan olarak kapalı (`enable_dob = False`) paylaşılan açısal-momentum bozucu gözlemleyicisi (`DisturbanceObserver`, Trial #39) de aynı motor/PWM arayüzünü kullanır. Her iki kontrolcü de `update_odometry` ile alınan güncel tekerlek hızları üzerinden ters EMK'nin yüzde 85'ini ileri besler; bu katsayı gerçek motorda yeniden ayarlanmalıdır. Aktif SSOT (`self_balancing_robot/config.py`) PID kazançları (Optuna Trial #100): `KP_VOLT = 93.1481`, `KD_VOLT = 2.8327`, `KV_VEL = 0.6256 rad/(m/s)`, `KP_POS = 0.4863 rad/m`, `KP_VEL_DRIVE = 0.5142 rad/(m/s)`, `KI_VEL_TRIM = 0.0183 rad/m`, konum tutmaya geçiş eşiği `0.02 m/s`. Dürtme sonrasında başlangıç konumuna dönüş istenmez; hızın sönmesi istenir.

`SensorFusion.update`, tekerlek odometrisinden kestirilen yatay doğrusal ivmeyi (`linear_accel_y`) ivmeölçer okumasından çıkarır ve yüksek açısal hız veya darbe anlarında yenilik kapısı (innovation gating) ile ivmeölçer ağırlığını dinamik olarak düşürerek darbe sırasındaki ters işaretli açı kestirim hatasını azaltır.

## Doğrulama

### Dönüş kontrolü

Gerilim kontrolcüsünde dönüş komutu artık sabit diferansiyel gerilim olarak uygulanmaz. Komut, iki tekerleğin yarı hız farkını hedefler; enkoderlerden ölçülen yarı hız farkı PI geri beslemesiyle izlenir. `TURN_SPEED = 1.2 rad/s`, mevcut 190 mm iz genişliğinde yaklaşık 0.537 rad/s (31 derece/saniye) gövde dönüş hedefidir. Geçişlerde anlık hız bu hedefi aşabilir.

Diferansiyel gerilim `MAX_TURN_VOLTS = 3.00 V` ile sınırlıdır; denge çıkışı doyuma yaklaşınca dönüşe ayrılan gerilim azalır. İntegral doyumda büyütülmez ve duruşta sıfırlanır. Aktif dönüş kazançları `KP_TURN = 0.70`, `KI_TURN = 4.00` değerleridir; bunlar düz sürüş Optuna aramasından elde edilmiş kazançlar değildir.

`python tests/webots/test_simulation_pid_turning.py` izole bir projede iki gürültü tohumu ile sol/sağ dönüşü, duruşu, kutu güvenliğini ve kaymayı kontrol eder. Bu test düz sürüş sırasında eşzamanlı dönüş veya gerçek donanım doğrulaması değildir.

- `python tests/control/test_dc_motor_model.py`: gerilim etkisi, ters EMK/fren, yön simetrisi, PWM çözünürlüğü ve isteğe bağlı akım sınırı.
- `python tests/control/test_pid_controller.py`: denge doyumunda dönüş anti-windup koruması, enkoder geri beslemesi ve tekerlek başına ters EMK ileri beslemesi.
- `python tests/webots/test_simulation_pid.py`: 30 saniye denge, 1.5 N / 80 ms dürtme, kutu kontrolü ve son 3 saniyede hızın 0.03 m/s altında olması.

Gerilim telemetrisinin komut sütunları `cmd_left_volts` ve `cmd_right_volts` olarak adlandırılır. Bu test gerçek donanım veya gerilim modunda sürüş/dönüş kabul testi yerine geçmez.

## Katsayı optimizasyonu

Aktif giriş noktası `analysis/controllers/pid/optimize_pid_controller.py` dosyasıdır. Adaylar doğrudan Webots üzerinde ölçülür; seçim ve bağımsız son test ayrı tohumlarda yapılır. Aktif kazançlar otomatik değiştirilmez. Motor/enkoder, batarya ve IMU ölçümleri donanım hazır olduğunda yapılacaktır. Ayrıntılar için [optimizasyon kılavuzuna](pid_optimization.md) bakın.

Sensör gürültüsü yalnız Webots adaptöründe (`webots/controllers/webots_self_balancing_robot/webots_self_balancing_robot.py`) eklenir. `SensorFusion` verilen örnekleri filtreler; rastgele gürültü üretmez. Kontrolcü ileri besleme ve gerilim sınırından sonra PWM komutlarını döndürür; adaptör bu PWM değerlerini motor modeline uygular.
