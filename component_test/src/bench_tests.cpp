#include "bench_tests.h"
#include "bench_config.h"
#include "bench_imu.h"
#include "bench_motor_enc.h"
#include <math.h>

void printPPRCalculator() {
    int32_t l = getEncL();
    int32_t r = getEncR();
    Serial.println("\n[PPR] Enkoder PPR Hesaplayici (4x Kuadratur, beklenen = 1320):");
    Serial.printf("  Anlik Tik -> Sol: %+ld | Sag: %+ld\n", (long)l, (long)r);
    Serial.printf("  1 tur cevirdiyseniz  -> PPR_L = %6.1f | PPR_R = %6.1f\n", fabsf((float)l), fabsf((float)r));
    Serial.printf("  5 tur cevirdiyseniz  -> PPR_L = %6.1f | PPR_R = %6.1f\n", fabsf((float)l) / 5.0f, fabsf((float)r) / 5.0f);
    Serial.printf("  10 tur cevirdiyseniz -> PPR_L = %6.1f | PPR_R = %6.1f\n", fabsf((float)l) / 10.0f, fabsf((float)r) / 10.0f);
    Serial.println("  (Once [z] ile sifirlayip tekerlegi tam 5 veya 10 tur ileri cevirin.)\n");
}

void runStaticIMUNoiseTest() {
    stopAllMotors();
    g_mode = MODE_IDLE;
    if (!g_mpu_ok) {
        Serial.println("[IMU-GURULTU] HATA: MPU-6050 bagli degil!");
        return;
    }

    Serial.println("\n[IMU-GURULTU] Sabit IMU Gurultu ve Ofset Testi (300 ornek @ 100 Hz = 3.0 sn)...");
    Serial.println("[IMU-GURULTU] Sensoru/robotu masada kipirdatmadan bekleyin (iptal icin Space)...");

    const int N = 300;
    double sum_gx = 0.0, sum_gx2 = 0.0;
    double sum_ay = 0.0, sum_ay2 = 0.0;
    double sum_az = 0.0, sum_az2 = 0.0;
    double sum_pitch = 0.0, sum_norm = 0.0;
    int ok = 0;

    for (int i = 0; i < N; ++i) {
        float ax = 0, ay = 0, az = 0, gx_dps = 0;
        if (readRawIMU(&ax, &ay, &az, &gx_dps, nullptr, nullptr)) {
            double gx_rads = (double)(gx_dps * DEG_TO_RAD_F);
            double ay_d = (double)ay;
            double az_d = (double)az;
            double pitch_deg = (double)(atan2f(ay, az) * RAD_TO_DEG_F);
            double norm = sqrt((double)ax * ax + ay_d * ay_d + az_d * az_d);

            sum_gx += gx_rads;
            sum_gx2 += gx_rads * gx_rads;
            sum_ay += ay_d;
            sum_ay2 += ay_d * ay_d;
            sum_az += az_d;
            sum_az2 += az_d * az_d;
            sum_pitch += pitch_deg;
            sum_norm += norm;
            ok++;
        }
        if (!waitOrAbortMs(10)) return;
    }

    if (ok < 10) {
        Serial.println("[IMU-GURULTU] HATA: Yeterli IMU ornegi alinamadi!");
        return;
    }

    double n = (double)ok;
    double mean_gx = sum_gx / n;
    double var_gx = max(0.0, (sum_gx2 - n * mean_gx * mean_gx) / (n - 1.0));
    double std_gx = sqrt(var_gx);

    double mean_ay = sum_ay / n;
    double var_ay = max(0.0, (sum_ay2 - n * mean_ay * mean_ay) / (n - 1.0));
    double mean_az = sum_az / n;
    double var_az = max(0.0, (sum_az2 - n * mean_az * mean_az) / (n - 1.0));
    double std_acc = sqrt(0.5 * (var_ay + var_az));

    float pitch_mean = (float)(sum_pitch / n);
    float norm_mean = (float)(sum_norm / n);

    g_meas.has_static_imu = true;
    g_meas.pitch_mean_deg = pitch_mean;
    g_meas.gyro_bias_x_dps = g_gyro_bias[0];
    g_meas.gyro_noise_std_rads = (float)std_gx;
    g_meas.accel_noise_std_mps2 = (float)std_acc;
    g_meas.accel_norm_mps2 = norm_mean;

    Serial.printf("[IMU-GURULTU] Ornek: %d/%d\n", ok, N);
    Serial.printf("  gyro_noise_std   = %.5f rad/s  (varsayilan: 0.00200)\n", g_meas.gyro_noise_std_rads);
    Serial.printf("  accel_noise_std  = %.5f m/s^2  (varsayilan: 0.01200)\n", g_meas.accel_noise_std_mps2);
    Serial.printf("  Ortalama Pitch   = %+.2f deg    (masada yataysa ~0 olmali)\n", pitch_mean);
    Serial.printf("  Yercekimi Normu  = %.3f m/s^2   (beklenen: ~9.807)\n\n", norm_mean);
}

void runVibrationIMUNoiseTest() {
    stopAllMotors();
    g_mode = MODE_IDLE;
    if (!g_mpu_ok) {
        Serial.println("[IMU-TITRESIM] HATA: MPU-6050 bagli degil!");
        return;
    }

    Serial.printf("\n[IMU-TITRESIM] Motor Acikken Titresim Gurultu Testi (PWM=%d, 2.5 sn, TEKERLEKLER HAVADA!)...\n",
                  g_test_pwm);
    setRawMotors(g_test_pwm, g_test_pwm);
    if (!waitOrAbortMs(500)) return;

    const int N = 200;
    double sum_gx = 0.0, sum_gx2 = 0.0;
    double sum_ay = 0.0, sum_ay2 = 0.0;
    double sum_az = 0.0, sum_az2 = 0.0;
    int ok = 0;

    for (int i = 0; i < N; ++i) {
        float ax = 0, ay = 0, az = 0, gx_dps = 0;
        if (readRawIMU(&ax, &ay, &az, &gx_dps, nullptr, nullptr)) {
            double gx_rads = (double)(gx_dps * DEG_TO_RAD_F);
            double ay_d = (double)ay;
            double az_d = (double)az;
            sum_gx += gx_rads;
            sum_gx2 += gx_rads * gx_rads;
            sum_ay += ay_d;
            sum_ay2 += ay_d * ay_d;
            sum_az += az_d;
            sum_az2 += az_d * az_d;
            ok++;
        }
        if (!waitOrAbortMs(10)) return;
    }
    stopAllMotors();

    if (ok < 10) {
        Serial.println("[IMU-TITRESIM] HATA: Yeterli IMU ornegi alinamadi!");
        return;
    }

    double n = (double)ok;
    double mean_gx = sum_gx / n;
    double std_gx = sqrt(max(0.0, (sum_gx2 - n * mean_gx * mean_gx) / (n - 1.0)));
    double mean_ay = sum_ay / n;
    double var_ay = max(0.0, (sum_ay2 - n * mean_ay * mean_ay) / (n - 1.0));
    double mean_az = sum_az / n;
    double var_az = max(0.0, (sum_az2 - n * mean_az * mean_az) / (n - 1.0));
    double std_acc = sqrt(0.5 * (var_ay + var_az));

    g_meas.has_vib_imu = true;
    g_meas.vib_gyro_std_rads = (float)std_gx;
    g_meas.vib_accel_std_mps2 = (float)std_acc;

    Serial.printf("[IMU-TITRESIM] Ornek: %d/%d @ PWM=%d\n", ok, N, g_test_pwm);
    Serial.printf("  vib_gyro_std     = %.5f rad/s\n", g_meas.vib_gyro_std_rads);
    Serial.printf("  vib_accel_std    = %.5f m/s^2\n", g_meas.vib_accel_std_mps2);
    if (g_meas.vib_gyro_std_rads > 0.030f) {
        Serial.println("  [ONERI] Motor titresimi yuksek (>0.03 rad/s); robot_config.h icinde RATE_EMA_ALPHA = 0.85f yapabilirsiniz.\n");
    } else {
        Serial.println("  [OK] Titresim dusuk; RATE_EMA_ALPHA = 0.9837f uygun gorunuyor.\n");
    }
}

static int measureSingleDeadband(bool is_left, int dir, const char* label) {
    int32_t start_enc = is_left ? getEncL() : getEncR();
    int found_pwm = 0;

    for (int pwm = 10; pwm <= 220; pwm += 2) {
        int signed_pwm = dir * pwm;
        if (is_left) {
            setRawMotors(signed_pwm, 0);
        } else {
            setRawMotors(0, signed_pwm);
        }
        if (!waitOrAbortMs(40)) return -1;

        int32_t curr = is_left ? getEncL() : getEncR();
        if (abs(curr - start_enc) >= 6) {
            found_pwm = pwm;
            break;
        }
    }

    stopAllMotors();
    if (!waitOrAbortMs(350)) return -1;

    if (found_pwm > 0) {
        float volts = ((float)found_pwm / (float)MAX_TEST_PWM) * g_v_batt;
        Serial.printf("  %-10s -> PWM = %3d / 1023  (V_deadband = %.3f V)\n", label, found_pwm, volts);
    } else {
        Serial.printf("  %-10s -> PWM 220'ye kadar hareket algilanamadi! (kablo/enkoder kontrol edin)\n", label);
    }
    return found_pwm;
}

void runDeadbandTest() {
    stopAllMotors();
    g_mode = MODE_IDLE;
    Serial.println("\n[DEADBAND] Otomatik Kalkis Olu Bolgesi Testi Basliyor (tekerlekler/miller havada)...");
    Serial.println("[DEADBAND] Sol (+/-) ve Sag (+/-) yavasca artirilir (iptal icin Space)...");

    int lf = measureSingleDeadband(true, +1, "Sol Ileri");
    if (lf < 0) return;
    int lr = measureSingleDeadband(true, -1, "Sol Geri");
    if (lr < 0) return;
    int rf = measureSingleDeadband(false, +1, "Sag Ileri");
    if (rf < 0) return;
    int rr = measureSingleDeadband(false, -1, "Sag Geri");
    if (rr < 0) return;

    int sum_pwm = 0;
    int cnt = 0;
    int vals[4] = {lf, lr, rf, rr};
    for (int v : vals) {
        if (v > 0) {
            sum_pwm += v;
            cnt++;
        }
    }

    if (cnt > 0) {
        float avg_pwm = (float)sum_pwm / (float)cnt;
        float avg_volts = (avg_pwm / (float)MAX_TEST_PWM) * g_v_batt;
        g_meas.has_deadband = true;
        g_meas.deadband_pwm_lf = lf;
        g_meas.deadband_pwm_lr = lr;
        g_meas.deadband_pwm_rf = rf;
        g_meas.deadband_pwm_rr = rr;
        g_meas.deadband_volts_avg = avg_volts;
        Serial.printf("[DEADBAND] Ortalama = %.1f PWM -> DEADBAND_VOLTS = %.3f V (varsayilan: 0.628 V)\n\n",
                      avg_pwm, avg_volts);
    } else {
        Serial.println("[DEADBAND] Hicbir yonde hareket algilanamadi.\n");
    }
}

void runTwoPointSpeedKeTest() {
    stopAllMotors();
    g_mode = MODE_IDLE;
    Serial.println("\n[KE-HIZ] 2-Noktali Hiz, KE_WHEEL, V_drop ve Asimetri Testi (tekerlekler havada)...");

    const int pwm1 = 350;
    const int pwm2 = 600;
    const float v1 = ((float)pwm1 / (float)MAX_TEST_PWM) * g_v_batt;
    const float v2 = ((float)pwm2 / (float)MAX_TEST_PWM) * g_v_batt;
    const float ticks_to_rad = (2.0f * PI_F) / g_enc_ppr;

    setRawMotors(pwm1, pwm1);
    if (!waitOrAbortMs(600)) return;
    int32_t l1_a = getEncL();
    int32_t r1_a = getEncR();
    uint32_t t1_a = micros();
    if (!waitOrAbortMs(1200)) return;
    int32_t l1_b = getEncL();
    int32_t r1_b = getEncR();
    uint32_t t1_b = micros();
    stopAllMotors();
    if (!waitOrAbortMs(400)) return;

    setRawMotors(pwm2, pwm2);
    if (!waitOrAbortMs(600)) return;
    int32_t l2_a = getEncL();
    int32_t r2_a = getEncR();
    uint32_t t2_a = micros();
    if (!waitOrAbortMs(1200)) return;
    int32_t l2_b = getEncL();
    int32_t r2_b = getEncR();
    uint32_t t2_b = micros();
    stopAllMotors();

    float dt1 = (float)(t1_b - t1_a) * 1e-6f;
    float dt2 = (float)(t2_b - t2_a) * 1e-6f;
    if (dt1 < 0.2f || dt2 < 0.2f) {
        Serial.println("[KE-HIZ] HATA: Zaman olcumu gecersiz.");
        return;
    }

    float w1_l = ((float)(l1_b - l1_a) * ticks_to_rad) / dt1;
    float w1_r = ((float)(r1_b - r1_a) * ticks_to_rad) / dt1;
    float w2_l = ((float)(l2_b - l2_a) * ticks_to_rad) / dt2;
    float w2_r = ((float)(r2_b - r2_a) * ticks_to_rad) / dt2;

    Serial.printf("  Nokta 1 (PWM=%d, %.2f V): w_L = %+6.2f rad/s (%+6.1f RPM) | w_R = %+6.2f rad/s (%+6.1f RPM)\n",
                  pwm1, v1, w1_l, w1_l * 60.0f / (2.0f * PI_F), w1_r, w1_r * 60.0f / (2.0f * PI_F));
    Serial.printf("  Nokta 2 (PWM=%d, %.2f V): w_L = %+6.2f rad/s (%+6.1f RPM) | w_R = %+6.2f rad/s (%+6.1f RPM)\n",
                  pwm2, v2, w2_l, w2_l * 60.0f / (2.0f * PI_F), w2_r, w2_r * 60.0f / (2.0f * PI_F));

    if (w1_l <= 0.1f || w2_l <= 0.1f) {
        Serial.println("  [UYARI] Sol enkoder/motor yonu ters veya bagli degil! (w_L <= 0)");
    }
    if (w1_r <= 0.1f || w2_r <= 0.1f) {
        Serial.println("  [UYARI] Sag enkoder/motor yonu ters veya bagli degil! (w_R <= 0)");
    }

    float dw_l = fabsf(w2_l) - fabsf(w1_l);
    float dw_r = fabsf(w2_r) - fabsf(w1_r);
    if (dw_l < 0.5f || dw_r < 0.5f) {
        Serial.println("[KE-HIZ] HATA: Iki hiz noktasi arasinda yeterli hiz farki yok (enkoder baglantisini kontrol edin).\n");
        return;
    }

    float ke_l = (v2 - v1) / dw_l;
    float ke_r = (v2 - v1) / dw_r;
    float ke_avg = 0.5f * (ke_l + ke_r);
    float v_drop_l = v1 - ke_l * fabsf(w1_l);
    float v_drop_r = v1 - ke_r * fabsf(w1_r);
    float mean_w2 = 0.5f * (fabsf(w2_l) + fabsf(w2_r));
    float asym = (mean_w2 > 0.1f) ? (fabsf(w2_l) - fabsf(w2_r)) / mean_w2 : 0.0f;

    g_meas.has_speed_ke = true;
    g_meas.ke_wheel_l = ke_l;
    g_meas.ke_wheel_r = ke_r;
    g_meas.ke_wheel_avg = ke_avg;
    g_meas.v_drop_l = v_drop_l;
    g_meas.v_drop_r = v_drop_r;
    g_meas.motor_asymmetry = asym;
    g_meas.omega_l_high = fabsf(w2_l);
    g_meas.omega_r_high = fabsf(w2_r);

    Serial.printf("  KE_WHEEL_L = %.4f V/(rad/s) | V_drop_L = %.3f V\n", ke_l, v_drop_l);
    Serial.printf("  KE_WHEEL_R = %.4f V/(rad/s) | V_drop_R = %.3f V\n", ke_r, v_drop_r);
    Serial.printf("  KE_WHEEL (Ort) = %.4f V/(rad/s) (varsayilan: 0.3405) | KE_MOTOR = %.5f\n",
                  ke_avg, ke_avg / GEAR_RATIO_F);
    Serial.printf("  motor_asymmetry = %+.4f (%+.2f%%; + ise Sol hizli)\n\n", asym, asym * 100.0f);
}

void runBacklashTest(bool is_left) {
    stopAllMotors();
    g_mode = MODE_IDLE;

    const char* side_str = is_left ? "SOL" : "SAG";
    int gentle_pwm = 150;
    if (g_meas.has_deadband) {
        int db = is_left
                     ? ((g_meas.deadband_pwm_lf + g_meas.deadband_pwm_lr) / 2)
                     : ((g_meas.deadband_pwm_rf + g_meas.deadband_pwm_rr) / 2);
        if (db > 0) {
            gentle_pwm = db + 65;
            if (gentle_pwm < 130) gentle_pwm = 130;
            if (gentle_pwm > 210) gentle_pwm = 210;
        }
    }

    Serial.printf("\n[BACKLASH-%s] Disli Boslugu Testi (Yumusak PWM=%d, ~%.2f V)\n",
                  side_str, gentle_pwm, ((float)gentle_pwm / (float)MAX_TEST_PWM) * g_v_batt);
    Serial.printf("[BACKLASH-%s] %s tekerlegi/cikis milini ELINIZLE SIKICA SABIT TUTUN (donmesin)!\n",
                  side_str, side_str);
    Serial.print("[BACKLASH] Basliyor: 2...");
    if (!waitOrAbortMs(1000)) { Serial.println(); return; }
    Serial.print(" 1...");
    if (!waitOrAbortMs(1000)) { Serial.println(); return; }
    Serial.println(" OLCULUYOR!");

    auto applySide = [is_left](int pwm) {
        if (is_left) setRawMotors(pwm, 0);
        else setRawMotors(0, pwm);
    };
    auto readSide = [is_left]() -> int32_t {
        return is_left ? getEncL() : getEncR();
    };

    applySide(+gentle_pwm);
    if (!waitOrAbortMs(350)) return;
    applySide(0);
    if (!waitOrAbortMs(150)) return;

    int32_t diffs[6] = {0};
    bool slipped = false;
    for (int cyc = 0; cyc < 3; ++cyc) {
        int32_t t0 = readSide();
        applySide(-gentle_pwm);
        if (!waitOrAbortMs(350)) return;
        applySide(0);
        if (!waitOrAbortMs(150)) return;
        int32_t t1 = readSide();
        diffs[cyc * 2] = abs(t1 - t0);

        applySide(+gentle_pwm);
        if (!waitOrAbortMs(350)) return;
        applySide(0);
        if (!waitOrAbortMs(150)) return;
        int32_t t2 = readSide();
        diffs[cyc * 2 + 1] = abs(t2 - t1);

        if (diffs[cyc * 2] > 60 || diffs[cyc * 2 + 1] > 60) {
            slipped = true;
        }
    }
    stopAllMotors();

    int32_t sum_ticks = 0;
    Serial.print("  6 Yari-Dongu Tikleri: ");
    for (int i = 0; i < 6; ++i) {
        sum_ticks += diffs[i];
        Serial.printf("%ld%s", (long)diffs[i], (i < 5) ? ", " : "\n");
    }

    float avg_ticks = (float)sum_ticks / 6.0f;
    float backlash_deg = (avg_ticks / g_enc_ppr) * 360.0f;

    if (slipped) {
        Serial.println("  [UYARI] Bazi adimlarda >60 tik (>16 deg) olculdu; mil elinizde kaymis olabilir! Daha siki tutup tekrar deneyin.");
    }

    if (is_left) {
        g_meas.has_backlash_l = true;
        g_meas.backlash_l_deg = backlash_deg;
    } else {
        g_meas.has_backlash_r = true;
        g_meas.backlash_r_deg = backlash_deg;
    }

    Serial.printf("[BACKLASH-%s] Ortalama = %.2f tik -> gearbox_backlash_deg = %.2f deg (varsayilan: 1.50 deg)\n\n",
                  side_str, avg_ticks, backlash_deg);
}

void runStepResponseTest() {
    stopAllMotors();
    g_mode = MODE_IDLE;

    const int step_pwm = 550;
    const int SAMPLES = 60;
    int32_t enc_l[SAMPLES + 1];
    int32_t enc_r[SAMPLES + 1];

    Serial.printf("\n[STEP] Motor Basamak Tepkisi Testi (0 -> %d PWM, 600 ms @ 100 Hz, TEKERLEKLER HAVADA)...\n",
                  step_pwm);
    if (!waitOrAbortMs(300)) return;

    enc_l[0] = getEncL();
    enc_r[0] = getEncR();
    setRawMotors(step_pwm, step_pwm);

    for (int k = 1; k <= SAMPLES; ++k) {
        if (!waitOrAbortMs(10)) return;
        enc_l[k] = getEncL();
        enc_r[k] = getEncR();
    }
    stopAllMotors();

    const float dt = 0.010f;
    const float ticks_to_rads = (2.0f * PI_F) / (g_enc_ppr * dt);
    float wl[SAMPLES];
    float wr[SAMPLES];

    float ss_l = 0.0f, ss_r = 0.0f;
    for (int k = 0; k < SAMPLES; ++k) {
        wl[k] = fabsf((float)(enc_l[k + 1] - enc_l[k])) * ticks_to_rads;
        wr[k] = fabsf((float)(enc_r[k + 1] - enc_r[k])) * ticks_to_rads;
        if (k >= 45) {
            ss_l += wl[k];
            ss_r += wr[k];
        }
    }
    ss_l /= 15.0f;
    ss_r /= 15.0f;

    float lag_l = -1.0f, lag_r = -1.0f;
    float tau_l = -1.0f, tau_r = -1.0f;
    for (int k = 0; k < SAMPLES; ++k) {
        float t_ms = (float)(k + 1) * 10.0f;
        if (lag_l < 0.0f && abs(enc_l[k + 1] - enc_l[0]) >= 2) lag_l = t_ms;
        if (lag_r < 0.0f && abs(enc_r[k + 1] - enc_r[0]) >= 2) lag_r = t_ms;
        if (tau_l < 0.0f && ss_l > 0.5f && wl[k] >= 0.632f * ss_l) tau_l = t_ms;
        if (tau_r < 0.0f && ss_r > 0.5f && wr[k] >= 0.632f * ss_r) tau_r = t_ms;
    }

    g_meas.has_step = true;
    g_meas.lag_l_ms = lag_l;
    g_meas.lag_r_ms = lag_r;
    g_meas.tau_l_ms = tau_l;
    g_meas.tau_r_ms = tau_r;

    Serial.printf("  Sol Motor -> Kararli Hiz = %5.2f rad/s | Ilk Hareket = %.0f ms | %s = %.0f ms\n",
                  ss_l, lag_l, "%63.2 Zaman Sabiti (tau)", tau_l);
    Serial.printf("  Sag Motor -> Kararli Hiz = %5.2f rad/s | Ilk Hareket = %.0f ms | %s = %.0f ms\n\n",
                  ss_r, lag_r, "%63.2 Zaman Sabiti (tau)", tau_r);
}

void printConsolidatedReport() {
    Serial.println("\n================ TOPLU OLCUM RAPORU (robot_config.h / config.py) ================");
    Serial.printf("  V_BATTERY_NOMINAL  : %.2f V\n", g_v_batt);
    Serial.printf("  ENCODER_PPR (4x)   : %.1f (varsayilan: 1320.0)\n", g_enc_ppr);

    if (g_meas.has_static_imu) {
        Serial.printf("  IMU_GYRO_BIAS_X    : %+.3f deg/s\n", g_meas.gyro_bias_x_dps);
        Serial.printf("  GYRO_NOISE_STD     : %.5f rad/s  (varsayilan: 0.00200)\n", g_meas.gyro_noise_std_rads);
        Serial.printf("  ACCEL_NOISE_STD    : %.5f m/s^2  (varsayilan: 0.01200)\n", g_meas.accel_noise_std_mps2);
        Serial.printf("  STATIC_PITCH_MEAN  : %+.2f deg | AccNorm = %.3f m/s^2\n",
                      g_meas.pitch_mean_deg, g_meas.accel_norm_mps2);
    } else {
        Serial.println("  [IMU Sabit Gurultu]: [Olculmedi] -> [n] ile calistirin");
    }

    if (g_meas.has_vib_imu) {
        Serial.printf("  VIB_GYRO_STD       : %.5f rad/s\n", g_meas.vib_gyro_std_rads);
        Serial.printf("  VIB_ACCEL_STD      : %.5f m/s^2\n", g_meas.vib_accel_std_mps2);
    } else {
        Serial.println("  [IMU Titresim]     : [Olculmedi] -> [v] ile calistirin");
    }

    if (g_meas.has_deadband) {
        Serial.printf("  DEADBAND_VOLTS     : %.3f V (PWM L:+%d/-%d, R:+%d/-%d | varsayilan: 0.628 V)\n",
                      g_meas.deadband_volts_avg,
                      g_meas.deadband_pwm_lf, g_meas.deadband_pwm_lr,
                      g_meas.deadband_pwm_rf, g_meas.deadband_pwm_rr);
    } else {
        Serial.println("  DEADBAND_VOLTS     : [Olculmedi] -> [d] ile calistirin");
    }

    if (g_meas.has_speed_ke) {
        Serial.printf("  KE_WHEEL           : %.4f V/(rad/s) (L=%.4f, R=%.4f | varsayilan: 0.3405)\n",
                      g_meas.ke_wheel_avg, g_meas.ke_wheel_l, g_meas.ke_wheel_r);
        Serial.printf("  KE_MOTOR           : %.5f V/(rad/s) (varsayilan: 0.01135)\n",
                      g_meas.ke_wheel_avg / GEAR_RATIO_F);
        Serial.printf("  V_DROP (Surtunme)  : L=%.3f V, R=%.3f V\n", g_meas.v_drop_l, g_meas.v_drop_r);
        Serial.printf("  MOTOR_ASYMMETRY    : %+.4f (%+.2f%%)\n",
                      g_meas.motor_asymmetry, g_meas.motor_asymmetry * 100.0f);
    } else {
        Serial.println("  KE_WHEEL / ASIMETRI: [Olculmedi] -> [w] ile calistirin");
    }

    if (g_meas.has_backlash_l) {
        Serial.printf("  BACKLASH_LEFT      : %.2f deg (varsayilan: 1.50 deg)\n", g_meas.backlash_l_deg);
    } else {
        Serial.println("  BACKLASH_LEFT      : [Olculmedi] -> [g] ile calistirin");
    }

    if (g_meas.has_backlash_r) {
        Serial.printf("  BACKLASH_RIGHT     : %.2f deg (varsayilan: 1.50 deg)\n", g_meas.backlash_r_deg);
    } else {
        Serial.println("  BACKLASH_RIGHT     : [Olculmedi] -> [h] ile calistirin");
    }

    if (g_meas.has_step) {
        Serial.printf("  STEP RESPONSE      : Lag L=%.0f ms R=%.0f ms | tau L=%.0f ms R=%.0f ms\n",
                      g_meas.lag_l_ms, g_meas.lag_r_ms, g_meas.tau_l_ms, g_meas.tau_r_ms);
    } else {
        Serial.println("  STEP RESPONSE      : [Olculmedi] -> [t] ile calistirin");
    }
    Serial.println("=================================================================================\n");
}
