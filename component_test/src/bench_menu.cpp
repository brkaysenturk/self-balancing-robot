#include "bench_menu.h"
#include "bench_config.h"
#include "bench_imu.h"
#include "bench_motor_enc.h"
#include "bench_tests.h"

void printMenu() {
    Serial.println("\n================================================================");
    Serial.println("YTU CDTP - DONANIM BILESEN VE PARAMETRE OLCUM TESTI (4x = 1320 PPR)");
    Serial.println("================================================================");
    Serial.printf("Aktif Test PWM: %d / %d (%.2f V) | b Modu Yon: %+d\n",
                  g_test_pwm, MAX_TEST_PWM, ((float)g_test_pwm / (float)MAX_TEST_PWM) * g_v_batt, g_balance_sign);
    Serial.println("--- IMU & Enkoder ---");
    Serial.println("  [i] : IMU Canli Izleme (Pitch/Roll/Gyro/Accel)");
    Serial.println("  [c] : IMU Jiroskop Kalibrasyonu (sensoru sabit tutun)");
    Serial.println("  [k] : I2C Veri Yolu Tekrar Tara ve MPU-6050 Baslat");
    Serial.println("  [n] : Sabit IMU Gurultu & Ofset Olcumu (3 sn)");
    Serial.println("  [v] : Motor Acik Titresim IMU Gurultu Olcumu (2.5 sn, havada)");
    Serial.println("  [e] : Enkoder Canli 4x Tick & Tur Izleme");
    Serial.println("  [z] : Enkoder Sayaclarini Sifirla");
    Serial.println("  [p] : Enkoder PPR Hesaplayici (1 / 5 / 10 tur icin)");
    Serial.println("--- Manuel Motor & Denge Tepki ---");
    Serial.println("  [1]/[2] : Sol Motor ILERI / GERI      [3]/[4] : Sag Motor ILERI / GERI");
    Serial.println("  [5]/[6] : Her Iki Motor ILERI / GERI (4 sn sonunda hiz ozeti)");
    Serial.println("  [b] : IMU -> Motor Tepki Modu (havada, +/-36 deg E-Stop)  [f] : b yonu cevir");
    Serial.println("  [+]/[-] : Test PWM +/- 40             [[]/[]] : Ince PWM +/- 10");
    Serial.println("--- Otomatik Parametre Tanimlama ---");
    Serial.println("  [d] : Otomatik Deadband (Kalkis Olu Bolgesi) Olcumu");
    Serial.println("  [w] : 2-Noktali Hiz, KE_WHEEL, V_drop & Asimetri Testi (havada)");
    Serial.println("  [g]/[h] : Sol / Sag Reduktor Disli Boslugu (Backlash) Olcumu");
    Serial.println("  [t] : Motor Basamak Tepkisi (0->550 PWM, gecikme & tau)");
    Serial.println("  [r] : Toplu Olcum Raporunu Yazdir");
    Serial.println("  [Space / s] : ACIL DURDUR (STBY = LOW)");
    Serial.println("  [m] : Bu Menuyu Tekrar Yazdir");
    Serial.println("================================================================\n");
}

void handleSerial() {
    while (Serial.available() > 0) {
        char ch = (char)Serial.read();
        if (ch == '\r' || ch == '\n') continue;

        switch (ch) {
            case 'i':
            case 'I':
                stopAllMotors();
                g_mode = MODE_IMU_STREAM;
                g_last_imu_us = 0;
                Serial.println("[MOD] IMU Canli Izleme Basladi (durdurmak icin Space veya s):");
                break;
            case 'c':
            case 'C':
                stopAllMotors();
                g_mode = MODE_IDLE;
                calibrateGyro(300);
                break;
            case 'k':
            case 'K':
                stopAllMotors();
                g_mode = MODE_IDLE;
                scanI2C();
                initMPU6050();
                break;
            case 'n':
            case 'N':
                runStaticIMUNoiseTest();
                break;
            case 'v':
            case 'V':
                runVibrationIMUNoiseTest();
                break;
            case 'z':
            case 'Z':
                resetEncoders();
                Serial.println("[ENKODER] Sayaclar sifirlandi (Sol=0, Sag=0).");
                break;
            case 'p':
            case 'P':
                printPPRCalculator();
                break;
            case 'd':
            case 'D':
                runDeadbandTest();
                break;
            case 'w':
            case 'W':
                runTwoPointSpeedKeTest();
                break;
            case 'g':
            case 'G':
                runBacklashTest(true);
                break;
            case 'h':
            case 'H':
                runBacklashTest(false);
                break;
            case 't':
            case 'T':
                runStepResponseTest();
                break;
            case 'r':
            case 'R':
                printConsolidatedReport();
                break;
            case '1':
                driveTestMotors(+g_test_pwm, 0, "SOL ILERI");
                break;
            case '2':
                driveTestMotors(-g_test_pwm, 0, "SOL GERI");
                break;
            case '3':
                driveTestMotors(0, +g_test_pwm, "SAG ILERI");
                break;
            case '4':
                driveTestMotors(0, -g_test_pwm, "SAG GERI");
                break;
            case '5':
                driveTestMotors(+g_test_pwm, +g_test_pwm, "IKI MOTOR ILERI");
                break;
            case '6':
                driveTestMotors(-g_test_pwm, -g_test_pwm, "IKI MOTOR GERI");
                break;
            case 'e':
            case 'E':
                stopAllMotors();
                g_mode = MODE_ENCODER_STREAM;
                Serial.println("[MOD] Enkoder 4x Izleme Basladi (tekerlekleri elle cevirin, sifirlamak icin z, cikmak icin Space):");
                break;
            case 'b':
            case 'B':
                stopAllMotors();
                if (!g_mpu_ok) {
                    g_mode = MODE_IDLE;
                    Serial.println("[B-MODU] HATA: MPU-6050 bagli degil!");
                } else {
                    g_fusion_init = false;
                    g_last_imu_us = 0;
                    g_mode = MODE_IMU_MOTOR_TEST;
                    Serial.printf("[B-MODU] IMU -> Motor Tepki Modu AKTIF! Tekerlekler havada olmali. Max PWM=%d, Yon=%+d\n",
                                  g_test_pwm, g_balance_sign);
                    Serial.println("[B-MODU] Durdurmak icin Space/s, yon degistirmek icin f, PWM limiti icin +/- basin.");
                }
                break;
            case 'f':
            case 'F':
                g_balance_sign = -g_balance_sign;
                Serial.printf("[AYAR] b Modu Motor Tepki Yonu: %+d\n", g_balance_sign);
                break;
            case '+':
            case '=':
                g_test_pwm = min(MAX_USER_PWM, g_test_pwm + 40);
                Serial.printf("[AYAR] Test PWM = %d / %d (%.2f V)\n",
                              g_test_pwm, MAX_TEST_PWM, ((float)g_test_pwm / (float)MAX_TEST_PWM) * g_v_batt);
                break;
            case '-':
            case '_':
                g_test_pwm = max(MIN_TEST_PWM, g_test_pwm - 40);
                Serial.printf("[AYAR] Test PWM = %d / %d (%.2f V)\n",
                              g_test_pwm, MAX_TEST_PWM, ((float)g_test_pwm / (float)MAX_TEST_PWM) * g_v_batt);
                break;
            case ']':
                g_test_pwm = min(MAX_USER_PWM, g_test_pwm + 10);
                Serial.printf("[AYAR] Ince Test PWM = %d / %d (%.2f V)\n",
                              g_test_pwm, MAX_TEST_PWM, ((float)g_test_pwm / (float)MAX_TEST_PWM) * g_v_batt);
                break;
            case '[':
                g_test_pwm = max(MIN_TEST_PWM, g_test_pwm - 10);
                Serial.printf("[AYAR] Ince Test PWM = %d / %d (%.2f V)\n",
                              g_test_pwm, MAX_TEST_PWM, ((float)g_test_pwm / (float)MAX_TEST_PWM) * g_v_batt);
                break;
            case ' ':
            case 's':
            case 'S':
                stopAllMotors();
                g_mode = MODE_IDLE;
                Serial.println("[DUR] Tum motorlar durduruldu (STBY = LOW).");
                break;
            case 'm':
            case 'M':
            case '?':
                printMenu();
                break;
            default:
                break;
        }
    }
}
