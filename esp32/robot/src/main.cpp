#include <Arduino.h>
#include "robot_config.h"
#include "types.h"
#include "sensor_fusion.h"
#include "mpu6050_driver.h"
#include "motor_driver.h"
#include "encoder_reader.h"
#include "pid_controller.h"
#include "lqi_controller.h"
#include "ir_homing.h"
#include "robot_comm.h"

/**
 * ================================================================================
 * IKI TEKERLEKLI HASTA DESTEK VE ILAC TASIMA DENGE ROBOTU
 * ESP32 GERCEK ZAMANLI FREERTOS FIRMWARE ANA GIRIS NOKTASI (MAIN)
 * ================================================================================
 * - CORE 1 (100 Hz / 10 ms): MPU-6050 -> 2-Durumlu Kalman -> 4x Enkoder ->
 *   Kilitli E-Stop -> Kaskad PID / 5-Durumlu LQI (+ Opsiyonel DOB) -> TB6612FNG PWM
 * - CORE 0 (20 Hz / 50 ms): Seri Port & ESP-NOW + Spinlock Korumali Telemetri
 * ================================================================================
 */

SensorFusion          fusion;
MPU6050Driver         imu;
MotorDriver           motor_driver;
EncoderReader         encoder_reader;
PIDController         pid_controller;
LQIController         lqi_controller;
IRHomingController    ir_homing;
RobotComm             robot_comm;

// Cekirdekler arasi paylasilan durum yapilari (g_state_mux ile korunur)
static portMUX_TYPE   g_state_mux = portMUX_INITIALIZER_UNLOCKED;
static RobotMode_t    g_current_mode = MODE_DISARMED;
static ControllerType_t g_active_controller = CTRL_PID;
static IMUState_t     g_imu_state = {};
static OdometryState_t g_odo_state = {};
static ControllerOutput_t g_ctrl_output = {};
static TeleopCommand_t g_teleop_cmd = {};

TaskHandle_t xControlTaskHandle = NULL;
TaskHandle_t xTeleopTaskHandle  = NULL;

static float readBatteryVoltage() {
#if ENABLE_VBAT_ADC
    uint32_t mv = analogReadMilliVolts(PIN_VBAT_ADC);
    float v_meas = ((float)mv * 0.001f) * VBAT_DIVIDER_RATIO;
    if (v_meas >= 6.0f && v_meas <= 15.0f) {
        return v_meas;
    }
#endif
    return V_BATTERY_NOMINAL;
}

// --------------------------------------------------------------------------------
// GOREV 1 (CORE 1): 100 Hz Kati Deterministik Kontrol ve Denge Dongusu
// --------------------------------------------------------------------------------
void controlTask(void* parameter) {
    (void)parameter;
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(CONTROL_PERIOD_MS);
    float prev_raw_vel_mps = 0.0f;
    float linear_accel_ema = 0.0f;
    float homing_target_v = 0.0f;
    float homing_target_turn = 0.0f;
    bool estop_latched = false;
    uint8_t imu_fail_count = 0;

    IMUState_t local_imu = {};
    OdometryState_t local_odo = {};
    ControllerOutput_t local_ctrl = {};
    RobotMode_t local_mode = MODE_DISARMED;

    Serial.printf("[FREERTOS] 100 Hz Kontrol Task'i Core %d uzerinde baslatildi.\n", xPortGetCoreID());

    while (true) {
        vTaskDelayUntil(&xLastWakeTime, xFrequency);

        const float dt = CONTROL_DT_SEC;

        // 1. 4x Enkoder Odometri (govde acisal hiz telafili) ve EMA Tekerlek Ivmesi
        encoder_reader.updateOdometry(dt, &local_odo, local_imu.pitch_rate_rads);
        const float raw_linear_accel = (local_odo.linear_velocity_mps - prev_raw_vel_mps) / dt;
        prev_raw_vel_mps = local_odo.linear_velocity_mps;
        linear_accel_ema = 0.80f * linear_accel_ema + 0.20f * raw_linear_accel;

        // 2. MPU-6050 Burst Okuma & 2-Durumlu Kalman Sensor Fuzyonu + I2C Kopma Emniyeti
        if (imu.readSensor(&local_imu)) {
            imu_fail_count = 0;
            fusion.update(local_imu.raw_gx_rads,
                          local_imu.raw_ay_mps2,
                          local_imu.raw_az_mps2,
                          dt,
                          linear_accel_ema);

            local_imu.pitch_rad = fusion.getPitchRad();
            local_imu.pitch_deg = fusion.getPitchDeg();
            local_imu.pitch_rate_rads = fusion.getFilteredRateRadS();
        } else {
            if (imu_fail_count < 255) {
                imu_fail_count++;
            }
            if (imu_fail_count >= IMU_MAX_CONSECUTIVE_FAILS && !estop_latched) {
                estop_latched = true;
                Serial.println("[EMNIYET] MPU-6050 I2C okuma hatasi; E-Stop kilitlendi.");
            }
        }

        // 3. Sifirlama Talebi ('R' tusu E-Stop kilidini de cozer, ancak yalniz robot dikken)
        if (robot_comm.isResetRequested()) {
            fusion.reset();
            pid_controller.reset();
            lqi_controller.reset();
            encoder_reader.reset();
            ir_homing.stopHoming();
            prev_raw_vel_mps = 0.0f;
            linear_accel_ema = 0.0f;
            imu_fail_count = 0;
            homing_target_v = 0.0f;
            homing_target_turn = 0.0f;
            local_ctrl = {};
            local_ctrl.controller_type = g_active_controller;
            local_ctrl.dob_enabled = (g_active_controller == CTRL_LQI)
                ? lqi_controller.isDobEnabled()
                : pid_controller.isDobEnabled();
            robot_comm.clearResetRequest();

            if (fabsf(local_imu.pitch_deg) <= 15.0f && !robot_comm.isEstopToggled()) {
                estop_latched = false;
                motor_driver.enable();
                local_mode = MODE_BALANCING;
                Serial.println("[RESET] Robot konumu, integraller ve E-Stop kilidi sifirlandi.");
            } else {
                estop_latched = true;
                motor_driver.emergencyStop();
                local_mode = MODE_ESTOP;
                Serial.println("[RESET] Robot dik degil (>15 deg); motorlar emniyet icin kapali kaldi.");
            }

            portENTER_CRITICAL(&g_state_mux);
            g_imu_state = local_imu;
            g_odo_state = local_odo;
            g_ctrl_output = local_ctrl;
            g_current_mode = local_mode;
            portEXIT_CRITICAL(&g_state_mux);
            continue;
        }

        // 4. Kilitli Acil Devrilme E-Stop Denetimi (|theta| > 36.0 Derece)
        if (fabsf(local_imu.pitch_deg) > FALL_LIMIT_DEG || robot_comm.isEstopToggled()) {
            estop_latched = true;
        }
        if (estop_latched) {
            motor_driver.emergencyStop();
            local_ctrl.pwm_left = 0;
            local_ctrl.pwm_right = 0;
            local_ctrl.v_left_volts = 0.0f;
            local_ctrl.v_right_volts = 0.0f;
            local_ctrl.controller_type = g_active_controller;
            local_ctrl.dob_enabled = (g_active_controller == CTRL_LQI)
                ? lqi_controller.isDobEnabled()
                : pid_controller.isDobEnabled();
            local_mode = MODE_ESTOP;

            portENTER_CRITICAL(&g_state_mux);
            g_imu_state = local_imu;
            g_odo_state = local_odo;
            g_ctrl_output = local_ctrl;
            g_current_mode = local_mode;
            portEXIT_CRITICAL(&g_state_mux);
            continue;
        }

        // Baslangicta robot henuz dik hale gelene kadar motorlari acma
        if (!motor_driver.isEnabled()) {
            if (fabsf(local_imu.pitch_deg) < 10.0f && fusion.isInitialized()) {
                motor_driver.enable();
            } else {
                local_ctrl.controller_type = g_active_controller;
                local_ctrl.dob_enabled = (g_active_controller == CTRL_LQI)
                    ? lqi_controller.isDobEnabled()
                    : pid_controller.isDobEnabled();
                local_mode = MODE_DISARMED;
                portENTER_CRITICAL(&g_state_mux);
                g_imu_state = local_imu;
                g_odo_state = local_odo;
                g_ctrl_output = local_ctrl;
                g_current_mode = local_mode;
                portEXIT_CRITICAL(&g_state_mux);
                continue;
            }
        }

        // Canli Kontrolcu Degisimi ('M': PID <-> 5-Durumlu LQI, darbesiz gecis)
        if (robot_comm.consumeControllerToggle()) {
            if (g_active_controller == CTRL_PID) {
                lqi_controller.syncFromPID(pid_controller);
                g_active_controller = CTRL_LQI;
                Serial.println("[CTRL] Aktif Kontrolcu: LQI (5-Durumlu DARE, darbesiz gecis)");
            } else {
                pid_controller.syncFromLQI(lqi_controller);
                g_active_controller = CTRL_PID;
                Serial.println("[CTRL] Aktif Kontrolcu: PID (Kaskad Optuna #15, darbesiz gecis)");
            }
        }

        // Canli DOB Ac/Kapa ('O': Acisal-Momentum Bozucu Gozlemleyicisi)
        if (robot_comm.consumeDobToggle()) {
            const bool next_dob = (g_active_controller == CTRL_LQI)
                ? !lqi_controller.isDobEnabled()
                : !pid_controller.isDobEnabled();
            pid_controller.setDobEnabled(next_dob, local_odo.linear_velocity_mps, local_imu.pitch_rate_rads);
            lqi_controller.setDobEnabled(next_dob, local_odo.linear_velocity_mps, local_imu.pitch_rate_rads);
            Serial.printf("[DOB] Bozucu Gozlemleyicisi: %s\n", next_dob ? "AKTIF" : "KAPALI");
        }

        // 5. Manuel Komut Geldiyse Otonom Homing'i Iptal Et (W/S/A/D/Space & Eldiven)
        if (robot_comm.consumeManualOverride()) {
            ir_homing.stopHoming();
        }

        // 6. Otonom 38 kHz IR Istasyon Yanaşma Talebi ('H' veya Eldiven)
        if (robot_comm.isHomingRequested()) {
            ir_homing.startHoming();
            homing_target_v = local_odo.filtered_vel_mps;
            homing_target_turn = 0.0f;
            robot_comm.clearHomingRequest();
        }

        float desired_v = 0.0f;
        float desired_turn = 0.0f;
        float target_v = 0.0f;
        float target_turn = 0.0f;

        if (ir_homing.isHomingActive()) {
            ir_homing.update(&desired_v, &desired_turn);
            if (ir_homing.isDocked()) {
                homing_target_v = 0.0f;
                homing_target_turn = 0.0f;
                target_v = 0.0f;
                target_turn = 0.0f;
                local_mode = MODE_DOCKED;
            } else {
                homing_target_v += CMD_VEL_ALPHA * (desired_v - homing_target_v);
                homing_target_turn += CMD_TURN_ALPHA * (desired_turn - homing_target_turn);
                target_v = homing_target_v;
                target_turn = homing_target_turn;
                local_mode = MODE_HOMING;
            }
        } else {
            homing_target_v = 0.0f;
            homing_target_turn = 0.0f;
            robot_comm.getSmoothedCommand(&target_v, &target_turn, &g_teleop_cmd);
            desired_v = g_teleop_cmd.desired_velocity;
            desired_turn = g_teleop_cmd.desired_turn;

            if (fabsf(target_v) > 0.02f) {
                local_mode = MODE_DRIVING;
            } else if (fabsf(target_turn) > 0.05f) {
                local_mode = MODE_TURNING;
            } else {
                local_mode = MODE_BALANCING;
            }
        }

        // 7. Aktif Denge Kontrolcusu (PID veya 5-Durumlu LQI) + Opsiyonel DOB + Ters EMK FF
        const float v_batt_meas = readBatteryVoltage();
        if (g_active_controller == CTRL_LQI) {
            lqi_controller.compute(local_imu.pitch_rad,
                                   local_imu.pitch_rate_rads,
                                   target_v,
                                   desired_v,
                                   target_turn,
                                   local_odo,
                                   dt,
                                   &local_ctrl,
                                   v_batt_meas);
        } else {
            pid_controller.compute(local_imu.pitch_rad,
                                   local_imu.pitch_rate_rads,
                                   target_v,
                                   desired_v,
                                   target_turn,
                                   local_odo,
                                   dt,
                                   &local_ctrl,
                                   v_batt_meas);
        }

        // 8. TB6612FNG 20 kHz Donanimsal PWM Motor Surusu
        motor_driver.setPWM(local_ctrl.pwm_left, local_ctrl.pwm_right);

        // Paylasilan snapshot'i tek kritik bolgede guncelle
        portENTER_CRITICAL(&g_state_mux);
        g_imu_state = local_imu;
        g_odo_state = local_odo;
        g_ctrl_output = local_ctrl;
        g_current_mode = local_mode;
        portEXIT_CRITICAL(&g_state_mux);
    }
}

// --------------------------------------------------------------------------------
// GOREV 2 (CORE 0): 20 Hz Iletisim, Telemetri ve Gosterge Dongusu
// --------------------------------------------------------------------------------
void teleopTask(void* parameter) {
    (void)parameter;
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(TELEOP_PERIOD_MS);
    uint32_t led_timer_ms = 0;
    bool led_state = false;

    Serial.printf("[FREERTOS] 20 Hz Teleop/Iletisim Task'i Core %d uzerinde baslatildi.\n", xPortGetCoreID());

    while (true) {
        vTaskDelayUntil(&xLastWakeTime, xFrequency);

        robot_comm.update();

        IMUState_t snap_imu;
        OdometryState_t snap_odo;
        ControllerOutput_t snap_ctrl;
        RobotMode_t snap_mode;
        portENTER_CRITICAL(&g_state_mux);
        snap_imu = g_imu_state;
        snap_odo = g_odo_state;
        snap_ctrl = g_ctrl_output;
        snap_mode = g_current_mode;
        portEXIT_CRITICAL(&g_state_mux);

        robot_comm.printTelemetry(snap_imu, snap_odo, snap_ctrl, snap_mode);

        uint32_t now = millis();
        if (snap_mode == MODE_DOCKED) {
            digitalWrite(PIN_STATUS_LED, HIGH);
        } else if (snap_mode == MODE_ESTOP) {
            if (now - led_timer_ms > 100U) {
                led_timer_ms = now;
                led_state = !led_state;
                digitalWrite(PIN_STATUS_LED, led_state ? HIGH : LOW);
            }
        } else {
            if (now - led_timer_ms > 500U) {
                led_timer_ms = now;
                led_state = !led_state;
                digitalWrite(PIN_STATUS_LED, led_state ? HIGH : LOW);
            }
        }
    }
}

void setup() {
    // Durum LED'i MPU-6050 hata dongusunde de yanabilsin diye en basta tanimlanir
    pinMode(PIN_STATUS_LED, OUTPUT);
    digitalWrite(PIN_STATUS_LED, LOW);

    robot_comm.begin(SERIAL_BAUD_RATE);
    delay(100);

    // TB6612FNG baslangicta pasif (STBY = LOW) tutulur
    motor_driver.begin();
    encoder_reader.begin();

    if (!imu.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_CLOCK_SPEED_HZ)) {
        Serial.println("[HATA] MPU-6050 I2C baslatilamadi! Kablolari kontrol edin.");
        while (true) {
            digitalWrite(PIN_STATUS_LED, HIGH);
            delay(100);
            digitalWrite(PIN_STATUS_LED, LOW);
            delay(100);
        }
    }

    // Jiroskop Ofset Kalibrasyonu (motorlar kapaliyken)
    imu.calibrateGyro(GYRO_CALIBRATION_SAMPLES);

    ir_homing.begin();
    fusion.reset();
    pid_controller.reset();
    lqi_controller.reset();

    // Baslangicta robotun gercek egimini oku; yalniz dik konumdaysa motorlari aktif et
    IMUState_t init_imu = {};
    if (imu.readSensor(&init_imu)) {
        fusion.update(init_imu.raw_gx_rads, init_imu.raw_ay_mps2, init_imu.raw_az_mps2, CONTROL_DT_SEC);
        init_imu.pitch_rad = fusion.getPitchRad();
        init_imu.pitch_deg = fusion.getPitchDeg();
        init_imu.pitch_rate_rads = fusion.getFilteredRateRadS();
        g_imu_state = init_imu;
        if (fabsf(init_imu.pitch_deg) < 10.0f) {
            motor_driver.enable();
            g_current_mode = MODE_BALANCING;
        } else {
            motor_driver.emergencyStop();
            g_current_mode = MODE_DISARMED;
            Serial.printf("[EMNIYET] Baslangic egimi yuksek (%.1f deg); robot dikeltilene kadar motorlar pasif.\n",
                          init_imu.pitch_deg);
        }
    }

    xTaskCreatePinnedToCore(
        controlTask,
        "ControlTask_100Hz",
        8192,
        NULL,
        CONTROL_TASK_PRIORITY,
        &xControlTaskHandle,
        CONTROL_TASK_CORE
    );

    xTaskCreatePinnedToCore(
        teleopTask,
        "TeleopTask_20Hz",
        4096,
        NULL,
        TELEOP_TASK_PRIORITY,
        &xTeleopTaskHandle,
        TELEOP_TASK_CORE
    );

    Serial.println("\n[SISTEM] Denge Robotu Firmware Basariyla Hazir!");
    Serial.println("[SISTEM] Bilgisayardan test etmek icin W/S/A/D/Space tuslarini kullanabilirsiniz.\n");
}

void loop() {
    vTaskDelete(NULL);
}
