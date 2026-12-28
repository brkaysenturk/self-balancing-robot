#include <Arduino.h>
#include "../include/robot_config.h"
#include "../include/types.h"
#include "../include/sensor_fusion.h"
#include "../include/mpu6050_driver.h"
#include "../include/motor_driver.h"
#include "../include/encoder_reader.h"
#include "../include/pid_controller.h"
#include "../include/lqi_controller.h"
#include "../include/ir_homing.h"
#include "../include/robot_comm.h"
#include "../include/web_panel.h"
#include "../include/ws_bridge.h"

/**
 * ================================================================================
 * IKI TEKERLEKLI HASTA DESTEK VE ILAC TASIMA DENGE ROBOTU
 * ESP32 GERCEK ZAMANLI FREERTOS FIRMWARE ANA GIRIS NOKTASI (MAIN)
 * ================================================================================
 * - CORE 1 (100 Hz / 10 ms): MPU-6050 -> 2-Durumlu Kalman -> 4x Enkoder ->
 *   Kilitli E-Stop -> Kaskad PID / 5-Durumlu LQI (+ Opsiyonel DOB) -> TB6612FNG PWM
 * - CORE 0 (20 Hz / 50 ms): Seri Port & ESP-NOW + Spinlock Korumali Telemetri & LED
 * - CORE 0 (HTTP): Wi-Fi SoftAP Web Kontrol Paneli (http://192.168.4.1)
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
WebPanel              web_panel;
WsBridge              ws_bridge(WS_SERVER_PORT);

enum EventFlags : uint32_t {
    EVT_NONE               = 0U,
    EVT_IMU_ESTOP          = (1U << 0),
    EVT_RESET_OK           = (1U << 1),
    EVT_RESET_TILT_BLOCKED = (1U << 2),
    EVT_ARMED_UPRIGHT      = (1U << 3),
    EVT_SWITCH_LQI         = (1U << 4),
    EVT_SWITCH_PID         = (1U << 5),
    EVT_DOB_ON             = (1U << 6),
    EVT_DOB_OFF            = (1U << 7),
    EVT_HOMING_START       = (1U << 8),
    EVT_HOMING_STOP        = (1U << 9),
    EVT_HOMING_TIMEOUT     = (1U << 10),
    EVT_FALL_ESTOP         = (1U << 11),
    EVT_USER_STOP          = (1U << 12),
    EVT_DOCK_MOTORS_OFF    = (1U << 13),
    EVT_DOCK_UNDOCKED      = (1U << 14),
    EVT_HOMING_AUTO_START  = (1U << 15),
    EVT_RESET_CAL_BLOCKED  = (1U << 16),
    EVT_CAL_OK             = (1U << 17),
    EVT_CAL_FAIL           = (1U << 18)
};

// Cekirdekler arasi paylasilan durum yapilari (g_state_mux ile korunur)
static portMUX_TYPE       g_state_mux = portMUX_INITIALIZER_UNLOCKED;
static RobotMode_t        g_current_mode = MODE_DISARMED;
static ControllerType_t   g_active_controller = CTRL_PID;
static IMUState_t         g_imu_state = {};
static OdometryState_t    g_odo_state = {};
static ControllerOutput_t g_ctrl_output = {};
static TeleopCommand_t    g_teleop_cmd = {};
static PIDGains_t         g_pid_gains = {};
static LQIGains_t         g_lqi_gains = {};
static uint32_t           g_event_flags = EVT_NONE;
static float              g_v_batt = V_BATTERY_NOMINAL;
static float              g_core1_v_batt = V_BATTERY_NOMINAL;
static float              g_cmd_v = 0.0f;
static float              g_cmd_turn = 0.0f;
static bool               g_imu_boot_ok = false;
static bool               g_imu_cal_ok = false;
static float              g_gyro_bias_dps = 0.0f;
static char               g_status_msg[96] = "Hazir (BASLAT bekleniyor)";

TaskHandle_t xControlTaskHandle  = NULL;
TaskHandle_t xTeleopTaskHandle   = NULL;
TaskHandle_t xWebPanelTaskHandle = NULL;

static float readBatteryVoltage() {
#if ENABLE_VBAT_ADC
    static float v_filt = V_BATTERY_NOMINAL;
    static bool v_filt_init = false;
    uint32_t mv = analogReadMilliVolts(PIN_VBAT_ADC);
    float v_meas = ((float)mv * 0.001f) * VBAT_DIVIDER_RATIO;
    if (v_meas >= 6.0f && v_meas <= 15.0f) {
        v_filt = v_filt_init ? (0.99f * v_filt + 0.01f * v_meas) : v_meas;
        v_filt_init = true;
        return v_filt;
    }
    return v_filt_init ? v_filt : V_BATTERY_NOMINAL;
#else
    return V_BATTERY_NOMINAL;
#endif
}

static int readHardwareCharging(RobotMode_t mode) {
    if (robot_comm.hasStationChargeTelemetry()) {
        return robot_comm.isStationCharging() ? 1 : 0;
    }
#if ENABLE_CHG_DETECT_PIN
    (void)mode;
    return (digitalRead(PIN_CHG_DETECT) == HIGH) ? 1 : 0;
#else
    (void)mode;
    return 0;
#endif
}

static void publishSnapshot(const IMUState_t& imu_s,
                            const OdometryState_t& odo_s,
                            const ControllerOutput_t& ctrl_s,
                            RobotMode_t mode_s,
                            uint32_t pending_events,
                            bool imu_cal_ok,
                            float gyro_bias_dps,
                            float cmd_v = 0.0f,
                            float cmd_turn = 0.0f) {
    const PIDGains_t pid_g = pid_controller.getGains();
    const LQIGains_t lqi_g = lqi_controller.getGains();
    portENTER_CRITICAL(&g_state_mux);
    g_imu_state = imu_s;
    g_odo_state = odo_s;
    g_ctrl_output = ctrl_s;
    g_current_mode = mode_s;
    g_pid_gains = pid_g;
    g_lqi_gains = lqi_g;
    g_v_batt = g_core1_v_batt;
    g_cmd_v = cmd_v;
    g_cmd_turn = cmd_turn;
    g_imu_cal_ok = imu_cal_ok;
    g_gyro_bias_dps = gyro_bias_dps;
    g_event_flags |= pending_events;
    portEXIT_CRITICAL(&g_state_mux);
}

static void fillIdleCtrl(ControllerOutput_t* ctrl_s) {
    ctrl_s->pwm_left = 0;
    ctrl_s->pwm_right = 0;
    ctrl_s->v_left_volts = 0.0f;
    ctrl_s->v_right_volts = 0.0f;
    ctrl_s->controller_type = g_active_controller;
    ctrl_s->dob_enabled = (g_active_controller == CTRL_LQI)
        ? lqi_controller.isDobEnabled()
        : pid_controller.isDobEnabled();
}

// --------------------------------------------------------------------------------
// GOREV 1 (CORE 1): 100 Hz Kati Deterministik Kontrol ve Denge Dongusu
//   Not: Core 1 icinde UART / Serial.print ve LED GPIO yazimi YAPILMAZ;
//   tum olaylar g_event_flags uzerinden Core 0 teleopTask'a aktarilir.
// --------------------------------------------------------------------------------
void controlTask(void* parameter) {
    (void)parameter;
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(CONTROL_PERIOD_MS);
    float prev_raw_vel_mps = 0.0f;
    float linear_accel_ema = 0.0f;
    float homing_target_v = 0.0f;
    float homing_target_turn = 0.0f;
    bool estop_latched = !g_imu_boot_ok;
    bool user_armed = false;
    bool was_homing = false;
    bool dock_motors_cut = false;
    uint16_t dock_settle_steps = 0;
    uint16_t dock_undock_steps = 0;
    uint16_t homing_auto_detect_steps = 0;
    uint16_t homing_auto_cooldown_steps = 0;
    constexpr uint16_t kAutoDetectSteps = HOMING_AUTO_DETECT_MS / CONTROL_PERIOD_MS;
    constexpr uint16_t kAutoCooldownSteps = HOMING_AUTO_COOLDOWN_MS / CONTROL_PERIOD_MS;
    uint8_t imu_fail_count = 0;
    uint8_t missed_imu_steps = 0;

    IMUState_t local_imu = {};
    OdometryState_t local_odo = {};
    ControllerOutput_t local_ctrl = {};
    RobotMode_t local_mode = g_imu_boot_ok ? MODE_DISARMED : MODE_ESTOP;

    while (true) {
        vTaskDelayUntil(&xLastWakeTime, xFrequency);

        g_core1_v_batt = readBatteryVoltage();
        const float dt = CONTROL_DT_SEC;
        uint32_t step_events = EVT_NONE;

        const float static_trim_deg = robot_comm.getPitchTrimStaticDeg();
        const float static_trim_rad = static_trim_deg * 0.0174532925f;

        // 0. Wi-Fi Web Panelinden gelen canli PID / LQI kazanclarini uygula
        PIDGains_t pending_pid = {};
        if (web_panel.consumePendingPidGains(&pending_pid)) {
            pid_controller.setGains(pending_pid);
        }
        LQIGains_t pending_lqi = {};
        if (web_panel.consumePendingLqiGains(&pending_lqi)) {
            lqi_controller.setGains(pending_lqi);
        }

        // 1. MPU-6050 Burst Okuma & 2-Durumlu Kalman Sensor Fuzyonu + I2C Kopma Emniyeti
        bool imu_ok = false;
        if (g_imu_boot_ok) {
            imu_ok = imu.readSensor(&local_imu);
            if (imu_ok) {
                const float imu_dt = dt * (float)(missed_imu_steps + 1U);
                imu_fail_count = 0;
                missed_imu_steps = 0;
                fusion.update(local_imu.raw_gx_rads,
                              local_imu.raw_ay_mps2,
                              local_imu.raw_az_mps2,
                              imu_dt,
                              user_armed ? linear_accel_ema : 0.0f);

                local_imu.pitch_rad = fusion.getPitchRad() - static_trim_rad;
                local_imu.pitch_deg = fusion.getPitchDeg() - static_trim_deg;
                local_imu.pitch_rate_rads = fusion.getFilteredRateRadS();
            } else {
                if (imu_fail_count < 255) {
                    imu_fail_count++;
                }
                if (missed_imu_steps < 250) {
                    missed_imu_steps++;
                }
                if (user_armed && imu_fail_count >= IMU_MAX_CONSECUTIVE_FAILS && !estop_latched) {
                    estop_latched = true;
                    user_armed = false;
                    step_events |= EVT_IMU_ESTOP;
                }
            }
        } else {
            local_imu.imu_healthy = false;
        }

        // 2. 4x Enkoder Odometri (motorlar kapaliyken sifirda kilitli tutulur; elle donme Kalman'i bozmaz)
        if (user_armed) {
            encoder_reader.updateOdometry(dt, &local_odo, local_imu.pitch_rate_rads);
            const float raw_linear_accel = (local_odo.linear_velocity_mps - prev_raw_vel_mps) / dt;
            prev_raw_vel_mps = local_odo.linear_velocity_mps;
            linear_accel_ema = 0.80f * linear_accel_ema + 0.20f * raw_linear_accel;
        } else {
            encoder_reader.reset();
            local_odo = {};
            prev_raw_vel_mps = 0.0f;
            linear_accel_ema = 0.0f;
        }

        // 2b. Kontrolcu ve DOB secimleri (BEKLEMEDE modundayken de degistirilebilsin)
        ControllerType_t sel_ctrl = g_active_controller;
        if (robot_comm.consumeControllerSelect(&sel_ctrl) && sel_ctrl != g_active_controller) {
            if (sel_ctrl == CTRL_LQI) {
                lqi_controller.syncFromPID(pid_controller);
                g_active_controller = CTRL_LQI;
                step_events |= EVT_SWITCH_LQI;
            } else {
                pid_controller.syncFromLQI(lqi_controller);
                g_active_controller = CTRL_PID;
                step_events |= EVT_SWITCH_PID;
            }
        }
        if (robot_comm.consumeControllerToggle()) {
            if (g_active_controller == CTRL_PID) {
                lqi_controller.syncFromPID(pid_controller);
                g_active_controller = CTRL_LQI;
                step_events |= EVT_SWITCH_LQI;
            } else {
                pid_controller.syncFromLQI(lqi_controller);
                g_active_controller = CTRL_PID;
                step_events |= EVT_SWITCH_PID;
            }
        }

        bool sel_dob = false;
        if (robot_comm.consumeDobSelect(&sel_dob)) {
            pid_controller.setDobEnabled(sel_dob, local_odo.linear_velocity_mps, local_imu.pitch_rate_rads);
            lqi_controller.setDobEnabled(sel_dob, local_odo.linear_velocity_mps, local_imu.pitch_rate_rads);
            step_events |= sel_dob ? EVT_DOB_ON : EVT_DOB_OFF;
        }
        if (robot_comm.consumeDobToggle()) {
            const bool next_dob = (g_active_controller == CTRL_LQI)
                ? !lqi_controller.isDobEnabled()
                : !pid_controller.isDobEnabled();
            pid_controller.setDobEnabled(next_dob, local_odo.linear_velocity_mps, local_imu.pitch_rate_rads);
            lqi_controller.setDobEnabled(next_dob, local_odo.linear_velocity_mps, local_imu.pitch_rate_rads);
            step_events |= next_dob ? EVT_DOB_ON : EVT_DOB_OFF;
        }

        // 2c. Hareketsizlik Dogrulamali Jiroskop Kalibrasyon Talebi (Web 'Jiroskop Kalibre Et' veya Serial 'C')
        if (robot_comm.consumeGyroCalibrateRequest()) {
            user_armed = false;
            estop_latched = false;
            motor_driver.emergencyStop();
            ir_homing.stopHoming();
            robot_comm.resetSmoothedCommand();
            homing_target_v = 0.0f;
            homing_target_turn = 0.0f;
            was_homing = false;
            dock_motors_cut = false;
            dock_settle_steps = 0;
            dock_undock_steps = 0;
            homing_auto_detect_steps = 0;
            homing_auto_cooldown_steps = 0;
            fillIdleCtrl(&local_ctrl);
            local_mode = g_imu_boot_ok ? MODE_DISARMED : MODE_ESTOP;

            if (g_imu_boot_ok) {
                const bool cal_ok = imu.calibrateGyro(GYRO_CALIBRATION_SAMPLES, GYRO_CAL_MAX_WAIT_MS);
                xLastWakeTime = xTaskGetTickCount();
                fusion.reset();
                pid_controller.reset();
                lqi_controller.reset();
                encoder_reader.reset();
                prev_raw_vel_mps = 0.0f;
                linear_accel_ema = 0.0f;
                imu_fail_count = 0;
                missed_imu_steps = 0;
                local_odo = {};
                if (imu.readSensor(&local_imu)) {
                    fusion.update(local_imu.raw_gx_rads,
                                  local_imu.raw_ay_mps2,
                                  local_imu.raw_az_mps2,
                                  dt,
                                  0.0f);
                    local_imu.pitch_rad = fusion.getPitchRad() - static_trim_rad;
                    local_imu.pitch_deg = fusion.getPitchDeg() - static_trim_deg;
                    local_imu.pitch_rate_rads = fusion.getFilteredRateRadS();
                }
                step_events |= cal_ok ? EVT_CAL_OK : EVT_CAL_FAIL;
            } else {
                step_events |= EVT_CAL_FAIL;
            }

            web_panel.recordSample(local_imu, local_odo, local_ctrl, 0.0f, local_mode);
            publishSnapshot(local_imu, local_odo, local_ctrl, local_mode, step_events,
                            imu.isCalibrated(), imu.getGyroXBiasDegS());
            continue;
        }

        // 3. BASLAT (ARM) / Sifirlama Talebi (Web 'BASLAT' veya Serial 'R')
        if (robot_comm.isResetRequested()) {
            fusion.reset();
            pid_controller.reset();
            lqi_controller.reset();
            encoder_reader.reset();
            ir_homing.stopHoming();
            robot_comm.resetSmoothedCommand();
            prev_raw_vel_mps = 0.0f;
            linear_accel_ema = 0.0f;
            imu_fail_count = 0;
            missed_imu_steps = 0;
            homing_target_v = 0.0f;
            homing_target_turn = 0.0f;
            was_homing = false;
            dock_motors_cut = false;
            dock_settle_steps = 0;
            dock_undock_steps = 0;
            homing_auto_detect_steps = 0;
            homing_auto_cooldown_steps = 0;
            local_odo = {};
            local_ctrl = {};
            fillIdleCtrl(&local_ctrl);
            robot_comm.clearResetRequest();

            // Sifirlama aninda mevcut fiziksel aciyi taze okuyup dikligi dogrula
            if (g_imu_boot_ok && imu.readSensor(&local_imu)) {
                fusion.update(local_imu.raw_gx_rads,
                              local_imu.raw_ay_mps2,
                              local_imu.raw_az_mps2,
                              dt,
                              0.0f);
                local_imu.pitch_rad = fusion.getPitchRad() - static_trim_rad;
                local_imu.pitch_deg = fusion.getPitchDeg() - static_trim_deg;
                local_imu.pitch_rate_rads = fusion.getFilteredRateRadS();
            }

            if (g_imu_boot_ok && !imu.isCalibrated()) {
                user_armed = false;
                estop_latched = false;
                motor_driver.emergencyStop();
                local_mode = MODE_DISARMED;
                step_events |= EVT_RESET_CAL_BLOCKED;
            } else if (g_imu_boot_ok && local_imu.imu_healthy && fusion.isInitialized() &&
                fabsf(local_imu.pitch_deg) <= 15.0f && !robot_comm.isEstopToggled()) {
                estop_latched = false;
                user_armed = true;
                motor_driver.enable();
                local_mode = MODE_BALANCING;
                step_events |= EVT_RESET_OK;
            } else {
                user_armed = false;
                estop_latched = true;
                motor_driver.emergencyStop();
                local_mode = g_imu_boot_ok ? MODE_DISARMED : MODE_ESTOP;
                if (g_imu_boot_ok) {
                    estop_latched = false;
                }
                step_events |= EVT_RESET_TILT_BLOCKED;
            }

            web_panel.recordSample(local_imu, local_odo, local_ctrl, 0.0f, local_mode);
            publishSnapshot(local_imu, local_odo, local_ctrl, local_mode, step_events,
                            imu.isCalibrated(), imu.getGyroXBiasDegS());
            continue;
        }

        // 4. Kullanici DURDUR (STOP) / E-Stop Talebi Denetimi
        if (robot_comm.isEstopToggled()) {
            user_armed = false;
            estop_latched = false;
            motor_driver.emergencyStop();
            ir_homing.stopHoming();
            robot_comm.resetSmoothedCommand();
            robot_comm.clearEstopFlag();
            homing_target_v = 0.0f;
            homing_target_turn = 0.0f;
            was_homing = false;
            dock_motors_cut = false;
            dock_settle_steps = 0;
            dock_undock_steps = 0;
            homing_auto_detect_steps = 0;
            homing_auto_cooldown_steps = 0;
            fillIdleCtrl(&local_ctrl);
            local_mode = g_imu_boot_ok ? MODE_DISARMED : MODE_ESTOP;
            step_events |= EVT_USER_STOP;
            web_panel.recordSample(local_imu, local_odo, local_ctrl, 0.0f, local_mode);
            publishSnapshot(local_imu, local_odo, local_ctrl, local_mode, step_events,
                            imu.isCalibrated(), imu.getGyroXBiasDegS());
            continue;
        }

        // 4b. Manyetik Dock Kilitli (Motorlar Kapali Sarj Durumu)
        if (dock_motors_cut) {
            motor_driver.emergencyStop();
            robot_comm.resetSmoothedCommand();
            fillIdleCtrl(&local_ctrl);
            if (!ir_homing.isDockProximityDetected()) {
                if (dock_undock_steps < 60000U) {
                    dock_undock_steps++;
                }
                if (dock_undock_steps >= (DOCK_UNDOCK_DEBOUNCE_MS / CONTROL_PERIOD_MS)) {
                    dock_motors_cut = false;
                    dock_settle_steps = 0;
                    dock_undock_steps = 0;
                    homing_auto_detect_steps = 0;
                    homing_auto_cooldown_steps = 0;
                    user_armed = false;
                    ir_homing.stopHoming();
                    local_mode = g_imu_boot_ok ? MODE_DISARMED : MODE_ESTOP;
                    step_events |= EVT_DOCK_UNDOCKED;
                } else {
                    local_mode = MODE_DOCKED;
                }
            } else {
                dock_undock_steps = 0;
                local_mode = MODE_DOCKED;
            }
            web_panel.recordSample(local_imu, local_odo, local_ctrl, 0.0f, local_mode);
            publishSnapshot(local_imu, local_odo, local_ctrl, local_mode, step_events,
                            imu.isCalibrated(), imu.getGyroXBiasDegS());
            continue;
        }

        // 5. Manuel ARM Modu (REQUIRE_MANUAL_ARM): Kullanici BASLAT'a basana kadar motorlar kapali
#if REQUIRE_MANUAL_ARM
        if (!user_armed && !estop_latched) {
            motor_driver.emergencyStop();
            fillIdleCtrl(&local_ctrl);
            local_mode = g_imu_boot_ok ? MODE_DISARMED : MODE_ESTOP;
            web_panel.recordSample(local_imu, local_odo, local_ctrl, 0.0f, local_mode);
            publishSnapshot(local_imu, local_odo, local_ctrl, local_mode, step_events,
                            imu.isCalibrated(), imu.getGyroXBiasDegS());
            continue;
        }
#else
        if (!motor_driver.isEnabled() && !estop_latched) {
            if (g_imu_boot_ok && imu.isCalibrated() && local_imu.imu_healthy && fusion.isInitialized() && fabsf(local_imu.pitch_deg) < 10.0f) {
                encoder_reader.reset();
                pid_controller.reset();
                lqi_controller.reset();
                robot_comm.resetSmoothedCommand();
                prev_raw_vel_mps = 0.0f;
                linear_accel_ema = 0.0f;
                homing_auto_detect_steps = 0;
                homing_auto_cooldown_steps = 0;
                local_odo = {};
                user_armed = true;
                motor_driver.enable();
                step_events |= EVT_ARMED_UPRIGHT;
            } else {
                fillIdleCtrl(&local_ctrl);
                local_mode = MODE_DISARMED;
                web_panel.recordSample(local_imu, local_odo, local_ctrl, 0.0f, local_mode);
                publishSnapshot(local_imu, local_odo, local_ctrl, local_mode, step_events,
                                imu.isCalibrated(), imu.getGyroXBiasDegS());
                continue;
            }
        }
#endif

        // 6. Kilitli Acil Devrilme E-Stop Denetimi (Yalniz motorlar aktifken |theta| > 36.0 Derece)
        if (user_armed && fabsf(local_imu.pitch_deg) > FALL_LIMIT_DEG) {
            if (!estop_latched) {
                step_events |= EVT_FALL_ESTOP;
            }
            estop_latched = true;
            user_armed = false;
        }
        if (estop_latched) {
            motor_driver.emergencyStop();
            robot_comm.resetSmoothedCommand();
            homing_target_v = 0.0f;
            homing_target_turn = 0.0f;
            was_homing = false;
            dock_motors_cut = false;
            dock_settle_steps = 0;
            dock_undock_steps = 0;
            homing_auto_detect_steps = 0;
            homing_auto_cooldown_steps = 0;
            fillIdleCtrl(&local_ctrl);
            local_mode = MODE_ESTOP;

            web_panel.recordSample(local_imu, local_odo, local_ctrl, 0.0f, local_mode);
            publishSnapshot(local_imu, local_odo, local_ctrl, local_mode, step_events,
                            imu.isCalibrated(), imu.getGyroXBiasDegS());
            continue;
        }

        // Tekil (1..4 adim) I2C okuma hatasinda eski aciyla PWM basma; tekerlegi serbest birak
        if (!imu_ok) {
            motor_driver.coast();
            fillIdleCtrl(&local_ctrl);
            web_panel.recordSample(local_imu, local_odo, local_ctrl, 0.0f, local_mode);
            publishSnapshot(local_imu, local_odo, local_ctrl, local_mode, step_events,
                            imu.isCalibrated(), imu.getGyroXBiasDegS());
            continue;
        }

        // 7. Manuel Komut Geldiyse Otonom Homing'i Iptal Et ve Cooldown Baslat
        const bool manual_override = robot_comm.consumeManualOverride();
        if (manual_override) {
            homing_auto_detect_steps = 0;
            homing_auto_cooldown_steps = kAutoCooldownSteps;
            if (ir_homing.isHomingActive()) {
                ir_homing.stopHoming();
                dock_motors_cut = false;
                dock_settle_steps = 0;
                dock_undock_steps = 0;
                step_events |= EVT_HOMING_STOP;
            }
        } else if (homing_auto_cooldown_steps > 0U) {
            homing_auto_cooldown_steps--;
        }

        // 8. Otonom 38 kHz IR Istasyon Yanaşma Talebi ('H' veya Eldiven)
        if (robot_comm.isHomingRequested()) {
            ir_homing.startHoming();
            homing_target_v = local_odo.filtered_vel_mps;
            homing_target_turn = 0.0f;
            dock_motors_cut = false;
            dock_settle_steps = 0;
            dock_undock_steps = 0;
            homing_auto_detect_steps = 0;
            homing_auto_cooldown_steps = 0;
            robot_comm.clearHomingRequest();
            step_events |= EVT_HOMING_START;
        }

        float desired_v = 0.0f;
        float desired_turn = 0.0f;
        float target_v = 0.0f;
        float target_turn = 0.0f;

        if (ir_homing.isHomingActive()) {
            was_homing = true;
            ir_homing.update(&desired_v, &desired_turn);
            if (!ir_homing.isHomingActive() && ir_homing.isTimedOut()) {
                homing_auto_detect_steps = 0;
                homing_auto_cooldown_steps = kAutoCooldownSteps;
                step_events |= EVT_HOMING_TIMEOUT;
            }
            if (ir_homing.isDocked()) {
#if DOCK_MOTOR_CUTOFF_ENABLED
                const bool dock_stable = ir_homing.isDockProximityDetected() &&
                                         (fabsf(local_odo.filtered_vel_mps) <= DOCK_SETTLE_VEL_MPS) &&
                                         (fabsf(local_imu.pitch_rate_rads) <= DOCK_SETTLE_RATE_RADPS) &&
                                         (fabsf(local_imu.pitch_deg) <= DOCK_SETTLE_MAX_PITCH_DEG);
                if (dock_stable) {
                    if (dock_settle_steps < 60000U) {
                        dock_settle_steps++;
                    }
                    if (dock_settle_steps >= (DOCK_SETTLE_TIME_MS / CONTROL_PERIOD_MS)) {
                        dock_motors_cut = true;
                        user_armed = false;
                        dock_settle_steps = 0;
                        dock_undock_steps = 0;
                        motor_driver.emergencyStop();
                        robot_comm.resetSmoothedCommand();
                        fillIdleCtrl(&local_ctrl);
                        local_mode = MODE_DOCKED;
                        step_events |= EVT_DOCK_MOTORS_OFF;
                        web_panel.recordSample(local_imu, local_odo, local_ctrl, 0.0f, local_mode);
                        publishSnapshot(local_imu, local_odo, local_ctrl, local_mode, step_events,
                                        imu.isCalibrated(), imu.getGyroXBiasDegS());
                        continue;
                    }
                } else {
                    dock_settle_steps = 0;
                }
#endif
                homing_target_v = 0.0f;
                homing_target_turn = 0.0f;
                target_v = 0.0f;
                target_turn = 0.0f;
                local_mode = MODE_DOCKED;
            } else if (ir_homing.isHomingActive()) {
                dock_settle_steps = 0;
                homing_target_v += CMD_VEL_ALPHA * (desired_v - homing_target_v);
                homing_target_turn += CMD_TURN_ALPHA * (desired_turn - homing_target_turn);
                target_v = homing_target_v;
                target_turn = homing_target_turn;
                local_mode = MODE_HOMING;
            } else {
                dock_settle_steps = 0;
                robot_comm.resetSmoothedCommand();
                local_mode = MODE_BALANCING;
            }
        } else {
            dock_settle_steps = 0;
            if (was_homing) {
                was_homing = false;
                robot_comm.resetSmoothedCommand();
            }
            homing_target_v = 0.0f;
            homing_target_turn = 0.0f;
            robot_comm.getSmoothedCommand(&target_v, &target_turn, &g_teleop_cmd);
            desired_v = g_teleop_cmd.desired_velocity;
            desired_turn = g_teleop_cmd.desired_turn;

            bool auto_homing_started = false;
#if HOMING_AUTO_ENABLE
            const bool is_idle_balanced = (homing_auto_cooldown_steps == 0U) &&
                                          (fabsf(desired_v) < HOLD_CMD_THRESHOLD_MPS) &&
                                          (fabsf(desired_turn) < 0.05f) &&
                                          (fabsf(target_v) < HOLD_CMD_THRESHOLD_MPS) &&
                                          (fabsf(target_turn) < 0.05f);
            if (is_idle_balanced && ir_homing.isBeaconDetected()) {
                if (homing_auto_detect_steps < 60000U) {
                    homing_auto_detect_steps++;
                }
                if (homing_auto_detect_steps >= kAutoDetectSteps) {
                    ir_homing.startHoming();
                    homing_target_v = local_odo.filtered_vel_mps;
                    homing_target_turn = 0.0f;
                    dock_motors_cut = false;
                    dock_settle_steps = 0;
                    dock_undock_steps = 0;
                    homing_auto_detect_steps = 0;
                    auto_homing_started = true;
                    local_mode = MODE_HOMING;
                    step_events |= EVT_HOMING_AUTO_START;
                }
            } else {
                homing_auto_detect_steps = 0;
            }
#endif

            if (auto_homing_started) {
                // Auto-homing bu adimda basladi; mevcut donguyu MODE_HOMING ile tamamla
            } else if (fabsf(target_v) > 0.02f) {
                local_mode = MODE_DRIVING;
            } else if (fabsf(target_turn) > 0.05f) {
                local_mode = MODE_TURNING;
            } else {
                local_mode = MODE_BALANCING;
            }
        }

        // 9. Aktif Denge Kontrolcusu (PID veya 5-Durumlu LQI) + Opsiyonel DOB + Ters EMK FF
        const float v_batt_meas = g_core1_v_batt;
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

        // 10. TB6612FNG 20 kHz Donanimsal PWM Motor Surusu
        motor_driver.setPWM(local_ctrl.pwm_left, local_ctrl.pwm_right);

        web_panel.recordSample(local_imu, local_odo, local_ctrl, target_v, local_mode);
        publishSnapshot(local_imu, local_odo, local_ctrl, local_mode, step_events,
                        imu.isCalibrated(), imu.getGyroXBiasDegS(), target_v, target_turn);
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
        PIDGains_t snap_pid;
        LQIGains_t snap_lqi;
        float snap_v_batt;
        float snap_cmd_v;
        float snap_cmd_turn;
        bool snap_imu_cal;
        float snap_gbias_dps;
        uint32_t events = EVT_NONE;
        portENTER_CRITICAL(&g_state_mux);
        snap_imu = g_imu_state;
        snap_odo = g_odo_state;
        snap_ctrl = g_ctrl_output;
        snap_mode = g_current_mode;
        snap_pid = g_pid_gains;
        snap_lqi = g_lqi_gains;
        snap_v_batt = g_v_batt;
        snap_cmd_v = g_cmd_v;
        snap_cmd_turn = g_cmd_turn;
        snap_imu_cal = g_imu_cal_ok;
        snap_gbias_dps = g_gyro_bias_dps;
        events = g_event_flags;
        g_event_flags = EVT_NONE;
        portEXIT_CRITICAL(&g_state_mux);

        if (events & EVT_IMU_ESTOP) {
            strncpy(g_status_msg, "EMNIYET: MPU-6050 I2C hatasi, E-Stop kilitlendi.", sizeof(g_status_msg) - 1);
            Serial.println("[EMNIYET] MPU-6050 I2C okuma hatasi; E-Stop kilitlendi.");
        }
        if (events & EVT_FALL_ESTOP) {
            snprintf(g_status_msg, sizeof(g_status_msg),
                     "EMNIYET: Devrilme limiti (%.1f deg) asildi; E-Stop kilitlendi.", FALL_LIMIT_DEG);
            Serial.printf("[EMNIYET] Devrilme limiti (%.1f deg) asildi; E-Stop kilitlendi.\n", FALL_LIMIT_DEG);
        }
        if (events & EVT_USER_STOP) {
            strncpy(g_status_msg, "DURDURULDU (Motorlar kapali - BEKLEMEDE)", sizeof(g_status_msg) - 1);
            Serial.println("[STOP] Kullanici talebiyle motorlar durduruldu (BEKLEMEDE).");
        }
        if (events & EVT_RESET_OK) {
            strncpy(g_status_msg, "AKTIF: Denge kontrolu baslatildi.", sizeof(g_status_msg) - 1);
            Serial.println("[RESET] Robot konumu, integraller ve E-Stop kilidi sifirlandi.");
        }
        if (events & EVT_RESET_TILT_BLOCKED) {
            if (!g_imu_boot_ok) {
                strncpy(g_status_msg, "HATA: MPU-6050 I2C bulunamadi! Motorlar acilamadi.", sizeof(g_status_msg) - 1);
            } else {
                strncpy(g_status_msg, "ENGELLENDI: Robot dik degil (>15 deg), motorlar kapali kaldi.", sizeof(g_status_msg) - 1);
            }
            Serial.println("[RESET] Robot dik degil (>15 deg) veya E-Stop/IMU hatali; motorlar kapali kaldi.");
        }
        if (events & EVT_ARMED_UPRIGHT) {
            strncpy(g_status_msg, "AKTIF: Robot dik konumda arm edildi.", sizeof(g_status_msg) - 1);
            Serial.println("[ARM] Robot dik konumda; odometri sifirlandi ve motorlar aktif edildi.");
        }
        if (events & EVT_SWITCH_LQI) {
            strncpy(g_status_msg, "Kontrolcu: LQI (5-Durumlu DARE) aktif.", sizeof(g_status_msg) - 1);
            Serial.println("[CTRL] Aktif Kontrolcu: LQI (5-Durumlu DARE Trial #145, darbesiz gecis)");
        }
        if (events & EVT_SWITCH_PID) {
            strncpy(g_status_msg, "Kontrolcu: PID (Kaskad) aktif.", sizeof(g_status_msg) - 1);
            Serial.println("[CTRL] Aktif Kontrolcu: PID (Kaskad Optuna Trial #154, darbesiz gecis)");
        }
        if (events & EVT_DOB_ON) {
            strncpy(g_status_msg, "DOB (Bozucu Gozlemleyicisi): AKTIF", sizeof(g_status_msg) - 1);
            Serial.println("[DOB] Bozucu Gozlemleyicisi: AKTIF");
        }
        if (events & EVT_DOB_OFF) {
            strncpy(g_status_msg, "DOB (Bozucu Gozlemleyicisi): KAPALI", sizeof(g_status_msg) - 1);
            Serial.println("[DOB] Bozucu Gozlemleyicisi: KAPALI");
        }
        if (events & EVT_HOMING_START) {
            Serial.println("[IR_HOMING] Otonom istasyon yanasma modu AKTIF!");
        }
        if (events & EVT_HOMING_AUTO_START) {
            strncpy(g_status_msg, "OTONOM YANASMA: 38 kHz IR istasyonu algilandi!", sizeof(g_status_msg) - 1);
            Serial.println("[IR_HOMING] 38 kHz IR feneri algilandi -> Otonom yanasma OTOMATIK baslatildi!");
        }
        if (events & EVT_HOMING_STOP) {
            Serial.println("[IR_HOMING] Otonom yanasma manuel komutla durduruldu.");
        }
        if (events & EVT_HOMING_TIMEOUT) {
            Serial.printf(
                "[IR_HOMING] Emniyet zaman asimi (%lus doldu)! Yanasma iptal edildi.\n",
                (unsigned long)(HOMING_DOCK_TIMEOUT_MS / 1000U)
            );
        }
        if (events & EVT_DOCK_MOTORS_OFF) {
            strncpy(g_status_msg, "SARJDA (DOCKED): Miknatis kilitli, motorlar kapatildi.", sizeof(g_status_msg) - 1);
            Serial.println("[DOCK] Miknatis kilitli ve stabil; motorlar kapatildi (STBY=LOW).");
        }
        if (events & EVT_DOCK_UNDOCKED) {
            strncpy(g_status_msg, "ISTASYONDAN AYRILDI: Motorlar kapali (BASLAT bekleniyor).", sizeof(g_status_msg) - 1);
            Serial.println("[DOCK] Istasyondan ayrildi; motorlar kapali (BEKLEMEDE).");
        }
        if (events & EVT_RESET_CAL_BLOCKED) {
            strncpy(g_status_msg, "ENGELLENDI: Jiroskop kalibre degil! Sabit tutup KALIBRE ET basin.", sizeof(g_status_msg) - 1);
            Serial.println("[RESET] ENGELLENDI: Jiroskop kalibre edilmemis! Robotu sabit tutup 'C' veya KALIBRE ET kullanin.");
        }
        if (events & EVT_CAL_OK) {
            snprintf(g_status_msg, sizeof(g_status_msg),
                     "KALIBRASYON OK: Gyro ofset = %+.2f deg/s (BASLAT'a hazir)", snap_gbias_dps);
            Serial.printf("[CAL] Hareketsizlik dogrulamali jiroskop kalibrasyonu OK (ofset: %+.2f deg/s).\n", snap_gbias_dps);
        }
        if (events & EVT_CAL_FAIL) {
            strncpy(g_status_msg, "KALIBRASYON BASARISIZ: Robot hareketli veya I2C hatali! Tekrar deneyin.", sizeof(g_status_msg) - 1);
            Serial.println("[CAL] UYARI: Jiroskop kalibrasyonu basarisiz; robotu sabit tutup tekrar deneyin.");
        }

        g_status_msg[sizeof(g_status_msg) - 1] = '\0';
        const uint8_t snap_ir_mask = ir_homing.getLiveSensorMask();
        const IRDiag_t snap_ir_diag = ir_homing.getLiveDiag();
        web_panel.updateLiveSnapshot(snap_imu,
                                     snap_odo,
                                     snap_ctrl,
                                     snap_mode,
                                     snap_pid,
                                     snap_lqi,
                                     robot_comm.getPitchTrimStaticDeg(),
                                     g_imu_boot_ok,
                                     (events != EVT_NONE) ? g_status_msg : nullptr,
                                     snap_v_batt,
                                     snap_imu_cal,
                                     snap_gbias_dps,
                                     snap_ir_mask,
                                     &snap_ir_diag);
        const int chg_active = readHardwareCharging(snap_mode);
        ws_bridge.updateLiveSnapshot(snap_imu,
                                     snap_mode,
                                     snap_v_batt,
                                     snap_ir_mask,
                                     snap_cmd_v,
                                     snap_cmd_turn,
                                     chg_active);

        robot_comm.printTelemetry(snap_imu, snap_odo, snap_ctrl, snap_mode);

        uint32_t now = millis();
        if (snap_mode == MODE_DOCKED || chg_active == 1) {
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

// --------------------------------------------------------------------------------
// GOREV 3 (CORE 0): Wi-Fi SoftAP HTTP Web Kontrol Paneli
// --------------------------------------------------------------------------------
void webPanelTask(void* parameter) {
    (void)parameter;
    Serial.printf("[FREERTOS] Web Panel Task'i Core %d uzerinde baslatildi.\n", xPortGetCoreID());
    while (true) {
        web_panel.handleClient();
        ws_bridge.loop();
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

void setup() {
    // Durum LED'i MPU-6050 hata durumunda da yanabilsin diye en basta tanimlanir
    pinMode(PIN_STATUS_LED, OUTPUT);
    digitalWrite(PIN_STATUS_LED, LOW);
#if ENABLE_CHG_DETECT_PIN
    pinMode(PIN_CHG_DETECT, INPUT_PULLDOWN);
#endif

    robot_comm.begin(SERIAL_BAUD_RATE);
    delay(100);

    // Wi-Fi SoftAP Web Kontrol Paneli (MPU-6050 bagli olmasa bile erisilebilir)
    web_panel.begin(&robot_comm);
    ws_bridge.begin(&robot_comm);

    // NVS Flash'tan kayitli PID/LQI/Trim/Kontrolcu/DOB ayarlarini yukle
    PIDGains_t nvs_pid = pid_controller.getGains();
    LQIGains_t nvs_lqi = lqi_controller.getGains();
    float nvs_trim_deg = PITCH_TRIM_STATIC_DEG;
    ControllerType_t nvs_ctrl = CTRL_PID;
    bool nvs_dob = (ENABLE_DOB_DEFAULT != 0);
    if (web_panel.loadFromNvs(&nvs_pid, &nvs_lqi, &nvs_trim_deg, &nvs_ctrl, &nvs_dob)) {
        pid_controller.setGains(nvs_pid);
        lqi_controller.setGains(nvs_lqi);
        robot_comm.setPitchTrimStaticDeg(nvs_trim_deg);
        g_active_controller = nvs_ctrl;
        pid_controller.setDobEnabled(nvs_dob, 0.0f, 0.0f);
        lqi_controller.setDobEnabled(nvs_dob, 0.0f, 0.0f);
    }
    g_pid_gains = pid_controller.getGains();
    g_lqi_gains = lqi_controller.getGains();

    // TB6612FNG baslangicta pasif (STBY = LOW) tutulur
    motor_driver.begin();
    encoder_reader.begin();
    ir_homing.begin();
    fusion.reset();
    pid_controller.reset();
    lqi_controller.reset();

    if (!imu.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_CLOCK_SPEED_HZ)) {
        g_imu_boot_ok = false;
        g_current_mode = MODE_ESTOP;
        strncpy(g_status_msg, "HATA: MPU-6050 I2C bulunamadi!", sizeof(g_status_msg) - 1);
        g_status_msg[sizeof(g_status_msg) - 1] = '\0';
        Serial.println("[HATA] MPU-6050 I2C baslatilamadi! Web panelinden hata izlenebilir.");
    } else {
        g_imu_boot_ok = true;
        // Hareketsizlik dogrulamali jiroskop ofset kalibrasyonu (motorlar kapaliyken)
        g_imu_cal_ok = imu.calibrateGyro(GYRO_CALIBRATION_SAMPLES, GYRO_CAL_MAX_WAIT_MS);
        g_gyro_bias_dps = imu.getGyroXBiasDegS();

        IMUState_t init_imu = {};
        if (imu.readSensor(&init_imu)) {
            const float trim_deg = robot_comm.getPitchTrimStaticDeg();
            const float trim_rad = trim_deg * 0.0174532925f;
            fusion.update(init_imu.raw_gx_rads, init_imu.raw_ay_mps2, init_imu.raw_az_mps2, CONTROL_DT_SEC);
            init_imu.pitch_rad = fusion.getPitchRad() - trim_rad;
            init_imu.pitch_deg = fusion.getPitchDeg() - trim_deg;
            init_imu.pitch_rate_rads = fusion.getFilteredRateRadS();
            g_imu_state = init_imu;
        }
        motor_driver.emergencyStop();
        g_current_mode = MODE_DISARMED;
        if (!g_imu_cal_ok) {
            strncpy(g_status_msg, "UYARI: Jiroskop kalibrasyonu basarisiz! Robotu sabit tutup KALIBRE ET basin.", sizeof(g_status_msg) - 1);
            g_status_msg[sizeof(g_status_msg) - 1] = '\0';
            Serial.println("[EMNIYET] Jiroskop kalibrasyonu basarisiz; motorlar kilitlendi (KALIBRE ET gerekli).");
        } else {
#if REQUIRE_MANUAL_ARM
            strncpy(g_status_msg, "Hazir (BEKLEMEDE - BASLAT tusuna basin)", sizeof(g_status_msg) - 1);
            g_status_msg[sizeof(g_status_msg) - 1] = '\0';
            Serial.println("[EMNIYET] Manuel baslatma aktif: Web panelinden BASLAT (ARM) bekleniyor.");
#else
            if (g_imu_state.imu_healthy && fabsf(g_imu_state.pitch_deg) < 10.0f) {
                motor_driver.enable();
                g_current_mode = MODE_BALANCING;
            } else {
                Serial.printf("[EMNIYET] Baslangic egimi yuksek (%.1f deg); robot dikeltilene kadar motorlar pasif.\n",
                              g_imu_state.pitch_deg);
            }
#endif
        }
    }

    g_ctrl_output.controller_type = g_active_controller;
    g_ctrl_output.dob_enabled = (g_active_controller == CTRL_LQI)
        ? lqi_controller.isDobEnabled()
        : pid_controller.isDobEnabled();

#if ENABLE_VBAT_ADC
    analogReadResolution(12);
    analogSetPinAttenuation(PIN_VBAT_ADC, ADC_11db);
    g_core1_v_batt = readBatteryVoltage();
    g_v_batt = g_core1_v_batt;
#endif

    const uint8_t init_ir_mask = ir_homing.getLiveSensorMask();
    web_panel.updateLiveSnapshot(g_imu_state,
                                 g_odo_state,
                                 g_ctrl_output,
                                 g_current_mode,
                                 g_pid_gains,
                                 g_lqi_gains,
                                 robot_comm.getPitchTrimStaticDeg(),
                                 g_imu_boot_ok,
                                 g_status_msg,
                                 g_v_batt,
                                 g_imu_cal_ok,
                                 g_gyro_bias_dps,
                                 init_ir_mask);
    ws_bridge.updateLiveSnapshot(g_imu_state,
                                 g_current_mode,
                                 g_v_batt,
                                 init_ir_mask,
                                 0.0f,
                                 0.0f,
                                 readHardwareCharging(g_current_mode));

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

    xTaskCreatePinnedToCore(
        webPanelTask,
        "WebPanelTask",
        12288,
        NULL,
        WEB_TASK_PRIORITY,
        &xWebPanelTaskHandle,
        WEB_TASK_CORE
    );

    Serial.println("\n[SISTEM] Denge Robotu Firmware Basariyla Hazir!");
    Serial.printf("[SISTEM] Wi-Fi Ag: %s  |  Sifre: %s  |  Panel: http://192.168.4.1  |  WS: ws://192.168.4.1:%u\n\n",
                  WIFI_AP_SSID,
                  (WIFI_AP_PASS[0] != '\0') ? WIFI_AP_PASS : "(acik / sifresiz)",
                  (unsigned)WS_SERVER_PORT);
}

void loop() {
    vTaskDelete(NULL);
}
