#ifndef WEB_PANEL_H
#define WEB_PANEL_H

#include <Arduino.h>
#include <WebServer.h>
#include <Preferences.h>
#include "robot_config.h"
#include "types.h"
#include "robot_comm.h"
#include "ir_homing.h"

/**
 * ================================================================================
 * WI-FI SOFTAP WEB KONTROL PANELI, CANLI PID/LQI TUNING, NVS VE TELEMETRI KAYDI
 * ================================================================================
 * - Core 0 uzerinde HTTP sunucusu (http://192.168.4.1, SSID: DengeRobot_AP)
 * - Guvenli BASLAT (ARM) / DURDUR (STOP) kontrolu (fiziksel anahtar gerektirmez)
 * - Klavyeden (Ok tuslari / WASD / Space / Esc) ve ekrandan surus (Homing haric)
 * - Canli PID (6 kazanc) ve LQI (5 kazanc) degisimi + NVS Flash kaydi
 * - 50 Hz RAM halka tamponunda 30 saniyelik (1500 ornek) CSV telemetri kaydi
 *   (devrilme E-Stop sonrasi 0.5 sn kaydedip otomatik dondurur)
 * ================================================================================
 */

// Sabit noktali (40 byte) halka tampon kaydi: 1500 ornek = ~60 KB DRAM (30 sn @ 50 Hz)
typedef struct {
    uint32_t t_ms;
    int16_t pitch_deg_x100;
    int16_t pitch_target_deg_x100;
    int16_t pitch_rate_dps_x20;
    int16_t pitch_trim_deg_x100;
    int16_t vel_mps_x1000;
    int16_t target_vel_mps_x1000;
    int16_t pos_m_x1000;
    int16_t omega_l_rads_x100;
    int16_t omega_r_rads_x100;
    int16_t u_bal_v_x100;
    int16_t v_left_v_x100;
    int16_t v_right_v_x100;
    int16_t raw_ay_x100;
    int16_t raw_az_x100;
    int16_t pwm_l;
    int16_t pwm_r;
    uint8_t mode;
    uint8_t flags; // bit0:is_lqi, bit1:dob_en, bit2:holding, bit3:imu_ok
} TelemetryRecord_t;

class WebPanel {
public:
    WebPanel();

    void begin(RobotComm* comm);
    void handleClient();

    // NVS (kalici hafiza) islemleri
    bool loadFromNvs(PIDGains_t* pid,
                     LQIGains_t* lqi,
                     float* trim_deg,
                     ControllerType_t* ctrl,
                     bool* dob_en);
    bool saveToNvs(const PIDGains_t& pid,
                   const LQIGains_t& lqi,
                   float trim_deg,
                   ControllerType_t ctrl,
                   bool dob_en);
    void clearNvs();

    // Core 1 (100 Hz controlTask) tarafindan cagrilarak 50 Hz ornek kaydeder
    void recordSample(const IMUState_t& imu,
                      const OdometryState_t& odo,
                      const ControllerOutput_t& ctrl,
                      float target_v_mps,
                      RobotMode_t mode);

    // Core 1 tarafindan canli guncellenen PID/LQI kazanclarini tuketir
    bool consumePendingPidGains(PIDGains_t* out);
    bool consumePendingLqiGains(LQIGains_t* out);

    // Core 0 (20 Hz teleopTask) tarafindan HTTP JSON cevabi icin anlik goruntu gunceller
    void updateLiveSnapshot(const IMUState_t& imu,
                            const OdometryState_t& odo,
                            const ControllerOutput_t& ctrl,
                            RobotMode_t mode,
                            const PIDGains_t& pid_gains,
                            const LQIGains_t& lqi_gains,
                            float static_trim_deg,
                            bool imu_boot_ok,
                            const char* status_msg,
                            float v_batt = V_BATTERY_NOMINAL,
                            bool imu_cal_ok = true,
                            float gyro_bias_dps = 0.0f,
                            uint8_t ir_mask = 0,
                            const IRDiag_t* ir_diag = nullptr);

    // Core 0 tarafindan durum mesaji yazmak icin
    void setStatusMessage(const char* msg);

private:
    WebServer server_;
    RobotComm* comm_;
    mutable portMUX_TYPE mux_;

    // Canli goruntu (Core 0 <-> HTTP)
    IMUState_t snap_imu_;
    OdometryState_t snap_odo_;
    ControllerOutput_t snap_ctrl_;
    RobotMode_t snap_mode_;
    PIDGains_t snap_pid_;
    LQIGains_t snap_lqi_;
    float snap_static_trim_deg_;
    bool snap_imu_boot_ok_;
    bool snap_imu_cal_ok_;
    float snap_gyro_bias_dps_;
    uint8_t snap_ir_mask_;
    IRDiag_t snap_ir_diag_;
    float snap_v_batt_;
    char snap_status_msg_[96];

    // Core 0 -> Core 1 bekleyen kazanc guncellemeleri
    bool pending_pid_valid_;
    PIDGains_t pending_pid_;
    bool pending_lqi_valid_;
    LQIGains_t pending_lqi_;

    // 50 Hz Telemetri halka tamponu (1500 ornek x 40 byte = ~60 KB)
    static TelemetryRecord_t log_buf_[TELEMETRY_LOG_CAPACITY];
    uint16_t log_head_;
    uint16_t log_count_;
    uint8_t log_div_counter_;
    bool log_recording_;
    bool log_auto_mode_;
    uint8_t post_estop_countdown_;
    RobotMode_t prev_log_mode_;

    void clearLogLocked();
    void setupRoutes();
    void handleRoot();
    void handleApiState();
    void handleApiArm();
    void handleApiStop();
    void handleApiCalibrate();
    void handleApiDrive();
    void handleApiMode();
    void handleApiPid();
    void handleApiLqi();
    void handleApiTrim();
    void handleApiSave();
    void handleApiResetDefaults();
    void handleApiLog();
    void handleTelemetryCsv();

    static const char* modeToStr(RobotMode_t mode);
    static float clampf(float val, float lo, float hi);
    bool parseFloatArg(const char* name, float* out);
};

#endif // WEB_PANEL_H
