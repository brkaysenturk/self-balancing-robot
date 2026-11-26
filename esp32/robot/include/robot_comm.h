#ifndef ROBOT_COMM_H
#define ROBOT_COMM_H

#include <Arduino.h>
#include <esp_now.h>
#include <WiFi.h>
#include "robot_config.h"
#include "types.h"

/**
 * ================================================================================
 * BIRLESIK ROBOT ILETISIM KOPRUSU
 * ================================================================================
 * 1. Bilgisayar USB Seri Portu (W/S/A/D/Space/H/R/E/T)
 * 2. Giyilebilir Eldiven (ESP-NOW protokolu, checksum & sira numarasi dogrulamali)
 * Core 0 (Teleop) <-> Core 1 (100 Hz Kontrol) ve Wi-Fi Callback arasi spinlock korumali.
 * ================================================================================
 */

// Eldivenden Robota Gonderilen Standart 8-Byte ESP-NOW Paket Yapisi
typedef struct __attribute__((packed)) {
    uint8_t command_id;         // 0: STOP, 1: FWD, 2: REV, 3: LEFT, 4: RIGHT, 5: HOMING
    int8_t  hand_pitch_deg;     // Eldiven egim acisi (-90 ... +90)
    int8_t  hand_roll_deg;      // Eldiven yuvarlanma acisi (-90 ... +90)
    uint8_t checksum;           // XOR dogrulama bayti
    uint32_t sequence_num;      // Paket sira numarasi
} GlovePacket_t;

class RobotComm {
public:
    RobotComm();

    bool begin(uint32_t baud_rate = SERIAL_BAUD_RATE);
    void update();

    // 100 Hz gercek zamanli kontrolcuye yumusatilmis komutlari verir
    void getSmoothedCommand(float* target_v, float* target_turn, TeleopCommand_t* cmd_out);
    void resetSmoothedCommand();

    void printTelemetry(const IMUState_t& imu,
                        const OdometryState_t& odo,
                        const ControllerOutput_t& ctrl,
                        RobotMode_t mode);

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    static void onDataRecv(const esp_now_recv_info_t* recv_info, const uint8_t* data, int data_len);
#else
    static void onDataRecv(const uint8_t* mac_addr, const uint8_t* data, int data_len);
#endif

    bool isHomingRequested() const;
    void clearHomingRequest();
    bool isResetRequested() const;
    void clearResetRequest();
    bool isEstopToggled() const;
    bool consumeManualOverride();
    bool consumeControllerToggle();
    bool consumeDobToggle();
    float getPitchTrimStaticDeg() const;

private:
    float raw_target_v_;
    float raw_target_turn_;
    float smoothed_v_;
    float smoothed_turn_;
    float pitch_trim_static_deg_;
    uint32_t last_cmd_time_ms_;
    uint32_t last_glove_seq_;
    uint32_t last_glove_rx_ms_;
    bool has_glove_seq_;
    bool homing_flag_;
    bool reset_flag_;
    bool estop_flag_;
    bool manual_override_flag_;
    bool controller_toggle_flag_;
    bool dob_toggle_flag_;
    bool plotter_mode_;
    mutable portMUX_TYPE comm_mux_;

    static GlovePacket_t latest_glove_pkt_;
    static volatile bool new_glove_pkt_received_;
    static portMUX_TYPE isr_pkt_mux_;

    static bool verifyChecksum(const GlovePacket_t& pkt);
    void processSerialInput();
    void processGlovePacket();
    void printHelpMenu();
};

#endif // ROBOT_COMM_H
