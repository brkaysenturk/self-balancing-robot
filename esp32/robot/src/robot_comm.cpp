#include "../include/robot_comm.h"

GlovePacket_t RobotComm::latest_glove_pkt_ = {};
volatile bool RobotComm::new_glove_pkt_received_ = false;
portMUX_TYPE RobotComm::isr_pkt_mux_ = portMUX_INITIALIZER_UNLOCKED;

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
void RobotComm::onDataRecv(const esp_now_recv_info_t* recv_info, const uint8_t* data, int data_len) {
    (void)recv_info;
    if (data_len == (int)sizeof(GlovePacket_t)) {
        portENTER_CRITICAL(&isr_pkt_mux_);
        memcpy(&latest_glove_pkt_, data, sizeof(GlovePacket_t));
        new_glove_pkt_received_ = true;
        portEXIT_CRITICAL(&isr_pkt_mux_);
    }
}
#else
void RobotComm::onDataRecv(const uint8_t* mac_addr, const uint8_t* data, int data_len) {
    (void)mac_addr;
    if (data_len == (int)sizeof(GlovePacket_t)) {
        portENTER_CRITICAL(&isr_pkt_mux_);
        memcpy(&latest_glove_pkt_, data, sizeof(GlovePacket_t));
        new_glove_pkt_received_ = true;
        portEXIT_CRITICAL(&isr_pkt_mux_);
    }
}
#endif

bool RobotComm::verifyChecksum(const GlovePacket_t& pkt) {
    uint8_t expected = (uint8_t)(pkt.command_id ^
                                 (uint8_t)pkt.hand_pitch_deg ^
                                 (uint8_t)pkt.hand_roll_deg ^
                                 (uint8_t)(pkt.sequence_num & 0xFFU));
    return pkt.checksum == expected;
}

RobotComm::RobotComm()
    : raw_target_v_(0.0f),
      raw_target_turn_(0.0f),
      smoothed_v_(0.0f),
      smoothed_turn_(0.0f),
      pitch_trim_static_deg_(PITCH_TRIM_STATIC_DEG),
      last_cmd_time_ms_(0),
      last_glove_seq_(0),
      last_glove_rx_ms_(0),
      has_glove_seq_(false),
      homing_flag_(false),
      reset_flag_(false),
      estop_flag_(false),
      manual_override_flag_(false),
      controller_toggle_flag_(false),
      dob_toggle_flag_(false),
      plotter_mode_(false),
      comm_mux_(portMUX_INITIALIZER_UNLOCKED) {
}

bool RobotComm::begin(uint32_t baud_rate) {
    Serial.begin(baud_rate);
    delay(20);

    printHelpMenu();

    WiFi.mode(WIFI_STA);
    WiFi.disconnect();

    if (esp_now_init() != ESP_OK) {
        Serial.println("[ESP-NOW] Hata: ESP-NOW baslatilamadi! Yalnizca USB Seri port devrede.");
        return false;
    }

    esp_now_register_recv_cb(onDataRecv);

    uint8_t mac[6];
    WiFi.macAddress(mac);
    Serial.printf("[ESP-NOW] Basarili! Robot ESP32 MAC Adresi: %02X:%02X:%02X:%02X:%02X:%02X\n",
                  mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    Serial.println("[ESP-NOW] Bu MAC adresini eldiven firmware'ine hedef olarak tanimlayin.");

    return true;
}

void RobotComm::printHelpMenu() {
    Serial.println("\n========================================================");
    Serial.println("EV ICI HASTA DESTEK VE ILAC TASIMA DENGE ROBOTU");
    Serial.println("BILGISAYAR TELEOPERASYON VE TEST KONTROL MENUSU");
    Serial.println("========================================================");
    Serial.println("Klavye Kontrol Tuslari (USB Seri Terminal):");
    Serial.println("  [W] : Ileri Surus (+0.20 m/s)");
    Serial.println("  [S] : Geri Surus  (-0.20 m/s)");
    Serial.println("  [A] : Sola Donus  (-1.20 rad/s / ~31 deg/s)");
    Serial.println("  [D] : Saga Donus  (+1.20 rad/s / ~31 deg/s)");
    Serial.println("  [BOSLUK / SPACE] : Dinamik Fren ve Konum Kilitleme");
    Serial.println("  [H] : Otonom 38 kHz IR Istasyon Yanasma Modu (Homing)");
    Serial.println("  [M] : Kontrolcu Degistir (PID <-> 5-Durumlu LQI, Darbesiz)");
    Serial.println("  [O] : Bozucu Gozlemleyicisini (DOB) Ac / Kapat");
    Serial.println("  [R] : Robotu ve Tum Integralleri Sifirla (E-Stop Kilidini Acar)");
    Serial.println("  [E] : E-Stop Acil Durdurma Kilitle/Serbest Birak");
    Serial.println("  [T] : Telemetri Cikis Formatini Degistir (Okunur / Plotter)");
    Serial.println("  [+/-] : Statik Denge Acisi Ofseti +/-0.2 deg ([0]: Varsayilana Sifirla)");
    Serial.println("========================================================\n");
}

void RobotComm::update() {
    processSerialInput();
    processGlovePacket();

    // Komut Zaman Asimi Emniyeti (600 ms)
    uint32_t now = millis();
    portENTER_CRITICAL(&comm_mux_);
    if (now - last_cmd_time_ms_ > 600U && (raw_target_v_ != 0.0f || raw_target_turn_ != 0.0f)) {
        raw_target_v_ = 0.0f;
        raw_target_turn_ = 0.0f;
    }
    portEXIT_CRITICAL(&comm_mux_);
}

void RobotComm::processSerialInput() {
    while (Serial.available() > 0) {
        char ch = (char)Serial.read();
        uint32_t now = millis();

        switch (ch) {
            case 'w':
            case 'W':
                portENTER_CRITICAL(&comm_mux_);
                last_cmd_time_ms_ = now;
                raw_target_v_ = DRIVE_SPEED_MPS;
                raw_target_turn_ = 0.0f;
                manual_override_flag_ = true;
                portEXIT_CRITICAL(&comm_mux_);
                Serial.println("[CMD] Ileri Surus (+0.20 m/s)");
                break;
            case 's':
            case 'S':
                portENTER_CRITICAL(&comm_mux_);
                last_cmd_time_ms_ = now;
                raw_target_v_ = -DRIVE_SPEED_MPS;
                raw_target_turn_ = 0.0f;
                manual_override_flag_ = true;
                portEXIT_CRITICAL(&comm_mux_);
                Serial.println("[CMD] Geri Surus (-0.20 m/s)");
                break;
            case 'a':
            case 'A':
                portENTER_CRITICAL(&comm_mux_);
                last_cmd_time_ms_ = now;
                raw_target_v_ = 0.0f;
                raw_target_turn_ = -TURN_SPEED_RADPS;
                manual_override_flag_ = true;
                portEXIT_CRITICAL(&comm_mux_);
                Serial.println("[CMD] Sola Donus (-1.20 rad/s)");
                break;
            case 'd':
            case 'D':
                portENTER_CRITICAL(&comm_mux_);
                last_cmd_time_ms_ = now;
                raw_target_v_ = 0.0f;
                raw_target_turn_ = TURN_SPEED_RADPS;
                manual_override_flag_ = true;
                portEXIT_CRITICAL(&comm_mux_);
                Serial.println("[CMD] Saga Donus (+1.20 rad/s)");
                break;
            case ' ':
                portENTER_CRITICAL(&comm_mux_);
                last_cmd_time_ms_ = now;
                raw_target_v_ = 0.0f;
                raw_target_turn_ = 0.0f;
                manual_override_flag_ = true;
                portEXIT_CRITICAL(&comm_mux_);
                Serial.println("[CMD] Dinamik Fren ve Konum Kilidi Aktif");
                break;
            case 'h':
            case 'H':
                portENTER_CRITICAL(&comm_mux_);
                last_cmd_time_ms_ = now;
                homing_flag_ = true;
                portEXIT_CRITICAL(&comm_mux_);
                Serial.println("[CMD] Otonom 38 kHz IR Yanasma Modu Tetiklendi");
                break;
            case 'm':
            case 'M':
                portENTER_CRITICAL(&comm_mux_);
                last_cmd_time_ms_ = now;
                controller_toggle_flag_ = true;
                portEXIT_CRITICAL(&comm_mux_);
                break;
            case 'o':
            case 'O':
                portENTER_CRITICAL(&comm_mux_);
                last_cmd_time_ms_ = now;
                dob_toggle_flag_ = true;
                portEXIT_CRITICAL(&comm_mux_);
                break;
            case 'r':
            case 'R':
                portENTER_CRITICAL(&comm_mux_);
                last_cmd_time_ms_ = now;
                reset_flag_ = true;
                raw_target_v_ = 0.0f;
                raw_target_turn_ = 0.0f;
                estop_flag_ = false;
                has_glove_seq_ = false;
                portEXIT_CRITICAL(&comm_mux_);
                Serial.println("[CMD] Sifirlama Talebi Gonderildi");
                break;
            case 'e':
            case 'E': {
                bool new_estop = false;
                portENTER_CRITICAL(&comm_mux_);
                last_cmd_time_ms_ = now;
                estop_flag_ = !estop_flag_;
                raw_target_v_ = 0.0f;
                raw_target_turn_ = 0.0f;
                new_estop = estop_flag_;
                portEXIT_CRITICAL(&comm_mux_);
                Serial.printf("[CMD] Acil E-Stop Durumu: %s\n",
                              new_estop ? "KILITLI (MOTORLAR KAPALI)" : "ACIK (Kilidi acmak icin R basin)");
                break;
            }
            case 't':
            case 'T':
                plotter_mode_ = !plotter_mode_;
                Serial.printf("[CMD] Telemetri Cikis Modu: %s\n",
                              plotter_mode_ ? "Serial Plotter CSV" : "Metin");
                break;
            case '+':
            case '=': {
                portENTER_CRITICAL(&comm_mux_);
                pitch_trim_static_deg_ += PITCH_TRIM_STEP_DEG;
                if (pitch_trim_static_deg_ > PITCH_TRIM_STATIC_LIMIT_DEG) {
                    pitch_trim_static_deg_ = PITCH_TRIM_STATIC_LIMIT_DEG;
                }
                const float trim_val = pitch_trim_static_deg_;
                portEXIT_CRITICAL(&comm_mux_);
                Serial.printf("[TRIM] PITCH_TRIM_STATIC_DEG = %.2f deg\n", trim_val);
                break;
            }
            case '-':
            case '_': {
                portENTER_CRITICAL(&comm_mux_);
                pitch_trim_static_deg_ -= PITCH_TRIM_STEP_DEG;
                if (pitch_trim_static_deg_ < -PITCH_TRIM_STATIC_LIMIT_DEG) {
                    pitch_trim_static_deg_ = -PITCH_TRIM_STATIC_LIMIT_DEG;
                }
                const float trim_val = pitch_trim_static_deg_;
                portEXIT_CRITICAL(&comm_mux_);
                Serial.printf("[TRIM] PITCH_TRIM_STATIC_DEG = %.2f deg\n", trim_val);
                break;
            }
            case '0': {
                portENTER_CRITICAL(&comm_mux_);
                pitch_trim_static_deg_ = PITCH_TRIM_STATIC_DEG;
                const float trim_val = pitch_trim_static_deg_;
                portEXIT_CRITICAL(&comm_mux_);
                Serial.printf("[TRIM] PITCH_TRIM_STATIC_DEG sifirlandi -> %.2f deg\n", trim_val);
                break;
            }
            default:
                break;
        }
    }
}

void RobotComm::processGlovePacket() {
    GlovePacket_t pkt = {};
    bool has_pkt = false;

    portENTER_CRITICAL(&isr_pkt_mux_);
    if (new_glove_pkt_received_) {
        pkt = latest_glove_pkt_;
        new_glove_pkt_received_ = false;
        has_pkt = true;
    }
    portEXIT_CRITICAL(&isr_pkt_mux_);

    if (!has_pkt) return;
    if (!verifyChecksum(pkt)) return;

    uint32_t now = millis();
    const bool glove_restarted = has_glove_seq_ &&
        (((now - last_glove_rx_ms_) > 2000U) || (pkt.sequence_num <= 2U && last_glove_seq_ > 2U));
    if (has_glove_seq_ && !glove_restarted && (int32_t)(pkt.sequence_num - last_glove_seq_) <= 0) {
        return;
    }
    last_glove_seq_ = pkt.sequence_num;
    last_glove_rx_ms_ = now;
    has_glove_seq_ = true;

    portENTER_CRITICAL(&comm_mux_);
    last_cmd_time_ms_ = now;
    switch (pkt.command_id) {
        case 0: // STOP
            raw_target_v_ = 0.0f;
            raw_target_turn_ = 0.0f;
            manual_override_flag_ = true;
            break;
        case 1: // FWD
            raw_target_v_ = DRIVE_SPEED_MPS;
            raw_target_turn_ = 0.0f;
            manual_override_flag_ = true;
            break;
        case 2: // REV
            raw_target_v_ = -DRIVE_SPEED_MPS;
            raw_target_turn_ = 0.0f;
            manual_override_flag_ = true;
            break;
        case 3: // LEFT
            raw_target_v_ = 0.0f;
            raw_target_turn_ = -TURN_SPEED_RADPS;
            manual_override_flag_ = true;
            break;
        case 4: // RIGHT
            raw_target_v_ = 0.0f;
            raw_target_turn_ = TURN_SPEED_RADPS;
            manual_override_flag_ = true;
            break;
        case 5: // HOMING
            homing_flag_ = true;
            break;
        default:
            break;
    }
    portEXIT_CRITICAL(&comm_mux_);
}

void RobotComm::resetSmoothedCommand() {
    portENTER_CRITICAL(&comm_mux_);
    raw_target_v_ = 0.0f;
    raw_target_turn_ = 0.0f;
    smoothed_v_ = 0.0f;
    smoothed_turn_ = 0.0f;
    portEXIT_CRITICAL(&comm_mux_);
}

void RobotComm::getSmoothedCommand(float* target_v, float* target_turn, TeleopCommand_t* cmd_out) {
    float rv = 0.0f;
    float rt = 0.0f;
    uint32_t cmd_ms = 0;
    bool estop = false;
    bool homing = false;
    bool reset = false;

    portENTER_CRITICAL(&comm_mux_);
    rv = raw_target_v_;
    rt = raw_target_turn_;
    cmd_ms = last_cmd_time_ms_;
    estop = estop_flag_;
    homing = homing_flag_;
    reset = reset_flag_;
    smoothed_v_ = (1.0f - CMD_VEL_ALPHA) * smoothed_v_ + CMD_VEL_ALPHA * rv;
    smoothed_turn_ = (1.0f - CMD_TURN_ALPHA) * smoothed_turn_ + CMD_TURN_ALPHA * rt;
    const float sv = smoothed_v_;
    const float st = smoothed_turn_;
    portEXIT_CRITICAL(&comm_mux_);

    if (target_v) *target_v = sv;
    if (target_turn) *target_turn = st;

    if (cmd_out) {
        cmd_out->desired_velocity = rv;
        cmd_out->desired_turn = rt;
        cmd_out->last_cmd_time_ms = cmd_ms;
        cmd_out->estop_requested = estop;
        cmd_out->homing_requested = homing;
        cmd_out->reset_requested = reset;
    }
}

bool RobotComm::isHomingRequested() const {
    portENTER_CRITICAL(&comm_mux_);
    bool val = homing_flag_;
    portEXIT_CRITICAL(&comm_mux_);
    return val;
}

void RobotComm::clearHomingRequest() {
    portENTER_CRITICAL(&comm_mux_);
    homing_flag_ = false;
    portEXIT_CRITICAL(&comm_mux_);
}

bool RobotComm::isResetRequested() const {
    portENTER_CRITICAL(&comm_mux_);
    bool val = reset_flag_;
    portEXIT_CRITICAL(&comm_mux_);
    return val;
}

void RobotComm::clearResetRequest() {
    portENTER_CRITICAL(&comm_mux_);
    reset_flag_ = false;
    portEXIT_CRITICAL(&comm_mux_);
}

bool RobotComm::isEstopToggled() const {
    portENTER_CRITICAL(&comm_mux_);
    bool val = estop_flag_;
    portEXIT_CRITICAL(&comm_mux_);
    return val;
}

bool RobotComm::consumeManualOverride() {
    portENTER_CRITICAL(&comm_mux_);
    bool val = manual_override_flag_;
    manual_override_flag_ = false;
    portEXIT_CRITICAL(&comm_mux_);
    return val;
}

bool RobotComm::consumeControllerToggle() {
    portENTER_CRITICAL(&comm_mux_);
    bool val = controller_toggle_flag_;
    controller_toggle_flag_ = false;
    portEXIT_CRITICAL(&comm_mux_);
    return val;
}

bool RobotComm::consumeDobToggle() {
    portENTER_CRITICAL(&comm_mux_);
    bool val = dob_toggle_flag_;
    dob_toggle_flag_ = false;
    portEXIT_CRITICAL(&comm_mux_);
    return val;
}

float RobotComm::getPitchTrimStaticDeg() const {
    portENTER_CRITICAL(&comm_mux_);
    float val = pitch_trim_static_deg_;
    portEXIT_CRITICAL(&comm_mux_);
    return val;
}

void RobotComm::printTelemetry(const IMUState_t& imu,
                               const OdometryState_t& odo,
                               const ControllerOutput_t& ctrl,
                               RobotMode_t mode) {
    if (plotter_mode_) {
        Serial.printf("Pitch_Deg:%.2f,Pitch_Target:%.2f,DOB_Deg:%.2f,Vel_mps:%.2f,PWM_L:%d,PWM_R:%d\n",
                      imu.pitch_deg,
                      ctrl.pitch_target_rad * 57.2957795f,
                      ctrl.dob_est_rad * 57.2957795f,
                      odo.filtered_vel_mps,
                      ctrl.pwm_left,
                      ctrl.pwm_right);
    } else {
        const char* mode_str = "DISARMED";
        switch (mode) {
            case MODE_BALANCING: mode_str = "BALANCING"; break;
            case MODE_DRIVING:   mode_str = "DRIVING"; break;
            case MODE_TURNING:   mode_str = "TURNING"; break;
            case MODE_HOMING:    mode_str = "HOMING"; break;
            case MODE_DOCKED:    mode_str = "DOCKED"; break;
            case MODE_ESTOP:     mode_str = "ESTOP_FALL"; break;
            default: break;
        }
        const char* ctrl_str = (ctrl.controller_type == CTRL_LQI) ? "LQI" : "PID";
        const char* dob_str = ctrl.dob_enabled ? "ON" : "OFF";

        Serial.printf("[%s|%s|DOB:%s] Egim: %+.2f deg (Hedef: %+.2f) | Hiz: %+.2f m/s | Pos: %+.3f m | PWM(L/R): %+4d / %+4d | V(L/R): %+.1f / %+.1f V\n",
                      mode_str,
                      ctrl_str,
                      dob_str,
                      imu.pitch_deg,
                      ctrl.pitch_target_rad * 57.2957795f,
                      odo.filtered_vel_mps,
                      odo.linear_position_m,
                      ctrl.pwm_left,
                      ctrl.pwm_right,
                      ctrl.v_left_volts,
                      ctrl.v_right_volts);
    }
}
