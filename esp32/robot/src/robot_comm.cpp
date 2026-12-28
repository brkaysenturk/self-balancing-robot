#include "../include/robot_comm.h"
#include <math.h>
#ifdef ESP32
#include <ESPmDNS.h>
#endif

#if defined(__has_include)
#if __has_include("../include/wifi_secrets.h")
#include "../include/wifi_secrets.h"
#endif
#endif
#ifndef WIFI_STA_SSID
#define WIFI_STA_SSID ""
#endif
#ifndef WIFI_STA_PASS
#define WIFI_STA_PASS ""
#endif

GlovePacket_t RobotComm::latest_glove_pkt_ = {};
volatile bool RobotComm::new_glove_pkt_received_ = false;
StationChargePacket_t RobotComm::latest_station_pkt_ = {};
volatile bool RobotComm::new_station_pkt_received_ = false;
portMUX_TYPE RobotComm::isr_pkt_mux_ = portMUX_INITIALIZER_UNLOCKED;

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
void RobotComm::onDataRecv(const esp_now_recv_info_t* recv_info, const uint8_t* data, int data_len) {
    (void)recv_info;
    if (data_len == (int)sizeof(GlovePacket_t)) {
        portENTER_CRITICAL(&isr_pkt_mux_);
        memcpy(&latest_glove_pkt_, data, sizeof(GlovePacket_t));
        new_glove_pkt_received_ = true;
        portEXIT_CRITICAL(&isr_pkt_mux_);
    } else if (data_len == (int)sizeof(StationChargePacket_t) && data != nullptr && data[0] == STATION_CHG_MAGIC) {
        portENTER_CRITICAL(&isr_pkt_mux_);
        memcpy(&latest_station_pkt_, data, sizeof(StationChargePacket_t));
        new_station_pkt_received_ = true;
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
    } else if (data_len == (int)sizeof(StationChargePacket_t) && data != nullptr && data[0] == STATION_CHG_MAGIC) {
        portENTER_CRITICAL(&isr_pkt_mux_);
        memcpy(&latest_station_pkt_, data, sizeof(StationChargePacket_t));
        new_station_pkt_received_ = true;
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

bool RobotComm::verifyStationChecksum(const StationChargePacket_t& pkt) {
    if (pkt.magic != STATION_CHG_MAGIC) {
        return false;
    }
    const uint8_t expected = (uint8_t)(pkt.magic ^
                                       pkt.charging ^
                                       (uint8_t)(pkt.current_ma & 0xFFU) ^
                                       (uint8_t)((pkt.current_ma >> 8) & 0xFFU) ^
                                       pkt.seq);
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
      gyro_cal_flag_(false),
      estop_flag_(false),
      manual_override_flag_(false),
      controller_toggle_flag_(false),
      dob_toggle_flag_(false),
      ctrl_select_pending_(false),
      ctrl_select_target_(CTRL_PID),
      dob_select_pending_(false),
      dob_select_target_(ENABLE_DOB_DEFAULT),
      plotter_mode_(false),
      sta_connected_logged_(false),
      mdns_started_(false),
      station_chg_active_(false),
      station_current_ma_(0),
      last_station_chg_rx_ms_(0),
      comm_mux_(portMUX_INITIALIZER_UNLOCKED) {
}

bool RobotComm::begin(uint32_t baud_rate) {
    Serial.begin(baud_rate);
    delay(20);

    printHelpMenu();

    WiFi.persistent(false);
    WiFi.setAutoReconnect(false);
    WiFi.mode(WIFI_AP_STA);
    WiFi.disconnect(false, true);
    WiFi.setSleep(false);
    const char* ap_pass = (WIFI_AP_PASS[0] != '\0') ? WIFI_AP_PASS : nullptr;
    const bool ap_ok = WiFi.softAP(WIFI_AP_SSID, ap_pass, WIFI_AP_CHANNEL, 0, 4);
    WiFi.setTxPower(WIFI_POWER_15dBm);
    if (ap_ok) {
        Serial.printf("[WIFI-AP] SSID: %s | Sifre: %s | Panel: http://%s\n",
                      WIFI_AP_SSID,
                      ap_pass ? ap_pass : "(acik / sifresiz)",
                      WiFi.softAPIP().toString().c_str());
    } else {
        Serial.println("[WIFI-AP] UYARI: SoftAP baslatilamadi!");
    }

    if (WIFI_STA_SSID[0] != '\0') {
        WiFi.setAutoReconnect(true);
        WiFi.begin(WIFI_STA_SSID, WIFI_STA_PASS);
        Serial.printf("[WIFI-STA] '%s' agina arka planda baglaniliyor (bekleme yapilmaz)...\n",
                      WIFI_STA_SSID);
    }

    if (esp_now_init() != ESP_OK) {
        Serial.println("[ESP-NOW] Hata: ESP-NOW baslatilamadi! Yalnizca USB Seri / Wi-Fi AP devrede.");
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
    Serial.println("  [C] : Hareketsizlik Dogrulamali Jiroskop Kalibrasyonu (1 sn sabit)");
    Serial.println("  [E] : E-Stop Acil Durdurma Kilitle/Serbest Birak");
    Serial.println("  [T] : Telemetri Cikis Formatini Degistir (Okunur / Plotter)");
    Serial.println("  [+/-] : Statik Denge Acisi Ofseti +/-0.2 deg ([0]: Varsayilana Sifirla)");
    Serial.println("========================================================\n");
}

void RobotComm::update() {
    processSerialInput();
    processGlovePacket();
    processStationPacket();
    updateStaConnection();

    // Komut Zaman Asimi Emniyeti (CMD_TIMEOUT_MS)
    uint32_t now = millis();
    portENTER_CRITICAL(&comm_mux_);
    if (now - last_cmd_time_ms_ >= CMD_TIMEOUT_MS && (raw_target_v_ != 0.0f || raw_target_turn_ != 0.0f)) {
        raw_target_v_ = 0.0f;
        raw_target_turn_ = 0.0f;
    }
    portEXIT_CRITICAL(&comm_mux_);
}

void RobotComm::updateStaConnection() {
    if (WIFI_STA_SSID[0] == '\0') {
        return;
    }
    const bool connected = (WiFi.status() == WL_CONNECTED);
    if (connected && !sta_connected_logged_) {
        sta_connected_logged_ = true;
        Serial.printf("[WIFI-STA] Baglandi! Panel: http://%s  |  http://%s.local\n",
                      WiFi.localIP().toString().c_str(), WIFI_MDNS_HOST);
#ifdef ESP32
        if (!mdns_started_) {
            if (MDNS.begin(WIFI_MDNS_HOST)) {
                MDNS.addService("http", "tcp", WEB_SERVER_PORT);
                mdns_started_ = true;
                Serial.printf("[MDNS] Hazir: http://%s.local\n", WIFI_MDNS_HOST);
            }
        }
#endif
    } else if (!connected && sta_connected_logged_) {
        sta_connected_logged_ = false;
        Serial.println("[WIFI-STA] Baglanti koptu, yeniden baglaniliyor...");
    }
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
            case 'c':
            case 'C':
                requestGyroCalibrate();
                Serial.println("[CMD] Jiroskop kalibrasyon talebi gonderildi (robotu 1 sn sabit tutun)");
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
            // Eldiven el duzken 20 Hz STOP gonderir; otonom homing'i iptal etmez
            // ve auto-homing cooldown'ini uzatmaz (aktif hareket 1..4 iptal eder).
            raw_target_v_ = 0.0f;
            raw_target_turn_ = 0.0f;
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

void RobotComm::setRemoteDrive(float v_mps, float turn_rads) {
    if (!isfinite(v_mps)) v_mps = 0.0f;
    if (!isfinite(turn_rads)) turn_rads = 0.0f;
    if (v_mps > DRIVE_SPEED_MPS) v_mps = DRIVE_SPEED_MPS;
    if (v_mps < -DRIVE_SPEED_MPS) v_mps = -DRIVE_SPEED_MPS;
    if (turn_rads > TURN_SPEED_RADPS) turn_rads = TURN_SPEED_RADPS;
    if (turn_rads < -TURN_SPEED_RADPS) turn_rads = -TURN_SPEED_RADPS;

    const uint32_t now = millis();
    portENTER_CRITICAL(&comm_mux_);
    last_cmd_time_ms_ = now;
    raw_target_v_ = v_mps;
    raw_target_turn_ = turn_rads;
    manual_override_flag_ = true;
    portEXIT_CRITICAL(&comm_mux_);
}

void RobotComm::stopRemoteDriveOnly() {
    portENTER_CRITICAL(&comm_mux_);
    raw_target_v_ = 0.0f;
    raw_target_turn_ = 0.0f;
    portEXIT_CRITICAL(&comm_mux_);
}

void RobotComm::requestHoming() {
    const uint32_t now = millis();
    portENTER_CRITICAL(&comm_mux_);
    last_cmd_time_ms_ = now;
    homing_flag_ = true;
    portEXIT_CRITICAL(&comm_mux_);
}

void RobotComm::requestStartArm() {
    const uint32_t now = millis();
    portENTER_CRITICAL(&comm_mux_);
    last_cmd_time_ms_ = now;
    estop_flag_ = false;
    reset_flag_ = true;
    raw_target_v_ = 0.0f;
    raw_target_turn_ = 0.0f;
    has_glove_seq_ = false;
    portEXIT_CRITICAL(&comm_mux_);
}

void RobotComm::requestStopDisarm() {
    const uint32_t now = millis();
    portENTER_CRITICAL(&comm_mux_);
    last_cmd_time_ms_ = now;
    estop_flag_ = true;
    reset_flag_ = false;
    raw_target_v_ = 0.0f;
    raw_target_turn_ = 0.0f;
    portEXIT_CRITICAL(&comm_mux_);
}

void RobotComm::requestGyroCalibrate() {
    const uint32_t now = millis();
    portENTER_CRITICAL(&comm_mux_);
    last_cmd_time_ms_ = now;
    gyro_cal_flag_ = true;
    reset_flag_ = false;
    raw_target_v_ = 0.0f;
    raw_target_turn_ = 0.0f;
    portEXIT_CRITICAL(&comm_mux_);
}

bool RobotComm::consumeGyroCalibrateRequest() {
    portENTER_CRITICAL(&comm_mux_);
    bool val = gyro_cal_flag_;
    gyro_cal_flag_ = false;
    portEXIT_CRITICAL(&comm_mux_);
    return val;
}

void RobotComm::processStationPacket() {
    bool has_pkt = false;
    StationChargePacket_t pkt = {};
    portENTER_CRITICAL(&isr_pkt_mux_);
    if (new_station_pkt_received_) {
        pkt = latest_station_pkt_;
        new_station_pkt_received_ = false;
        has_pkt = true;
    }
    portEXIT_CRITICAL(&isr_pkt_mux_);

    if (!has_pkt || !verifyStationChecksum(pkt)) {
        return;
    }

    const uint32_t now = millis();
    portENTER_CRITICAL(&comm_mux_);
    station_chg_active_ = (pkt.charging != 0U);
    station_current_ma_ = pkt.current_ma;
    last_station_chg_rx_ms_ = (now != 0U) ? now : 1U;
    portEXIT_CRITICAL(&comm_mux_);
}

bool RobotComm::hasStationChargeTelemetry() const {
    portENTER_CRITICAL(&comm_mux_);
    const uint32_t now = millis();
    const bool fresh = (last_station_chg_rx_ms_ != 0U) &&
                       ((uint32_t)(now - last_station_chg_rx_ms_) <= STATION_CHG_TIMEOUT_MS);
    portEXIT_CRITICAL(&comm_mux_);
    return fresh;
}

bool RobotComm::isStationCharging() const {
    portENTER_CRITICAL(&comm_mux_);
    const uint32_t now = millis();
    const bool fresh = (last_station_chg_rx_ms_ != 0U) &&
                       ((uint32_t)(now - last_station_chg_rx_ms_) <= STATION_CHG_TIMEOUT_MS);
    const bool chg = fresh && station_chg_active_;
    portEXIT_CRITICAL(&comm_mux_);
    return chg;
}

uint16_t RobotComm::getStationCurrentMa() const {
    portENTER_CRITICAL(&comm_mux_);
    const uint32_t now = millis();
    const bool fresh = (last_station_chg_rx_ms_ != 0U) &&
                       ((uint32_t)(now - last_station_chg_rx_ms_) <= STATION_CHG_TIMEOUT_MS);
    const uint16_t ma = fresh ? station_current_ma_ : 0U;
    portEXIT_CRITICAL(&comm_mux_);
    return ma;
}

void RobotComm::clearEstopFlag() {
    portENTER_CRITICAL(&comm_mux_);
    estop_flag_ = false;
    portEXIT_CRITICAL(&comm_mux_);
}

void RobotComm::setPitchTrimStaticDeg(float deg) {
    if (!isfinite(deg)) return;
    if (deg > PITCH_TRIM_STATIC_LIMIT_DEG) deg = PITCH_TRIM_STATIC_LIMIT_DEG;
    if (deg < -PITCH_TRIM_STATIC_LIMIT_DEG) deg = -PITCH_TRIM_STATIC_LIMIT_DEG;
    portENTER_CRITICAL(&comm_mux_);
    pitch_trim_static_deg_ = deg;
    portEXIT_CRITICAL(&comm_mux_);
}

void RobotComm::requestControllerSelect(ControllerType_t ctrl) {
    portENTER_CRITICAL(&comm_mux_);
    ctrl_select_target_ = ctrl;
    ctrl_select_pending_ = true;
    portEXIT_CRITICAL(&comm_mux_);
}

bool RobotComm::consumeControllerSelect(ControllerType_t* out) {
    bool pending = false;
    portENTER_CRITICAL(&comm_mux_);
    if (ctrl_select_pending_) {
        if (out) *out = ctrl_select_target_;
        ctrl_select_pending_ = false;
        pending = true;
    }
    portEXIT_CRITICAL(&comm_mux_);
    return pending;
}

void RobotComm::requestDobSelect(bool enabled) {
    portENTER_CRITICAL(&comm_mux_);
    dob_select_target_ = enabled;
    dob_select_pending_ = true;
    portEXIT_CRITICAL(&comm_mux_);
}

bool RobotComm::consumeDobSelect(bool* out) {
    bool pending = false;
    portENTER_CRITICAL(&comm_mux_);
    if (dob_select_pending_) {
        if (out) *out = dob_select_target_;
        dob_select_pending_ = false;
        pending = true;
    }
    portEXIT_CRITICAL(&comm_mux_);
    return pending;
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
