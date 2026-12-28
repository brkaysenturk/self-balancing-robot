#include "../include/ws_bridge.h"
#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef ESP32
WsBridge* WsBridge::instance_ = nullptr;
#endif

static bool isJsonSpace(char ch) {
    return ch == ' ' || ch == '\t' || ch == '\r' || ch == '\n';
}

static const char* findJsonKeyValue(const char* json, size_t len, const char* key) {
    if (!json || !key) {
        return nullptr;
    }
    const size_t key_len = strlen(key);
    size_t i = 0;
    while (i < len) {
        if (json[i] != '"') {
            i++;
            continue;
        }
        const size_t str_start = i + 1;
        size_t j = str_start;
        while (j < len) {
            if (json[j] == '\\' && (j + 1) < len) {
                j += 2;
                continue;
            }
            if (json[j] == '"') {
                break;
            }
            j++;
        }
        if (j >= len) {
            return nullptr;
        }
        const size_t str_len = j - str_start;
        i = j + 1;

        size_t k = i;
        while (k < len && isJsonSpace(json[k])) {
            k++;
        }
        if (k < len && json[k] == ':' && str_len == key_len &&
            memcmp(json + str_start, key, key_len) == 0) {
            k++;
            while (k < len && isJsonSpace(json[k])) {
                k++;
            }
            return (k < len) ? (json + k) : nullptr;
        }
    }
    return nullptr;
}

static bool extractJsonStringField(const char* json, size_t len, const char* key, char* out, size_t out_cap) {
    if (!out || out_cap == 0) {
        return false;
    }
    out[0] = '\0';
    const char* val = findJsonKeyValue(json, len, key);
    if (!val) {
        return false;
    }
    const char* end = json + len;
    if (val >= end || *val != '"') {
        return false;
    }
    val++;
    size_t w = 0;
    while (val < end && *val != '"') {
        if (*val == '\\' && (val + 1) < end) {
            val++;
        }
        if (w + 1 < out_cap) {
            out[w++] = *val;
        }
        val++;
    }
    if (val >= end || *val != '"') {
        out[0] = '\0';
        return false;
    }
    out[w] = '\0';
    return true;
}

static bool extractJsonIntField(const char* json, size_t len, const char* key, long* out) {
    if (!out) {
        return false;
    }
    const char* val = findJsonKeyValue(json, len, key);
    if (!val) {
        return false;
    }
    const char* end = json + len;
    char num_buf[32];
    size_t w = 0;
    if (val < end && (*val == '-' || *val == '+')) {
        num_buf[w++] = *val++;
    }
    const size_t digit_start = w;
    while (val < end && isdigit((unsigned char)*val) && w + 1 < sizeof(num_buf)) {
        num_buf[w++] = *val++;
    }
    if (w == digit_start) {
        return false;
    }
    num_buf[w] = '\0';
    char* parse_end = nullptr;
    const long parsed = strtol(num_buf, &parse_end, 10);
    if (parse_end == num_buf) {
        return false;
    }
    *out = parsed;
    return true;
}

WsBridge::WsBridge(uint16_t port)
    : port_(port),
      comm_(nullptr),
      mux_(portMUX_INITIALIZER_UNLOCKED),
      snap_pitch_deg_(0.0f),
      snap_mode_(MODE_DISARMED),
      snap_v_batt_(V_BATTERY_NOMINAL),
      snap_ir_mask_(0U),
      snap_cmd_v_(0.0f),
      snap_cmd_turn_(0.0f),
      snap_chg_(0)
#ifdef ESP32
      ,
      ws_(port),
      last_push_ms_(0U),
      last_pushed_chg_(-1)
#endif
{
}

void WsBridge::setComm(RobotComm* comm) {
    comm_ = comm;
}

void WsBridge::updateLiveSnapshot(const IMUState_t& imu,
                                  RobotMode_t mode,
                                  float v_batt,
                                  uint8_t ir_sensor_mask,
                                  float cmd_v_mps,
                                  float cmd_turn_radps,
                                  int hw_chg_override) {
    portENTER_CRITICAL(&mux_);
    snap_pitch_deg_ = imu.pitch_deg;
    snap_mode_ = mode;
    snap_v_batt_ = v_batt;
    snap_ir_mask_ = ir_sensor_mask;
    snap_cmd_v_ = cmd_v_mps;
    snap_cmd_turn_ = cmd_turn_radps;
    snap_chg_ = (hw_chg_override >= 0) ? (hw_chg_override ? 1 : 0) : ((mode == MODE_DOCKED) ? 1 : 0);
    portEXIT_CRITICAL(&mux_);
}

const char* WsBridge::modeToStr(RobotMode_t mode) {
    switch (mode) {
        case MODE_DISARMED:  return "DISARMED";
        case MODE_BALANCING: return "BALANCING";
        case MODE_DRIVING:   return "DRIVING";
        case MODE_TURNING:   return "TURNING";
        case MODE_HOMING:    return "HOMING";
        case MODE_DOCKED:    return "DOCKED";
        case MODE_ESTOP:     return "ESTOP";
        default:             return "UNKNOWN";
    }
}

int WsBridge::irMaskToAppBits(uint8_t sensor_mask) {
    const bool left_eye = (sensor_mask & 0x03U) != 0U;
    const bool right_eye = (sensor_mask & 0x0CU) != 0U;
    if (left_eye && right_eye) return 2; // Orta
    if (left_eye) return 1;              // Sol
    if (right_eye) return 4;             // Sag
    return 0;                            // Yok
}

const char* WsBridge::motionToStr(RobotMode_t mode, float cmd_v, float cmd_turn) {
    if (mode == MODE_DISARMED || mode == MODE_ESTOP || mode == MODE_DOCKED) {
        return "idle";
    }
    if (fabsf(cmd_v) > 0.02f) {
        return (cmd_v > 0.0f) ? "fwd" : "back";
    }
    if (fabsf(cmd_turn) > 0.05f) {
        return (cmd_turn < 0.0f) ? "left" : "right";
    }
    return "idle";
}

bool WsBridge::formatTelemetryJson(char* out_buf, size_t out_cap, bool include_seq, long seq) const {
    if (!out_buf || out_cap == 0) {
        return false;
    }

    float pitch_deg = 0.0f;
    RobotMode_t mode = MODE_DISARMED;
    float v_batt = V_BATTERY_NOMINAL;
    uint8_t ir_mask = 0U;
    float cmd_v = 0.0f;
    float cmd_turn = 0.0f;
    int chg = 0;
    portENTER_CRITICAL(&mux_);
    pitch_deg = snap_pitch_deg_;
    mode = snap_mode_;
    v_batt = snap_v_batt_;
    ir_mask = snap_ir_mask_;
    cmd_v = snap_cmd_v_;
    cmd_turn = snap_cmd_turn_;
    chg = snap_chg_;
    portEXIT_CRITICAL(&mux_);

    if (!isfinite(v_batt)) {
        v_batt = V_BATTERY_NOMINAL;
    }
    const float denom = VBAT_FULL_VOLTS - VBAT_EMPTY_VOLTS;
    float pct = (denom > 0.0f) ? ((v_batt - VBAT_EMPTY_VOLTS) / denom) * 100.0f : 0.0f;
    if (pct < 0.0f) pct = 0.0f;
    if (pct > 100.0f) pct = 100.0f;
    const int bat = (int)lroundf(pct);

    float tilt = isfinite(pitch_deg) ? pitch_deg : 0.0f;
    if (tilt > -0.05f && tilt < 0.05f) {
        tilt = 0.0f;
    }

    const int ir = irMaskToAppBits(ir_mask);
    const char* mot = motionToStr(mode, cmd_v, cmd_turn);
    const int dock = (mode == MODE_DOCKED || (ir_mask & 0x10U) != 0U) ? 1 : 0;

    int n = 0;
    if (include_seq) {
        n = snprintf(
            out_buf,
            out_cap,
            "{\"t\":\"tel\",\"seq\":%ld,\"bat\":%d,\"chg\":%d,\"tilt\":%.1f,\"v\":%.1f,\"ir\":%d,\"mot\":\"%s\",\"dock\":%d,\"state\":\"%s\"}",
            seq,
            bat,
            chg,
            tilt,
            v_batt,
            ir,
            mot,
            dock,
            modeToStr(mode)
        );
    } else {
        n = snprintf(
            out_buf,
            out_cap,
            "{\"t\":\"tel\",\"bat\":%d,\"chg\":%d,\"tilt\":%.1f,\"v\":%.1f,\"ir\":%d,\"mot\":\"%s\",\"dock\":%d,\"state\":\"%s\"}",
            bat,
            chg,
            tilt,
            v_batt,
            ir,
            mot,
            dock,
            modeToStr(mode)
        );
    }
    return (n > 0 && (size_t)n < out_cap);
}

bool WsBridge::handleTextMessage(const char* payload, size_t len, char* reply_buf, size_t reply_cap) {
    if (!payload || len == 0) {
        return false;
    }

    char msg_type[16];
    if (!extractJsonStringField(payload, len, "t", msg_type, sizeof(msg_type))) {
        return false;
    }

    if (strcmp(msg_type, "ping") == 0) {
        long seq = 0;
        extractJsonIntField(payload, len, "seq", &seq);
        return formatTelemetryJson(reply_buf, reply_cap, true, seq);
    }

    if (strcmp(msg_type, "cmd") == 0) {
        char cmd[16];
        if (!extractJsonStringField(payload, len, "c", cmd, sizeof(cmd)) || !comm_) {
            return false;
        }
        if (strcmp(cmd, "fwd") == 0) {
            comm_->setRemoteDrive(DRIVE_SPEED_MPS, 0.0f);
        } else if (strcmp(cmd, "back") == 0) {
            comm_->setRemoteDrive(-DRIVE_SPEED_MPS, 0.0f);
        } else if (strcmp(cmd, "left") == 0) {
            comm_->setRemoteDrive(0.0f, -TURN_SPEED_RADPS);
        } else if (strcmp(cmd, "right") == 0) {
            comm_->setRemoteDrive(0.0f, TURN_SPEED_RADPS);
        } else if (strcmp(cmd, "stop") == 0) {
            comm_->setRemoteDrive(0.0f, 0.0f);
        } else if (strcmp(cmd, "dock") == 0) {
            comm_->requestHoming();
        } else if (strcmp(cmd, "arm") == 0) {
            comm_->requestStartArm();
        } else if (strcmp(cmd, "disarm") == 0) {
            comm_->requestStopDisarm();
        } else if (strcmp(cmd, "cal") == 0) {
            comm_->requestGyroCalibrate();
        }
        return false;
    }

    // "test" ve bilinmeyen mesaj tipleri sessizce yoksayilir
    return false;
}

#ifdef ESP32
void WsBridge::begin(RobotComm* comm) {
    comm_ = comm;
    instance_ = this;
    ws_.begin();
    ws_.onEvent(onWsEvent);
    Serial.printf("[WS] WebSocket sunucusu hazir: ws://%s:%u\n",
                  WiFi.softAPIP().toString().c_str(),
                  (unsigned)port_);
}

void WsBridge::loop() {
    ws_.loop();
    if (ws_.connectedClients() > 0) {
        int cur_chg = 0;
        portENTER_CRITICAL(&mux_);
        cur_chg = snap_chg_;
        portEXIT_CRITICAL(&mux_);

        const uint32_t now_ms = millis();
        const bool chg_changed = (last_pushed_chg_ != -1) && (cur_chg != last_pushed_chg_);
        if (chg_changed || (now_ms - last_push_ms_) >= WS_TELEMETRY_PUSH_MS) {
            char msg[256];
            if (formatTelemetryJson(msg, sizeof(msg), false, 0)) {
                ws_.broadcastTXT(msg);
                last_push_ms_ = now_ms;
                last_pushed_chg_ = cur_chg;
            }
        }
    } else {
        last_pushed_chg_ = -1;
    }
}

void WsBridge::onWsEvent(uint8_t num, WStype_t type, uint8_t* payload, size_t length) {
    if (!instance_) {
        return;
    }
    switch (type) {
        case WStype_CONNECTED:
            Serial.printf("[WS] Istemci #%u baglandi\n", (unsigned)num);
            break;
        case WStype_DISCONNECTED:
            if (instance_->comm_) {
                instance_->comm_->stopRemoteDriveOnly();
            }
            break;
        case WStype_TEXT: {
            char reply[256];
            if (instance_->handleTextMessage(reinterpret_cast<const char*>(payload),
                                             length,
                                             reply,
                                             sizeof(reply))) {
                instance_->ws_.sendTXT(num, reply);
            }
            break;
        }
        default:
            break;
    }
}
#endif
