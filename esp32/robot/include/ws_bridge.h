#ifndef WS_BRIDGE_H
#define WS_BRIDGE_H

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>
#include "robot_config.h"
#include "types.h"
#include "robot_comm.h"

#ifdef ESP32
#include <WebSocketsServer.h>
#endif

/**
 * ================================================================================
 * WEBSOCKET (PORT 81) TELEMETRI VE TELEOPERASYON KOPRUSU
 * ================================================================================
 * Mobil / masaustu uygulamanin ws://192.168.4.1:81 uzerinden baglanmasi icin:
 * - {"t":"ping","seq":17} -> {"t":"tel","seq":17,"bat":..,"chg":..,"tilt":..,"v":..,"state":"..."}
 * - {"t":"cmd","c":"fwd|back|left|right|stop|dock"} -> RobotComm arayuzu
 * - {"t":"test",...} -> yoksayilir
 * ================================================================================
 */

class WsBridge {
public:
    explicit WsBridge(uint16_t port = WS_SERVER_PORT);

    void setComm(RobotComm* comm);
    void updateLiveSnapshot(const IMUState_t& imu,
                            RobotMode_t mode,
                            float v_batt,
                            uint8_t ir_sensor_mask = 0U,
                            float cmd_v_mps = 0.0f,
                            float cmd_turn_radps = 0.0f,
                            int hw_chg_override = -1);
    bool formatTelemetryJson(char* out_buf, size_t out_cap, bool include_seq, long seq) const;
    bool handleTextMessage(const char* payload, size_t len, char* reply_buf, size_t reply_cap);

#ifdef ESP32
    void begin(RobotComm* comm);
    void loop();
#endif

private:
    uint16_t port_;
    RobotComm* comm_;
    mutable portMUX_TYPE mux_;
    float snap_pitch_deg_;
    RobotMode_t snap_mode_;
    float snap_v_batt_;
    uint8_t snap_ir_mask_;
    float snap_cmd_v_;
    float snap_cmd_turn_;
    int snap_chg_;

#ifdef ESP32
    WebSocketsServer ws_;
    uint32_t last_push_ms_;
    int last_pushed_chg_;
    static WsBridge* instance_;
    static void onWsEvent(uint8_t num, WStype_t type, uint8_t* payload, size_t length);
#endif

    static const char* modeToStr(RobotMode_t mode);
    static int irMaskToAppBits(uint8_t sensor_mask);
    static const char* motionToStr(RobotMode_t mode, float cmd_v, float cmd_turn);
};

#endif // WS_BRIDGE_H
