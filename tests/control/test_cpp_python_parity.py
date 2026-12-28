"""Python ve ESP32 C++ kontrol/fuzyon/DOB siniflari arasinda sayisal eslik (parity) testi."""

from __future__ import annotations

import json
import math
import os
from pathlib import Path
import shutil
import subprocess

import pytest

from self_balancing_robot import (
    CONFIG,
    ControlConfig,
    DisturbanceObserver,
    LQIController,
    PIDController,
    RobotConfig,
    SensorFusion,
)

ROOT = Path(__file__).resolve().parents[2]
ESP_INC = ROOT / "esp32" / "robot" / "include"
ESP_SRC = ROOT / "esp32" / "robot" / "src"


def _require_gpp() -> str:
    gpp = shutil.which("g++")
    if gpp is None:
        if os.environ.get("REQUIRE_CPP_PARITY") == "1":
            pytest.fail("REQUIRE_CPP_PARITY=1 ancak host g++ derleyicisi PATH uzerinde bulunamadi!")
        pytest.skip("Host g++ derleyicisi bulunamadi")
    return gpp

CPP_HARNESS = r"""
#include <cmath>
#include <cstdio>
#include <cstring>
#include "robot_config.h"
#include "types.h"
#include "sensor_fusion.h"
#include "disturbance_observer.h"
#include "pid_controller.h"
#include "lqi_controller.h"

static void updateOdo(OdometryState_t& odo, float omega_l, float omega_r, float dt, float pitch_rate) {
    float raw_vel = 0.5f * (omega_l + omega_r) * WHEEL_RADIUS_M + WHEEL_RADIUS_M * pitch_rate;
    odo.omega_left_rads = omega_l;
    odo.omega_right_rads = omega_r;
    odo.linear_velocity_mps = raw_vel;
    odo.filtered_vel_mps = (1.0f - ODOMETRY_VEL_ALPHA) * odo.filtered_vel_mps + ODOMETRY_VEL_ALPHA * raw_vel;
    odo.linear_position_m += raw_vel * dt;
    float raw_turn = 0.5f * (omega_l - omega_r);
    odo.yaw_diff_rad += raw_turn * dt;
    odo.turn_omega_rads = (1.0f - TURN_OMEGA_ALPHA) * odo.turn_omega_rads + TURN_OMEGA_ALPHA * raw_turn;
}

int main() {
    const float dt = 0.01f;
    std::printf("{\n");

    // 1. SensorFusion (+pitch_fwd)
    SensorFusion sf;
    sf.update(0.0f, 0.0f, 9.81f, dt, 0.0f);
    for (int i = 0; i < 40; ++i) {
        float ax = (i < 20) ? 0.02f : -0.015f;
        float gx = 0.015f + 0.25f * sinf(0.15f * i);
        float ay = 9.81f * sinf(0.04f) - ax * cosf(0.04f) - IMU_HEIGHT_M * (gx - 0.015f);
        sf.update(gx, ay, 9.81f * cosf(0.04f), dt, ax);
    }
    std::printf("  \"sf_pitch\": %.9f, \"sf_rate\": %.9f, \"sf_bias\": %.9f,\n",
                sf.getPitchRad(), sf.getFilteredRateRadS(), sf.getGyroBiasRadS());

    // 2. DisturbanceObserver (normal + saturation anti-windup)
    DisturbanceObserver dob;
    dob.setEnabled(true, 0.1f, 0.05f);
    float dob_out = 0.0f;
    float v = 0.1f;
    for (int i = 0; i < 150; ++i) {
        v += (0.08f / DOB_C_V) * dt;
        dob_out = dob.update(v, 0.0f, 0.0f, dt);
    }
    for (int i = 0; i < 30; ++i) {
        dob_out = dob.update(v, 0.0f, 0.0f, dt);
    }
    std::printf("  \"dob_out\": %.9f,\n", dob_out);

    // 3. PIDController: DOB-OFF driving trim -> left/right turn -> straight yaw clamp -> sliding reanchor -> headroom=0 saturation
    // Emit per-step outputs as JSON arrays so Python asserts EVERY step (not just the final step).
    PIDController pid_off;
    OdometryState_t odo_off = {};
    ControllerOutput_t out_off = {};
    pid_off.setDobEnabled(false, 0.0f, 0.0f);
    std::printf("  \"pid_off\": [\n");
    for (int i = 0; i < 110; ++i) {
        float pitch = 0.025f;
        float rate = 0.03f;
        float tgt_v = 0.0f;
        float des_v = 0.0f;
        float trn = 0.0f;
        float ol = 0.0f;
        float or_ = 0.0f;
        if (i >= 10 && i < 40) {
            tgt_v = 0.18f; des_v = 0.18f;  // DOB OFF + ramp_settled -> exercises driving trim
        } else if (i >= 40 && i < 55) {
            trn = -0.90f;  // Sola donus
        } else if (i >= 55 && i < 70) {
            trn = 0.90f;   // Donus yon degisimi
        } else if (i >= 70 && i < 90) {
            // Duz gidis/durus hizli suruklenme -> applySlidingReanchor + yaw_hold_max_err
            ol = 8.0f; or_ = 7.6f;
        } else if (i >= 90) {
            // Asiri egimde denge doyumu -> headroom=0 donus baskilamasi
            pitch = 0.45f; trn = 0.90f;
        }
        if (i < 70 || i >= 90) {
            ol = (des_v / WHEEL_RADIUS_M) + trn;
            or_ = (des_v / WHEEL_RADIUS_M) - trn;
        }
        updateOdo(odo_off, ol, or_, dt, rate);
        pid_off.compute(pitch, rate, tgt_v, des_v, trn, odo_off, dt, &out_off, 11.4f);
        std::printf("    [%.6f, %.6f, %d, %d]%s\n",
                    out_off.v_left_volts, out_off.v_right_volts, out_off.pwm_left, out_off.pwm_right,
                    (i + 1 < 110) ? "," : "");
    }
    std::printf("  ],\n");

    // 4. PIDController with DOB ON
    PIDController pid;
    OdometryState_t odo_pid = {};
    ControllerOutput_t out_pid = {};
    pid.setDobEnabled(true, 0.0f, 0.0f);
    std::printf("  \"pid_dob\": [\n");
    for (int i = 0; i < 80; ++i) {
        float tgt_v = (i >= 20 && i < 50) ? 0.18f : 0.0f;
        float des_v = (i >= 20 && i < 50) ? 0.20f : 0.0f;
        float trn = (i >= 50 && i < 65) ? 0.90f : 0.0f;
        float ol = (des_v / WHEEL_RADIUS_M) + trn;
        float or_ = (des_v / WHEEL_RADIUS_M) - trn;
        updateOdo(odo_pid, ol, or_, dt, 0.03f);
        pid.compute(0.025f, 0.03f, tgt_v, des_v, trn, odo_pid, dt, &out_pid, 11.4f);
        std::printf("    [%.6f, %.6f, %d, %d]%s\n",
                    out_pid.v_left_volts, out_pid.v_right_volts, out_pid.pwm_left, out_pid.pwm_right,
                    (i + 1 < 80) ? "," : "");
    }
    std::printf("  ],\n");

    // 5. Multi-step LQIController + bumpless handoff from PID:
    //    hold (DOB ON 0.5x) -> DOB OFF driving trim -> saturation anti-windup -> left/right turn -> hold
    LQIController lqi;
    OdometryState_t odo_lqi = odo_pid;
    ControllerOutput_t out_lqi = {};
    lqi.syncFromPID(pid);
    std::printf("  \"lqi_steps\": [\n");
    for (int i = 0; i < 70; ++i) {
        if (i == 15) {
            lqi.setDobEnabled(false, odo_lqi.linear_velocity_mps, 0.03f);
        }
        float pitch = (i >= 35 && i < 45) ? 0.22f : 0.025f;
        float tgt_v = (i >= 15 && i < 45) ? 0.18f : 0.0f;
        float des_v = (i >= 15 && i < 45) ? 0.18f : 0.0f;
        float trn = (i >= 45 && i < 55) ? -0.90f : ((i >= 55 && i < 65) ? 0.90f : 0.0f);
        float ol = (des_v / WHEEL_RADIUS_M) + trn;
        float or_ = (des_v / WHEEL_RADIUS_M) - trn;
        updateOdo(odo_lqi, ol, or_, dt, 0.03f);
        lqi.compute(pitch, 0.03f, tgt_v, des_v, trn, odo_lqi, dt, &out_lqi, 11.4f);
        std::printf("    [%.6f, %.6f, %d, %d]%s\n",
                    out_lqi.v_left_volts, out_lqi.v_right_volts, out_lqi.pwm_left, out_lqi.pwm_right,
                    (i + 1 < 70) ? "," : "");
    }
    std::printf("  ],\n");

    // Handoff back to PID
    pid.syncFromLQI(lqi);
    pid.compute(0.025f, 0.03f, 0.0f, 0.0f, 0.0f, odo_lqi, dt, &out_pid, 11.4f);
    std::printf("  \"back_vl\": %.9f, \"back_vr\": %.9f\n",
                out_pid.v_left_volts, out_pid.v_right_volts);
    std::printf("}\n");
    return 0;
}
"""


@pytest.mark.slow
@pytest.mark.integration
def test_esp32_cpp_and_python_controllers_match(tmp_path: Path):
    _require_gpp()
    harness_cpp = tmp_path / "parity_harness.cpp"
    harness_exe = tmp_path / "parity_harness.exe"
    harness_cpp.write_text(CPP_HARNESS, encoding="utf-8")

    cmd = [
        "g++",
        "-std=c++17",
        "-O2",
        f"-I{ESP_INC}",
        str(harness_cpp),
        str(ESP_SRC / "sensor_fusion.cpp"),
        str(ESP_SRC / "disturbance_observer.cpp"),
        str(ESP_SRC / "pid_controller.cpp"),
        str(ESP_SRC / "lqi_controller.cpp"),
        "-o",
        str(harness_exe),
    ]
    res = subprocess.run(cmd, capture_output=True, text=True, check=False)
    assert res.returncode == 0, f"C++ compile failed:\n{res.stderr}"

    run = subprocess.run([str(harness_exe)], capture_output=True, text=True, check=True)
    cpp = json.loads(run.stdout)

    dt = 0.01
    # 1. SensorFusion (Webots frame = -pitch_fwd)
    sf = SensorFusion.from_config(CONFIG)
    sf.update(0.0, 0.0, 9.81, dt, 0.0)
    for i in range(40):
        ax = 0.02 if i < 20 else -0.015
        gx = 0.015 + 0.25 * math.sin(0.15 * i)
        ay_cpp = 9.81 * math.sin(0.04) - ax * math.cos(0.04) - CONFIG.fusion.imu_height_m * (gx - 0.015)
        sf.update(-gx, -ay_cpp, 9.81 * math.cos(0.04), dt, linear_accel_y=ax)

    assert -sf.pitch_est == pytest.approx(cpp["sf_pitch"], abs=1e-4)
    assert -sf.filtered_rate == pytest.approx(cpp["sf_rate"], abs=1e-4)
    assert -sf.gyro_bias == pytest.approx(cpp["sf_bias"], abs=1e-4)

    # 2. DisturbanceObserver (both produce +d_theta_fwd)
    dob = DisturbanceObserver(RobotConfig(control=ControlConfig(enable_dob=False)))
    dob.set_enabled(True, v_raw=0.1, pitch_rate=-0.05)
    v = 0.1
    dob_out = 0.0
    for _ in range(150):
        v += (0.08 / CONFIG.control.dob_c_v) * dt
        dob_out = dob.update(v, 0.0, 0.0, dt)
    for _ in range(30):
        dob_out = dob.update(v, 0.0, 0.0, dt)
    assert dob_out == pytest.approx(cpp["dob_out"], abs=1e-4)

    # 3. PIDController (DOB OFF: driving trim + L/R turn + straight clamp + sliding reanchor + headroom=0)
    pid_off = PIDController(CONFIG)
    pid_off.dob.set_enabled(False, 0.0, 0.0)
    assert len(cpp["pid_off"]) == 110
    for i in range(110):
        pitch = 0.025
        rate = 0.03
        tgt_v = 0.0
        des_v = 0.0
        trn = 0.0
        if 10 <= i < 40:
            tgt_v = 0.18
            des_v = 0.18
        elif 40 <= i < 55:
            trn = -0.90
        elif 55 <= i < 70:
            trn = 0.90
        elif 70 <= i < 90:
            ol_cpp, or_cpp = 8.0, 7.6
        elif i >= 90:
            pitch = 0.45
            trn = 0.90
        if i < 70 or i >= 90:
            ol_cpp = (des_v / CONFIG.mechanics.wheel_radius) + trn
            or_cpp = (des_v / CONFIG.mechanics.wheel_radius) - trn
        pid_off.update_odometry(-ol_cpp, -or_cpp, dt, pitch_rate=-rate)
        v_l, v_r, pwm_l, pwm_r = pid_off.compute(-pitch, -rate, tgt_v, des_v, trn, dt, v_battery_meas=11.4)
        c_vl, c_vr, c_pl, c_pr = cpp["pid_off"][i]
        assert -v_l == pytest.approx(c_vl, abs=1.5e-3), f"pid_off step {i} vl mismatch"
        assert -v_r == pytest.approx(c_vr, abs=1.5e-3), f"pid_off step {i} vr mismatch"
        assert abs(-pwm_l - c_pl) <= 1, f"pid_off step {i} pwm_l mismatch"
        assert abs(-pwm_r - c_pr) <= 1, f"pid_off step {i} pwm_r mismatch"

    # 4. PIDController (DOB ON, per-step Webots omega = -omega_cpp, voltage = -voltage_cpp)
    pid = PIDController(CONFIG)
    pid.dob.set_enabled(True, 0.0, 0.0)
    assert len(cpp["pid_dob"]) == 80
    for i in range(80):
        tgt_v = 0.18 if 20 <= i < 50 else 0.0
        des_v = 0.20 if 20 <= i < 50 else 0.0
        trn = 0.90 if 50 <= i < 65 else 0.0
        ol_cpp = (des_v / CONFIG.mechanics.wheel_radius) + trn
        or_cpp = (des_v / CONFIG.mechanics.wheel_radius) - trn
        pid.update_odometry(-ol_cpp, -or_cpp, dt, pitch_rate=-0.03)
        v_l, v_r, pwm_l, pwm_r = pid.compute(-0.025, -0.03, tgt_v, des_v, trn, dt, v_battery_meas=11.4)
        c_vl, c_vr, c_pl, c_pr = cpp["pid_dob"][i]
        assert -v_l == pytest.approx(c_vl, abs=1.5e-3), f"pid_dob step {i} vl mismatch"
        assert -v_r == pytest.approx(c_vr, abs=1.5e-3), f"pid_dob step {i} vr mismatch"
        assert abs(-pwm_l - c_pl) <= 1, f"pid_dob step {i} pwm_l mismatch"
        assert abs(-pwm_r - c_pr) <= 1, f"pid_dob step {i} pwm_r mismatch"

    # 5. Multi-step LQIController (DOB ON 0.5x -> DOB OFF driving -> saturation -> turn -> hold)
    lqi = LQIController(CONFIG)
    lqi.sync_from(pid)
    assert len(cpp["lqi_steps"]) == 70
    for i in range(70):
        if i == 15:
            lqi.dob.set_enabled(False, v_raw=lqi.raw_vel, pitch_rate=-0.03)
        pitch = 0.22 if 35 <= i < 45 else 0.025
        tgt_v = 0.18 if 15 <= i < 45 else 0.0
        des_v = 0.18 if 15 <= i < 45 else 0.0
        trn = -0.90 if 45 <= i < 55 else (0.90 if 55 <= i < 65 else 0.0)
        ol_cpp = (des_v / CONFIG.mechanics.wheel_radius) + trn
        or_cpp = (des_v / CONFIG.mechanics.wheel_radius) - trn
        lqi.update_odometry(-ol_cpp, -or_cpp, dt, pitch_rate=-0.03)
        v_l_lqi, v_r_lqi, pwm_l_lqi, pwm_r_lqi = lqi.compute(
            -pitch, -0.03, tgt_v, des_v, trn, dt, v_battery_meas=11.4
        )
        c_vl, c_vr, c_pl, c_pr = cpp["lqi_steps"][i]
        assert -v_l_lqi == pytest.approx(c_vl, abs=1.5e-3), f"lqi step {i} vl mismatch"
        assert -v_r_lqi == pytest.approx(c_vr, abs=1.5e-3), f"lqi step {i} vr mismatch"
        assert abs(-pwm_l_lqi - c_pl) <= 1, f"lqi step {i} pwm_l mismatch"
        assert abs(-pwm_r_lqi - c_pr) <= 1, f"lqi step {i} pwm_r mismatch"

    pid.sync_from(lqi)
    v_l_back, v_r_back, _, _ = pid.compute(
        -0.025, -0.03, 0.0, 0.0, 0.0, dt, v_battery_meas=11.4
    )
    assert -v_l_back == pytest.approx(cpp["back_vl"], abs=1e-3)
    assert -v_r_back == pytest.approx(cpp["back_vr"], abs=1e-3)


_ARDUINO_STUB_H = r"""
#pragma once
#include <cstdint>
#include <cstddef>
#include <cstring>
#include <cstdio>
#include <cstdarg>

#define IRAM_ATTR
#define DRAM_ATTR
#define INPUT 0
#define INPUT_PULLUP 1
#define OUTPUT 2
#define LOW 0
#define HIGH 1
#define CHANGE 1

typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(m) ((void)(m))
#define portEXIT_CRITICAL(m)  ((void)(m))
#define portENTER_CRITICAL_ISR(m) ((void)(m))
#define portEXIT_CRITICAL_ISR(m)  ((void)(m))

extern uint32_t g_stub_millis;
extern int64_t  g_stub_micros;
extern int      g_pin_levels[64];
extern int      g_pwm_duties[64];

inline uint32_t millis() { return g_stub_millis; }
inline int64_t  esp_timer_get_time() { return g_stub_micros; }
inline void     delay(uint32_t ms) { g_stub_millis += ms; g_stub_micros += (int64_t)ms * 1000LL; }
inline void     pinMode(int, int) {}
inline void     digitalWrite(int pin, int val) { if (pin >= 0 && pin < 64) g_pin_levels[pin] = val; }
inline int      digitalRead(int pin) { return (pin >= 0 && pin < 64) ? g_pin_levels[pin] : HIGH; }
inline int      digitalPinToInterrupt(int pin) { return pin; }
inline void     attachInterrupt(int, void (*)(), int) {}
inline void     ledcSetup(int, uint32_t, uint8_t) {}
inline void     ledcAttachPin(int, int) {}
inline void     ledcWrite(int ch, uint32_t duty) { if (ch >= 0 && ch < 64) g_pwm_duties[ch] = (int)duty; }

struct StubSerial {
    char buf[128] = {};
    size_t len = 0;
    size_t idx = 0;
    void push(const char* s) { len = std::strlen(s); std::memcpy(buf, s, len); idx = 0; }
    void begin(uint32_t) {}
    int available() { return (idx < len) ? (int)(len - idx) : 0; }
    int read() { return (idx < len) ? (unsigned char)buf[idx++] : -1; }
    void println(const char*) {}
    void printf(const char*, ...) {}
};
extern StubSerial Serial;
"""

_SOC_GPIO_STUB_H = r"""
#pragma once
#include <cstdint>
struct StubGpioReg {
    uint32_t in = 0;
    struct { uint32_t val = 0; } in1;
};
extern StubGpioReg GPIO;
"""

_WIRE_STUB_H = r"""
#pragma once
#include <cstdint>
#include <cstddef>
struct StubWire {
    uint8_t regs[256] = {};
    uint8_t cur_reg = 0;
    bool fail_next = false;
    int16_t gyro_seq[16] = {};
    size_t gyro_seq_len = 0;
    size_t gyro_seq_idx = 0;
    uint8_t tx_buf[16] = {};
    size_t tx_pos = 0;
    size_t tx_len = 0;
    void begin(int, int, uint32_t) {}
    void setTimeOut(uint16_t) {}
    void beginTransmission(uint8_t) {}
    void write(uint8_t v) { cur_reg = v; }
    uint8_t endTransmission(bool = true) { return fail_next ? 1 : 0; }
    int requestFrom(int, int len) {
        if (fail_next) return 0;
        tx_pos = 0;
        tx_len = (size_t)len;
        if (len == 1) {
            tx_buf[0] = regs[cur_reg];
        } else {
            for (int i = 0; i < len && i < 16; ++i) tx_buf[i] = regs[(uint8_t)(cur_reg + i)];
            if (cur_reg == 0x3B && len == 14 && gyro_seq_len > 0) {
                int16_t gx = gyro_seq[gyro_seq_idx % gyro_seq_len];
                gyro_seq_idx++;
                tx_buf[8] = (uint8_t)((gx >> 8) & 0xFF);
                tx_buf[9] = (uint8_t)(gx & 0xFF);
            }
        }
        return len;
    }
    uint8_t read() { return (tx_pos < tx_len) ? tx_buf[tx_pos++] : 0; }
};
extern StubWire Wire;
"""

_WIFI_STUB_H = r"""
#pragma once
#include <cstdint>
#include <string>
#define WIFI_STA 0
#define WIFI_AP_STA 3
#define WL_CONNECTED 3
#define WIFI_POWER_15dBm 60
struct StubIP {
    std::string toString() const { return "192.168.4.1"; }
};
struct StubWiFi {
    void mode(int) {}
    void persistent(bool) {}
    void setSleep(bool) {}
    void setAutoReconnect(bool) {}
    void begin(const char*, const char*) {}
    int status() const { return 0; }
    void disconnect(bool = false, bool = false) {}
    void setTxPower(int) {}
    bool softAP(const char*, const char*, int = 1, int = 0, int = 4) { return true; }
    StubIP softAPIP() const { return {}; }
    StubIP localIP() const { return {}; }
    void macAddress(uint8_t mac[6]) { for (int i = 0; i < 6; ++i) mac[i] = (uint8_t)i; }
};
extern StubWiFi WiFi;
"""

_ESPNOW_STUB_H = r"""
#pragma once
#include <cstdint>
#define ESP_OK 0
inline int esp_now_init() { return ESP_OK; }
template <typename Cb> inline void esp_now_register_recv_cb(Cb) {}
"""

_DRIVERS_HARNESS_CPP = r"""
#include <cassert>
#include <cmath>
#include <cstdio>
#include "soc/gpio_struct.h"
#include "robot_comm.h"
#include "ws_bridge.h"
#include "ir_homing.h"
#include "encoder_reader.h"
#include "motor_driver.h"
#include "mpu6050_driver.h"

uint32_t g_stub_millis = 1000u;
int64_t  g_stub_micros = 1000000LL;
int      g_pin_levels[64] = {};
int      g_pwm_duties[64] = {};
StubSerial Serial;
StubGpioReg GPIO;
StubWire Wire;
StubWiFi WiFi;

static void setGpioPin(int pin, int level) {
    if (pin >= 32) {
        if (level) GPIO.in1.val |= (1u << (pin - 32));
        else GPIO.in1.val &= ~(1u << (pin - 32));
    } else {
        if (level) GPIO.in |= (1u << pin);
        else GPIO.in &= ~(1u << pin);
    }
}

static uint8_t gloveCsum(const GlovePacket_t& p) {
    return (uint8_t)(p.command_id ^ (uint8_t)p.hand_pitch_deg ^ (uint8_t)p.hand_roll_deg ^ (uint8_t)(p.sequence_num & 0xFFu));
}

int main() {
    // 1. robot_comm.cpp: packed size, checksum, seq replay/reboot, 600ms timeout, serial teleop & +/-10 deg clamp
    static_assert(sizeof(GlovePacket_t) == 8, "GlovePacket_t must stay 8 bytes");
    RobotComm comm;
    GlovePacket_t p1 = {1, 0, 0, 0, 10};
    p1.checksum = gloveCsum(p1);
    RobotComm::onDataRecv(nullptr, reinterpret_cast<const uint8_t*>(&p1), (int)sizeof(p1));
    comm.update();
    TeleopCommand_t tcmd = {};
    float tv = 0.0f, tt = 0.0f;
    comm.getSmoothedCommand(&tv, &tt, &tcmd);
    assert(fabsf(tcmd.desired_velocity - DRIVE_SPEED_MPS) < 1e-4f && tv > 0.0f);
    assert(comm.consumeManualOverride());

    // Eldiven 20 Hz STOP paketi manual_override_flag_ set etmemeli (homing/cooldown bozulmasin)
    GlovePacket_t p_stop = {0, 0, 0, 0, 11};
    p_stop.checksum = gloveCsum(p_stop);
    RobotComm::onDataRecv(nullptr, reinterpret_cast<const uint8_t*>(&p_stop), (int)sizeof(p_stop));
    comm.update();
    comm.getSmoothedCommand(&tv, &tt, &tcmd);
    assert(!comm.consumeManualOverride());
    assert(fabsf(tcmd.desired_velocity) < 1e-6f);

    // Sonraki sequence kontrolleri icin tekrar ileri surus komutu gonder (seq=12)
    GlovePacket_t p_fwd2 = {1, 0, 0, 0, 12};
    p_fwd2.checksum = gloveCsum(p_fwd2);
    RobotComm::onDataRecv(nullptr, reinterpret_cast<const uint8_t*>(&p_fwd2), (int)sizeof(p_fwd2));
    comm.update();
    comm.getSmoothedCommand(&tv, &tt, &tcmd);
    assert(fabsf(tcmd.desired_velocity - DRIVE_SPEED_MPS) < 1e-4f);
    assert(comm.consumeManualOverride());

    // Eski sequence replay reddedilmeli (seq=9 -> deselected, hız değişmez)
    GlovePacket_t p_old = {2, 0, 0, 0, 9};
    p_old.checksum = gloveCsum(p_old);
    RobotComm::onDataRecv(nullptr, reinterpret_cast<const uint8_t*>(&p_old), (int)sizeof(p_old));
    comm.update();
    comm.getSmoothedCommand(&tv, &tt, &tcmd);
    assert(fabsf(tcmd.desired_velocity - DRIVE_SPEED_MPS) < 1e-4f);

    // Bozuk checksum reddedilmeli
    GlovePacket_t p_bad = {2, 0, 0, (uint8_t)(gloveCsum(p_old) ^ 0x55), 13};
    RobotComm::onDataRecv(nullptr, reinterpret_cast<const uint8_t*>(&p_bad), (int)sizeof(p_bad));
    comm.update();
    comm.getSmoothedCommand(&tv, &tt, &tcmd);
    assert(fabsf(tcmd.desired_velocity - DRIVE_SPEED_MPS) < 1e-4f);

    // 500 ms zaman asimi failsafe sifirlamasi (400 ms'de aktif kalir, 500 ms'de sifirlanir)
    g_stub_millis += 400u;
    comm.update();
    comm.getSmoothedCommand(&tv, &tt, &tcmd);
    assert(fabsf(tcmd.desired_velocity - DRIVE_SPEED_MPS) < 1e-4f);
    g_stub_millis += 100u;
    comm.update();
    comm.getSmoothedCommand(&tv, &tt, &tcmd);
    assert(fabsf(tcmd.desired_velocity) < 1e-6f);

    // Istasyon ESP-NOW akim sensoru sarj paketi (6-byte, magic='S', timeout fallback)
    auto stationCsum = [](const StationChargePacket_t& p) -> uint8_t {
        return (uint8_t)(p.magic ^ p.charging ^ (uint8_t)(p.current_ma & 0xFFu) ^ (uint8_t)((p.current_ma >> 8) & 0xFFu) ^ p.seq);
    };
    assert(!comm.hasStationChargeTelemetry() && !comm.isStationCharging() && comm.getStationCurrentMa() == 0u);
    StationChargePacket_t sp = {STATION_CHG_MAGIC, 1u, 850u, 1u, 0u};
    sp.checksum = stationCsum(sp);
    RobotComm::onDataRecv(nullptr, reinterpret_cast<const uint8_t*>(&sp), (int)sizeof(sp));
    comm.update();
    assert(comm.hasStationChargeTelemetry() && comm.isStationCharging() && comm.getStationCurrentMa() == 850u);
    // Bozuk checksum paketi (charging=0) reddedilmeli
    StationChargePacket_t sp_bad = {STATION_CHG_MAGIC, 0u, 0u, 2u, (uint8_t)(stationCsum(sp) ^ 0xAAu)};
    RobotComm::onDataRecv(nullptr, reinterpret_cast<const uint8_t*>(&sp_bad), (int)sizeof(sp_bad));
    comm.update();
    assert(comm.hasStationChargeTelemetry() && comm.isStationCharging() && comm.getStationCurrentMa() == 850u);
    // Gecerli charging=0 paketi sarji kapatir ama telemetri aktif kalir
    StationChargePacket_t sp_off = {STATION_CHG_MAGIC, 0u, 10u, 3u, 0u};
    sp_off.checksum = stationCsum(sp_off);
    RobotComm::onDataRecv(nullptr, reinterpret_cast<const uint8_t*>(&sp_off), (int)sizeof(sp_off));
    comm.update();
    assert(comm.hasStationChargeTelemetry() && !comm.isStationCharging() && comm.getStationCurrentMa() == 10u);
    // Zaman asimi sonrasi fallback'e donmeli
    g_stub_millis += (uint32_t)STATION_CHG_TIMEOUT_MS + 100u;
    assert(!comm.hasStationChargeTelemetry() && !comm.isStationCharging() && comm.getStationCurrentMa() == 0u);

    // Serial '+' 100 kez -> +/-10 deg clamp, 'e' E-Stop toggle, 'r' reset ve 'c' gyro cal
    Serial.push("++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++erc");
    comm.update();
    assert(fabsf(comm.getPitchTrimStaticDeg() - PITCH_TRIM_STATIC_LIMIT_DEG) < 1e-4f);
    assert(!comm.isEstopToggled());
    assert(!comm.isResetRequested());
    assert(comm.consumeGyroCalibrateRequest());
    assert(!comm.consumeGyroCalibrateRequest());
    Serial.push("r");
    comm.update();
    assert(comm.isResetRequested());
    comm.clearResetRequest();

    // 1b. ws_bridge.cpp: WebSocket JSON protokolu (ping/tel, push, ir/mot/dock/hw_chg, cmd/dock, test ignore, disconnect stop)
    WsBridge ws_bridge(WS_SERVER_PORT);
    ws_bridge.setComm(&comm);
    IMUState_t ws_imu = {};
    ws_imu.pitch_deg = -2.4f;
    ws_bridge.updateLiveSnapshot(ws_imu, MODE_BALANCING, 11.9f);
    char ws_reply[256] = {};
    const char* ping1 = "{\"t\":\"ping\",\"seq\":17}";
    assert(ws_bridge.handleTextMessage(ping1, strlen(ping1), ws_reply, sizeof(ws_reply)));
    assert(strcmp(ws_reply, "{\"t\":\"tel\",\"seq\":17,\"bat\":91,\"chg\":0,\"tilt\":-2.4,\"v\":11.9,\"ir\":0,\"mot\":\"idle\",\"dock\":0,\"state\":\"BALANCING\"}") == 0);

    // Bosluklu / farkli siradaki ping + MODE_DOCKED (chg:1, dock:1) + -0.0 tilt normalizasyonu
    ws_imu.pitch_deg = -0.01f;
    ws_bridge.updateLiveSnapshot(ws_imu, MODE_DOCKED, 12.1f);
    const char* ping2 = "{ \"seq\" : 42 , \"t\" : \"ping\" }";
    assert(ws_bridge.handleTextMessage(ping2, strlen(ping2), ws_reply, sizeof(ws_reply)));
    assert(strcmp(ws_reply, "{\"t\":\"tel\",\"seq\":42,\"bat\":100,\"chg\":1,\"tilt\":0.0,\"v\":12.1,\"ir\":0,\"mot\":\"idle\",\"dock\":1,\"state\":\"DOCKED\"}") == 0);

    // ir bitmask eslemesi (0x01->1, 0x04->4, 0x05->2, 0x10->dock:1)
    ws_bridge.updateLiveSnapshot(ws_imu, MODE_HOMING, 12.1f, 0x01U, 0.0f, 0.0f, 0);
    assert(ws_bridge.formatTelemetryJson(ws_reply, sizeof(ws_reply), false, 0));
    assert(strcmp(ws_reply, "{\"t\":\"tel\",\"bat\":100,\"chg\":0,\"tilt\":0.0,\"v\":12.1,\"ir\":1,\"mot\":\"idle\",\"dock\":0,\"state\":\"HOMING\"}") == 0);

    ws_bridge.updateLiveSnapshot(ws_imu, MODE_HOMING, 12.1f, 0x04U, 0.0f, 0.0f, 0);
    assert(ws_bridge.formatTelemetryJson(ws_reply, sizeof(ws_reply), false, 0));
    assert(strstr(ws_reply, "\"ir\":4,\"mot\":\"idle\",\"dock\":0") != nullptr);

    ws_bridge.updateLiveSnapshot(ws_imu, MODE_HOMING, 12.1f, 0x05U, 0.10f, 0.0f, 0);
    assert(ws_bridge.formatTelemetryJson(ws_reply, sizeof(ws_reply), false, 0));
    assert(strstr(ws_reply, "\"ir\":2,\"mot\":\"fwd\",\"dock\":0") != nullptr);

    ws_bridge.updateLiveSnapshot(ws_imu, MODE_BALANCING, 12.1f, 0x10U, 0.0f, 0.0f, 0);
    assert(ws_bridge.formatTelemetryJson(ws_reply, sizeof(ws_reply), false, 0));
    assert(strstr(ws_reply, "\"ir\":0,\"mot\":\"idle\",\"dock\":1") != nullptr);

    // mot eslemesi (back, left, right, ve DISARMED/ESTOP/DOCKED iken idle)
    ws_bridge.updateLiveSnapshot(ws_imu, MODE_DRIVING, 12.1f, 0x00U, -0.15f, 0.0f, 0);
    assert(ws_bridge.formatTelemetryJson(ws_reply, sizeof(ws_reply), false, 0));
    assert(strstr(ws_reply, "\"mot\":\"back\"") != nullptr);

    ws_bridge.updateLiveSnapshot(ws_imu, MODE_TURNING, 12.1f, 0x00U, 0.0f, -0.8f, 0);
    assert(ws_bridge.formatTelemetryJson(ws_reply, sizeof(ws_reply), false, 0));
    assert(strstr(ws_reply, "\"mot\":\"left\"") != nullptr);

    ws_bridge.updateLiveSnapshot(ws_imu, MODE_TURNING, 12.1f, 0x00U, 0.0f, 0.8f, 0);
    assert(ws_bridge.formatTelemetryJson(ws_reply, sizeof(ws_reply), false, 0));
    assert(strstr(ws_reply, "\"mot\":\"right\"") != nullptr);

    ws_bridge.updateLiveSnapshot(ws_imu, MODE_DISARMED, 12.1f, 0x00U, 0.2f, 0.8f, 0);
    assert(ws_bridge.formatTelemetryJson(ws_reply, sizeof(ws_reply), false, 0));
    assert(strstr(ws_reply, "\"mot\":\"idle\"") != nullptr);

    // hw_chg_override mod bilgisinden oncelikli olmali
    ws_bridge.updateLiveSnapshot(ws_imu, MODE_DOCKED, 12.1f, 0x10U, 0.0f, 0.0f, 0);
    assert(ws_bridge.formatTelemetryJson(ws_reply, sizeof(ws_reply), false, 0));
    assert(strstr(ws_reply, "\"chg\":0,") != nullptr);

    ws_bridge.updateLiveSnapshot(ws_imu, MODE_BALANCING, 12.1f, 0x00U, 0.0f, 0.0f, 1);
    assert(ws_bridge.formatTelemetryJson(ws_reply, sizeof(ws_reply), false, 0));
    assert(strstr(ws_reply, "\"chg\":1,") != nullptr);

    // cmd: fwd / back / left / right / stop / dock
    const char* cmd_fwd = "{\"t\":\"cmd\",\"c\":\"fwd\"}";
    assert(!ws_bridge.handleTextMessage(cmd_fwd, strlen(cmd_fwd), ws_reply, sizeof(ws_reply)));
    comm.getSmoothedCommand(&tv, &tt, &tcmd);
    assert(fabsf(tcmd.desired_velocity - DRIVE_SPEED_MPS) < 1e-4f && fabsf(tcmd.desired_turn) < 1e-6f);
    assert(comm.consumeManualOverride());

    const char* cmd_back = "{\"t\":\"cmd\",\"c\":\"back\"}";
    assert(!ws_bridge.handleTextMessage(cmd_back, strlen(cmd_back), ws_reply, sizeof(ws_reply)));
    comm.getSmoothedCommand(&tv, &tt, &tcmd);
    assert(fabsf(tcmd.desired_velocity + DRIVE_SPEED_MPS) < 1e-4f && fabsf(tcmd.desired_turn) < 1e-6f);
    assert(comm.consumeManualOverride());

    const char* cmd_left = "{\"t\":\"cmd\",\"c\":\"left\"}";
    assert(!ws_bridge.handleTextMessage(cmd_left, strlen(cmd_left), ws_reply, sizeof(ws_reply)));
    comm.getSmoothedCommand(&tv, &tt, &tcmd);
    assert(fabsf(tcmd.desired_velocity) < 1e-6f && fabsf(tcmd.desired_turn + TURN_SPEED_RADPS) < 1e-4f);
    assert(comm.consumeManualOverride());

    const char* cmd_right = "{\"t\":\"cmd\",\"c\":\"right\"}";
    assert(!ws_bridge.handleTextMessage(cmd_right, strlen(cmd_right), ws_reply, sizeof(ws_reply)));
    comm.getSmoothedCommand(&tv, &tt, &tcmd);
    assert(fabsf(tcmd.desired_velocity) < 1e-6f && fabsf(tcmd.desired_turn - TURN_SPEED_RADPS) < 1e-4f);
    assert(comm.consumeManualOverride());

    // stopRemoteDriveOnly manual_override bayragini tetiklemeden hiz/donusu sifirlamali
    comm.stopRemoteDriveOnly();
    comm.getSmoothedCommand(&tv, &tt, &tcmd);
    assert(fabsf(tcmd.desired_velocity) < 1e-6f && fabsf(tcmd.desired_turn) < 1e-6f);
    assert(!comm.consumeManualOverride());

    const char* cmd_fwd_again = "{\"t\":\"cmd\",\"c\":\"fwd\"}";
    assert(!ws_bridge.handleTextMessage(cmd_fwd_again, strlen(cmd_fwd_again), ws_reply, sizeof(ws_reply)));
    assert(comm.consumeManualOverride());
    const char* cmd_stop = "{\"t\":\"cmd\",\"c\":\"stop\"}";
    assert(!ws_bridge.handleTextMessage(cmd_stop, strlen(cmd_stop), ws_reply, sizeof(ws_reply)));
    comm.getSmoothedCommand(&tv, &tt, &tcmd);
    assert(fabsf(tcmd.desired_velocity) < 1e-6f && fabsf(tcmd.desired_turn) < 1e-6f);
    assert(comm.consumeManualOverride());

    // test mesaji yoksayilmali (durumu ve homing bayragini etkilememeli)
    const char* test_ev = "{\"t\":\"test\",\"ev\":\"start\",\"mode\":\"MOD1\"}";
    assert(!ws_bridge.handleTextMessage(test_ev, strlen(test_ev), ws_reply, sizeof(ws_reply)));
    assert(!comm.isHomingRequested());
    assert(!comm.consumeManualOverride());

    // dock homing bayragini set etmeli, manual_override set etmemeli
    const char* cmd_dock = "{\"t\":\"cmd\",\"c\":\"dock\"}";
    assert(!ws_bridge.handleTextMessage(cmd_dock, strlen(cmd_dock), ws_reply, sizeof(ws_reply)));
    assert(comm.isHomingRequested());
    assert(!comm.consumeManualOverride());
    comm.clearHomingRequest();

    // cmd: arm / disarm / cal (mobil uygulama BASLAT / DURDUR / Kalibre)
    const char* cmd_arm = "{\"t\":\"cmd\",\"c\":\"arm\"}";
    assert(!ws_bridge.handleTextMessage(cmd_arm, strlen(cmd_arm), ws_reply, sizeof(ws_reply)));
    assert(comm.isResetRequested());
    comm.clearResetRequest();

    const char* cmd_disarm = "{\"t\":\"cmd\",\"c\":\"disarm\"}";
    assert(!ws_bridge.handleTextMessage(cmd_disarm, strlen(cmd_disarm), ws_reply, sizeof(ws_reply)));
    assert(comm.isEstopToggled());
    comm.clearEstopFlag();

    const char* cmd_cal = "{\"t\":\"cmd\",\"c\":\"cal\"}";
    assert(!ws_bridge.handleTextMessage(cmd_cal, strlen(cmd_cal), ws_reply, sizeof(ws_reply)));
    assert(comm.consumeGyroCalibrateRequest());
    assert(!comm.consumeGyroCalibrateRequest());

    // 2. ir_homing.cpp: 2x600 us cift-darbe araligi (Sol: 1200 us pitch, Sag: 2400 us pitch), 3.5s blind creep, 20s timeout, TCRT5000 DOCK
    for (int i = 0; i < 64; ++i) g_pin_levels[i] = HIGH;
    IRHomingController ir;
    ir.begin();
    auto emitPairOnEye = [](int pin, void (*isr)(), int64_t burst_us, int64_t pitch_us) {
        setGpioPin(pin, 0); isr();
        g_stub_micros += burst_us;
        setGpioPin(pin, 1); isr();
        g_stub_micros += (pitch_us - burst_us);
        setGpioPin(pin, 0); isr();
        g_stub_micros += burst_us;
        setGpioPin(pin, 1); isr();
    };
    // Reddedilen kisa darbe (180 us) bile IRDiag_t icinde gorunmeli ve sayaci artirmali
    setGpioPin(PIN_TSOP_LEFT, 0); IRHomingController::isrLeftTSOP();
    g_stub_micros += 180;
    setGpioPin(PIN_TSOP_LEFT, 1); IRHomingController::isrLeftTSOP();
    assert(!ir.isBeaconDetected());
    {
        IRDiag_t d = ir.getLiveDiag();
        assert(d.l_width_us == 180u && d.l_cnt == 1u && d.l_dt_us == 0u);
    }
    g_stub_micros += 10000;

    // Tekil kirpilmis/parazit 600 us darbe ASLA sahte SOL/SAG tetiklememeli
    assert(!ir.isBeaconDetected());
    assert(ir.getLiveSensorMask() == 0x00u);
    setGpioPin(PIN_TSOP_LEFT, 0); IRHomingController::isrLeftTSOP();
    g_stub_micros += 600;
    setGpioPin(PIN_TSOP_LEFT, 1); IRHomingController::isrLeftTSOP();
    assert(!ir.isBeaconDetected());
    assert(ir.getLiveSensorMask() == 0x00u);
    g_stub_micros += 10000;

    // Sol goz Sol LED ciftini (2x600 us, 1200 us pitch) gorur -> 0x01
    emitPairOnEye(PIN_TSOP_LEFT, IRHomingController::isrLeftTSOP, 600, 1200);
    assert(ir.isBeaconDetected());
    assert(ir.getLiveSensorMask() == 0x01u);

    // Sag goz zayif/kirpilmis Sag LED ciftini (2x320 us darbe olsa bile 2400 us pitch!) + TCRT5000 LOW gorur -> 0x08 | 0x10 (sahte SOL uretmez!)
    emitPairOnEye(PIN_TSOP_RIGHT, IRHomingController::isrRightTSOP, 320, 2400);
    g_pin_levels[PIN_TCRT5000] = LOW;
    assert(ir.getLiveSensorMask() == (0x01u | 0x08u | 0x10u));
    {
        IRDiag_t d = ir.getLiveDiag();
        assert(d.l_width_us == 600u && d.l_dt_us == 1200u);
        assert(d.r_width_us == 320u && d.r_dt_us == 2400u);
    }
    g_pin_levels[PIN_TCRT5000] = HIGH;
    g_stub_micros += (int64_t)(IR_SEEN_TIMEOUT_MS + 20u) * 1000LL;
    assert(!ir.isBeaconDetected());
    assert((ir.getLiveSensorMask() & 0x0Fu) == 0x00u);
    g_stub_micros += 360000LL; // > 350 ms -> diag tazelik suresi dolunca w/dt sifirlanmali
    {
        IRDiag_t d = ir.getLiveDiag();
        assert(d.l_width_us == 0u && d.l_dt_us == 0u && d.r_width_us == 0u && d.r_dt_us == 0u);
    }

    ir.startHoming();
    float iv = 0.0f, it = 0.0f;
    // Left eye sees Left LED pair (1200 us pitch), Right eye sees Right LED pair (2400 us pitch)
    emitPairOnEye(PIN_TSOP_LEFT, IRHomingController::isrLeftTSOP, 600, 1200);
    g_stub_micros += 5000;
    emitPairOnEye(PIN_TSOP_RIGHT, IRHomingController::isrRightTSOP, 600, 2400);
    // Tekrar cift-darbe vererek corridor'a sok & in_creep_ aktiflestir
    for (int k = 0; k < 5; ++k) {
        g_stub_micros += 20000;
        emitPairOnEye(PIN_TSOP_LEFT, IRHomingController::isrLeftTSOP, 600, 1200);
        g_stub_micros += 5000;
        emitPairOnEye(PIN_TSOP_RIGHT, IRHomingController::isrRightTSOP, 600, 2400);
        ir.update(&iv, &it);
        assert(iv <= (HOMING_CRUISE_SPEED_MPS * HOMING_HW_SPEED_SCALE) + 1e-4f);
        assert(fabsf(it) <= (HOMING_MAX_TURN_RATE * HOMING_HW_TURN_SCALE) + 1e-4f);
    }
    // TCRT5000 LOW (2.5 cm temas) -> HOMING_STATE_DOCK
    g_pin_levels[PIN_TCRT5000] = LOW;
    assert(ir.update(&iv, &it));
    assert(ir.isDocked() && fabsf(iv) < 1e-6f && fabsf(it) < 1e-6f);

    // 20 s timeout testi
    g_pin_levels[PIN_TCRT5000] = HIGH;
    ir.startHoming();
    g_stub_micros += (int64_t)(HOMING_DOCK_TIMEOUT_MS + 100u) * 1000LL;
    assert(!ir.update(&iv, &it));
    assert(ir.isTimedOut() && !ir.isHomingActive());

    // 3. encoder_reader.cpp: 4x quadrature + M/T decay + body pitch_rate telafisi
    setGpioPin(PIN_ENC_L_A, 0); setGpioPin(PIN_ENC_L_B, 0);
    setGpioPin(PIN_ENC_R_A, 0); setGpioPin(PIN_ENC_R_B, 0);
    EncoderReader enc;
    enc.begin();
    // 00 -> 10 (kQuadTable[(0<<2)|2] = +1) * ENC_L_DIR
    setGpioPin(PIN_ENC_L_A, 1);
    g_stub_micros += 5000;
    EncoderReader::isrLeft();
    assert(enc.getTicksL() == ENC_L_DIR);
    OdometryState_t odo = {};
    enc.updateOdometry(0.01f, &odo, 0.0f); // ilk tiki tuket (delta_l != 0)
    // < 80 ms delta=0 M/T tahmini pozitif hiz verir, >= 80 ms yaslaninca sifirlanir (yalniz pitch_rate katkisi kalir)
    g_stub_micros += 20000;
    enc.updateOdometry(0.01f, &odo, 0.0f);
    assert(fabsf(odo.omega_left_rads) > 0.1f);
    g_stub_micros += 90000;
    enc.updateOdometry(0.01f, &odo, 1.0f);
    assert(fabsf(odo.linear_velocity_mps - (WHEEL_RADIUS_M * 1.0f)) < 1e-4f);

    // 4. motor_driver.cpp: enabled_ E-Stop interlock, PWM clamp & zero-PWM short brake
    MotorDriver md;
    md.begin();
    md.setPWM(500, -500);
    assert(g_pwm_duties[PWM_CHANNEL_L] == 0 && g_pwm_duties[PWM_CHANNEL_R] == 0);
    md.enable();
    md.setPWM(2500, -2500);
    assert(g_pwm_duties[PWM_CHANNEL_L] == MAX_PWM_VALUE && g_pwm_duties[PWM_CHANNEL_R] == MAX_PWM_VALUE);
    md.setPWM(0, 0);
    assert(g_pin_levels[PIN_MOTOR_L_IN1] == HIGH && g_pin_levels[PIN_MOTOR_L_IN2] == HIGH);
    md.emergencyStop();
    assert(!md.isEnabled() && g_pin_levels[PIN_TB6612_STBY] == LOW);

    // 5. mpu6050_driver.cpp: WHO_AM_I (0x70 kabul, 0x00 red), big-endian okuma & hareketsizlik dogrulamali calibrateGyro
    MPU6050Driver mpu;
    Wire.regs[0x75] = 0x70;
    assert(mpu.begin());
    Wire.regs[0x75] = 0x00;
    assert(!mpu.begin());

    // 5a. I2C hatasinda kalibrasyon basarisiz olur
    Wire.fail_next = true;
    assert(!mpu.calibrateGyro(5, 100));
    assert(!mpu.isCalibrated() && fabsf(mpu.getGyroXBias()) < 1e-6f);
    Wire.fail_next = false;

    // 5b. Duragan gyro ofseti (905 LSB -> ~+6.91 deg/s) kabul edilir
    Wire.gyro_seq_len = 0;
    Wire.regs[0x43] = (uint8_t)((905 >> 8) & 0xFF);
    Wire.regs[0x44] = (uint8_t)(905 & 0xFF);
    assert(mpu.calibrateGyro(10, 500));
    const float expected_bias = (905.0f / 131.0f) * 0.0174532925f;
    assert(mpu.isCalibrated() && fabsf(mpu.getGyroXBias() - expected_bias) < 1e-4f);

    // 5c. Hareketli gyro okumasi (spread > 4 deg/s) reddedilir ve onceki gecerli ofset korunur
    Wire.gyro_seq[0] = 0;
    Wire.gyro_seq[1] = 800; // ~6.1 deg/s yayilim
    Wire.gyro_seq_len = 2;
    Wire.gyro_seq_idx = 0;
    assert(!mpu.calibrateGyro(10, 120));
    assert(mpu.isCalibrated() && fabsf(mpu.getGyroXBias() - expected_bias) < 1e-4f);

    // 5d. Asiri sabit donus / ofset (> 25 deg/s, 4500 LSB ~34.4 deg/s) reddedilir ve onceki ofset korunur
    Wire.gyro_seq_len = 0;
    Wire.regs[0x43] = (uint8_t)((4500 >> 8) & 0xFF);
    Wire.regs[0x44] = (uint8_t)(4500 & 0xFF);
    assert(!mpu.calibrateGyro(10, 120));
    assert(mpu.isCalibrated() && fabsf(mpu.getGyroXBias() - expected_bias) < 1e-4f);

    Wire.regs[0x3D] = 0x20; Wire.regs[0x3E] = 0x00; // ay raw = 8192 (0.5g)
    Wire.regs[0x3F] = 0x40; Wire.regs[0x40] = 0x00; // az raw = 16384 (1.0g)
    IMUState_t imu = {};
    assert(mpu.readSensor(&imu));
    assert(imu.imu_healthy && fabsf(imu.raw_az_mps2 - (9.80665f * IMU_Z_SIGN)) < 1e-3f);

    std::printf("ALL_ESP32_DRIVER_TESTS_PASSED\n");
    return 0;
}
"""


@pytest.mark.slow
@pytest.mark.integration
def test_esp32_cpp_comm_homing_encoder_motor_and_imu_drivers(tmp_path: Path):
    """Host g++ stublariyla kalan 5 ESP32 C++ surucu/modulunun davranisini dogrular."""
    _require_gpp()
    stub_inc = tmp_path / "stubs"
    (stub_inc / "soc").mkdir(parents=True)
    (stub_inc / "Arduino.h").write_text(_ARDUINO_STUB_H, encoding="utf-8")
    (stub_inc / "soc" / "gpio_struct.h").write_text(_SOC_GPIO_STUB_H, encoding="utf-8")
    (stub_inc / "Wire.h").write_text(_WIRE_STUB_H, encoding="utf-8")
    (stub_inc / "WiFi.h").write_text(_WIFI_STUB_H, encoding="utf-8")
    (stub_inc / "esp_now.h").write_text(_ESPNOW_STUB_H, encoding="utf-8")

    harness_cpp = tmp_path / "drivers_harness.cpp"
    harness_exe = tmp_path / "drivers_harness.exe"
    harness_cpp.write_text(_DRIVERS_HARNESS_CPP, encoding="utf-8")

    cmd = [
        "g++",
        "-std=c++17",
        "-O2",
        f"-I{stub_inc}",
        f"-I{ESP_INC}",
        str(harness_cpp),
        str(ESP_SRC / "robot_comm.cpp"),
        str(ESP_SRC / "ws_bridge.cpp"),
        str(ESP_SRC / "ir_homing.cpp"),
        str(ESP_SRC / "encoder_reader.cpp"),
        str(ESP_SRC / "motor_driver.cpp"),
        str(ESP_SRC / "mpu6050_driver.cpp"),
        "-o",
        str(harness_exe),
    ]
    res = subprocess.run(cmd, capture_output=True, text=True, check=False)
    assert res.returncode == 0, f"ESP32 driver C++ compile failed:\n{res.stderr}"

    run = subprocess.run([str(harness_exe)], capture_output=True, text=True, check=False)
    assert run.returncode == 0, f"ESP32 driver C++ test failed:\n{run.stdout}\n{run.stderr}"
    assert "ALL_ESP32_DRIVER_TESTS_PASSED" in run.stdout
