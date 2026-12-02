"""Python ve ESP32 C++ kontrol/fuzyon/DOB siniflari arasinda sayisal eslik (parity) testi."""

from __future__ import annotations

import json
import math
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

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

    // 3. PIDController (hold -> drive -> turn -> hold + DOB)
    PIDController pid;
    OdometryState_t odo_pid = {};
    ControllerOutput_t out_pid = {};
    pid.setDobEnabled(true, 0.0f, 0.0f);
    for (int i = 0; i < 80; ++i) {
        float tgt_v = (i >= 20 && i < 50) ? 0.18f : 0.0f;
        float des_v = (i >= 20 && i < 50) ? 0.20f : 0.0f;
        float trn = (i >= 50 && i < 65) ? 0.90f : 0.0f;
        float ol = (des_v / WHEEL_RADIUS_M) + trn;
        float or_ = (des_v / WHEEL_RADIUS_M) - trn;
        updateOdo(odo_pid, ol, or_, dt, 0.03f);
        pid.compute(0.025f, 0.03f, tgt_v, des_v, trn, odo_pid, dt, &out_pid, 11.4f);
    }
    std::printf("  \"pid_vl\": %.9f, \"pid_vr\": %.9f, \"pid_pl\": %d, \"pid_pr\": %d,\n",
                out_pid.v_left_volts, out_pid.v_right_volts, out_pid.pwm_left, out_pid.pwm_right);

    // 4. LQIController + bumpless handoff from PID
    LQIController lqi;
    OdometryState_t odo_lqi = odo_pid;
    ControllerOutput_t out_lqi = {};
    lqi.syncFromPID(pid);
    lqi.compute(0.025f, 0.03f, 0.0f, 0.0f, 0.0f, odo_lqi, dt, &out_lqi, 11.4f);
    std::printf("  \"lqi_vl\": %.9f, \"lqi_vr\": %.9f, \"lqi_pl\": %d, \"lqi_pr\": %d,\n",
                out_lqi.v_left_volts, out_lqi.v_right_volts, out_lqi.pwm_left, out_lqi.pwm_right);

    // Handoff back to PID
    pid.syncFromLQI(lqi);
    pid.compute(0.025f, 0.03f, 0.0f, 0.0f, 0.0f, odo_lqi, dt, &out_pid, 11.4f);
    std::printf("  \"back_vl\": %.9f, \"back_vr\": %.9f\n",
                out_pid.v_left_volts, out_pid.v_right_volts);
    std::printf("}\n");
    return 0;
}
"""


class CppPythonParityTests(unittest.TestCase):
    @pytest.mark.skipif(shutil.which("g++") is None, reason="Host g++ derleyicisi bulunamadi")
    def test_esp32_cpp_and_python_controllers_match(self):
        with tempfile.TemporaryDirectory() as td:
            tmp = Path(td)
            harness_cpp = tmp / "parity_harness.cpp"
            harness_exe = tmp / "parity_harness.exe"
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
            self.assertEqual(res.returncode, 0, f"C++ compile failed:\n{res.stderr}")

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

        self.assertAlmostEqual(-sf.pitch_est, cpp["sf_pitch"], delta=1e-4)
        self.assertAlmostEqual(-sf.filtered_rate, cpp["sf_rate"], delta=1e-4)
        self.assertAlmostEqual(-sf.gyro_bias, cpp["sf_bias"], delta=1e-4)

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
        self.assertAlmostEqual(dob_out, cpp["dob_out"], delta=1e-4)

        # 3. PIDController (Webots omega = -omega_cpp, voltage = -voltage_cpp)
        pid = PIDController(CONFIG)
        pid.dob.set_enabled(True, 0.0, 0.0)
        for i in range(80):
            tgt_v = 0.18 if 20 <= i < 50 else 0.0
            des_v = 0.20 if 20 <= i < 50 else 0.0
            trn = 0.90 if 50 <= i < 65 else 0.0
            ol_cpp = (des_v / CONFIG.mechanics.wheel_radius) + trn
            or_cpp = (des_v / CONFIG.mechanics.wheel_radius) - trn
            pid.update_odometry(-ol_cpp, -or_cpp, dt, pitch_rate=-0.03)
            v_l, v_r, pwm_l, pwm_r = pid.compute(-0.025, -0.03, tgt_v, des_v, trn, dt, v_battery_meas=11.4)

        self.assertAlmostEqual(-v_l, cpp["pid_vl"], delta=1e-3)
        self.assertAlmostEqual(-v_r, cpp["pid_vr"], delta=1e-3)
        self.assertLessEqual(abs(-pwm_l - cpp["pid_pl"]), 1)
        self.assertLessEqual(abs(-pwm_r - cpp["pid_pr"]), 1)

        # 4. LQIController + bumpless handoff
        lqi = LQIController(CONFIG)
        lqi.sync_from(pid)
        v_l_lqi, v_r_lqi, pwm_l_lqi, pwm_r_lqi = lqi.compute(
            -0.025, -0.03, 0.0, 0.0, 0.0, dt, v_battery_meas=11.4
        )
        self.assertAlmostEqual(-v_l_lqi, cpp["lqi_vl"], delta=1e-3)
        self.assertAlmostEqual(-v_r_lqi, cpp["lqi_vr"], delta=1e-3)
        self.assertLessEqual(abs(-pwm_l_lqi - cpp["lqi_pl"]), 1)
        self.assertLessEqual(abs(-pwm_r_lqi - cpp["lqi_pr"]), 1)

        pid.sync_from(lqi)
        v_l_back, v_r_back, _, _ = pid.compute(
            -0.025, -0.03, 0.0, 0.0, 0.0, dt, v_battery_meas=11.4
        )
        self.assertAlmostEqual(-v_l_back, cpp["back_vl"], delta=1e-3)
        self.assertAlmostEqual(-v_r_back, cpp["back_vr"], delta=1e-3)


if __name__ == "__main__":
    unittest.main()
