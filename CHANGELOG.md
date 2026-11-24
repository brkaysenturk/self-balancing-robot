# Changelog

All notable changes to the YTU ÇDTP Two-Wheeled Self-Balancing Patient Support Robot will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

## [1.3.0] - 2026-11-24

### Added
- **Unified Root Launcher (`main.bat`, `robot_launcher.py`, `self_balancing_robot/launcher.py`):** Added single-entry console launcher (`self-balancing-robot` script entrypoint) for simulation, optimization, plots, and tests.
- **Publication Plotting & Programmatic Diagrams (`analysis/thesis_style.py`, `analysis/comparison/generate_diagrams.py`):** Added shared academic plotting style and live Python SVG diagram generator updating both `self_balancing_robot_architecture.svg` and `self_balancing_robot_flowchart.svg`, along with refreshed 300 DPI validation plots and CAD templates (`docs/cad/`).

### Changed
- **Webots Naming & Test Categorization (`webots/`, `tests/`):** Aligned Webots world (`self_balancing_robot.wbt`) and controller (`webots_self_balancing_robot/webots_self_balancing_robot.py`), untracked `runtime.ini`, and organized tests under `tests/{control,optimization,platform,webots}/` (`55 passed`).
- **Cross-Repository Template & Asset Standardization (`docs/`, dotfiles, `.github/workflows/ci.yml`):** Standardized English SVG asset names, sanitized `docs/specs/` and `docs/reports/` to lowercase ASCII filenames, added `.clang-format`, and aligned `.editorconfig`, `.env.example`, `.gitattributes`, `.markdownlint.json`, `.vscode/settings.json`, `ruff.toml`, `pyrightconfig.json`, `setup_env.bat`, `ci.yml`, `README.md`, and `AGENTS.md`.

## [1.2.0] - 2026-11-23

### Added
- **5-State Discrete-Time LQI Controller (`self_balancing_robot/lqi_controller.py`, `analysis/controllers/lqi/`):** Added DARE-synthesized (`design_lqi.py`, `lqi_gains.json`, Trial #0 baseline gains preserved: `k_x = 10.6835`, `k_v = 19.9004`, `k_theta = 50.3282`, `k_theta_dot = 2.6055`, `k_i = 2.5043`) full-state balance controller with conditional 5th integral state anti-windup, matching PID interfaces, and bumpless live handoff (`sync_from`).
- **Shared Angular-Momentum Disturbance Observer (`self_balancing_robot/disturbance_observer.py`):** Added contact-point angular-momentum observer (`DOB`, Optuna Trial #12 defaults: `omega = 0.8349`, `q_omega = 5.9363`, `max_slew_rad_s = 0.0191`, `max_angle_rad = 0.0349`) for both PID and LQI with `enable_dob = False` default and bumpless runtime toggling (`set_enabled` / `sync_from`).
- **Unified Multi-Target Optuna TPE Optimization & Plotting (`analysis/controllers/optimize_controllers.py`):** Added `--target {pid, lqi, dob, lqi_dob, pid_dob}` real Webots TPE optimizer, 5-target convergence/comparison dashboard generator (`analysis/comparison/plot_optuna_sweep.py`, `optuna_controller_sweep.png`), and PID vs. LQI head-to-head comparison figure (`analysis/comparison/plot_pid_vs_lqi.py`, `pid_vs_lqi_comparison.png`).
- **Upgraded Webots Operator HUD & Live Controls (`webots/controllers/webots_main/webots_main.py`):** Added live `[M]` controller switching (`PID <-> LQI`) and `[O]` DOB toggle (`DOB Active / Deactive`), structured `Controller (DOB State)` header, 5-line bottom-left event log, gray bottom keyboard bar, and `ROBOT_CONTROLLER` / `ROBOT_ENABLE_DOB` environment flags.
- **ESP32 C++ Firmware v1.2 Parity (`esp32/robot/`):** Ported `LQIController` (`lqi_controller.h/.cpp`), `DisturbanceObserver` (`disturbance_observer.h/.cpp`), Optuna Trial #15 PID gains, Trial #12 DOB defaults (`ENABLE_DOB_DEFAULT false`), and live serial `[M]`/`[O]` bumpless toggling; replaced `PIN_DOCK_BUMPER` with `PIN_TCRT5000` (GPIO 13 active-LOW digital `DO` calibrated to 2.5 cm).

### Changed
- **Retuned Cascade PID Gains (Optuna TPE Trial #15):** Updated SSOT defaults in `self_balancing_robot/config.py`, `analysis/controllers/pid/pid_candidate_params.json`, and `esp32/robot/include/robot_config.h` (`KP_VOLT = 62.6165`, `KD_VOLT = 1.7053`, `KV_VEL = 0.3759`, `KP_POS = 0.3120`, `KI_POS = 0.004443`, `KP_VEL_DRIVE = 0.2749`, `KI_VEL_TRIM = 0.0071`), reducing Seed 42 multi-scenario cost by 35.48% (`1.8779 -> 1.2117`).
- **Renewed System & State Flow Diagrams (`docs/assets/`):** Renamed `flowchart.svg` to [durum_akisi.svg](docs/assets/durum_akisi.svg) and redesigned both `durum_akisi.svg` and [sistem_mimarisi.svg](docs/assets/sistem_mimarisi.svg) as self-contained high-contrast dark-theme vector diagrams reflecting v1.2 (LQI, PID #15, optional DOB, and TCRT5000 proximity homing without physical bumper buttons).

### Fixed
- **Near-Field IR Homing Parallax Lock (`self_balancing_robot/ir_homing.py`):** Zeroed differential turn steering inside the final 5.5 cm proximity zone (`in_final_dock_zone`) so close-range septum parallax cannot twist final dock alignment, passing all 3 poses cleanly (`|Yaw| <= 5.7 derece`) with PID Trial #15 and expanding the automated regression suite to **55 passing tests** (`51` unit + `4` Webots integration tests).

## [1.1.0] - 2026-11-22

### Added
- **Dual-Beam 2x 38 kHz IR LED & 28 mm Matte Black Septum S-Curve Homing:** Added `ir_emitter_left` (`b"L"` / `%12.5` burst), `ir_emitter_right` (`b"R"` / `%27.5` burst), and 28 mm matte black optical divider (`DOCK_IR_SEPTUM`, `Z = 168 mm`) in Webots (`webots/worlds/webots_self_balancing_robot.wbt`, `webots/controllers/ir_beacon/ir_beacon.py`) with 4-bit per-eye 5-zone `corridor_bias` (`+/-0.65`, `+/-0.42`, `0.0`) S-curve guidance, `centerline_straighten` gate, and instant zero-velocity dock locking across Python (`self_balancing_robot/ir_homing.py`) and ESP32 C++ (`esp32/robot/src/ir_homing.cpp`). Added TSOP2238 `CHANGE` interrupt microsecond pulse-width decoding on ESP32 and removed all Webots Supervisor ground-truth fallback overrides from homing.
- **Specification Floor Markers & Bench Test Suite:** Added Modül A/B/C floor reference markers (`DEF SPEC_FLOOR_MARKERS`, `0.80-1.20 m` target zone, `30 cm / +/-45°` approach cone, and 3 test spots) in Webots, plus standalone ESP32 bench verification firmware in `component_test/` and GitHub Actions PlatformIO build CI in `.github/workflows/ci.yml`.
- **Expanded 300 DPI Validation & Comparison Figure Suite:** Added `python_fig6_ir_homing_2d_scurve_map.png` (top-down 2D S-curve & optical corridor map with proper widening funnel rails), `python_fig7_power_budget_and_current_safety.png` (physics-based battery current via `DCMotorModel.estimate_battery_current`, TB6612/3A fuse margins, and ideal 3S 2000 mAh runtime), `python_fig8_robustness_domain_randomization.png` (10.5V low battery, +10% mass, +1.0° IMU offset with Max|Y| drift check), and `before_after_comparison.png` via `analysis/comparison/plot_before_after.py`.
- **Strict Collision-Free Docking Assertions:** Upgraded `tests/test_simulation_ir_homing.py` with peak bumper clearance (`max_front_y <= 1.448 m`), funnel lateral corridor (`|X| <= 1.40 cm`), and final alignment (`|Yaw| <= 6.0 deg`) checks across 3 poses (left diagonal, right boundary, and +80° blind scan), plus `test_observe_webots_receivers_decodes_beacon_packets_without_ground_truth`.

### Fixed
- **Outer-Loop IMU Offset Rejection & Smooth Hold Hysteresis:** Fixed `+1.0°` IMU mounting offset runaway wall crash (`140.3 cm -> 6.0 cm`, 95.7% drift reduction) in Python and ESP32 C++ by replacing the hard hold cutoff with smooth hysteresis, soft external-push re-anchoring (`HOLD_REANCHOR_VEL`), and gated continuous velocity/position trim learning (`pitch_trim`) while preserving all 6 Optuna baseline gains.
- **2-State `[pitch, gyro_bias]` Kalman Sensor Fusion:** Replaced the fixed complementary filter with a deterministic 2-state `[pitch, gyro_bias]` Kalman filter with adaptive Cauchy/chi-squared measurement gating and `IMU_HEIGHT_M * alpha_est` tangential acceleration compensation in `SensorFusion` (Python & ESP32 C++), reducing Webots 1.5 N push estimation RMSE from `0.105°` to `0.071°`.
- **ESP32 Firmware Safety, Concurrency & Hardware Readiness Fixes:** Added natural motor/encoder/IMU hardware sign macros, 4x quadrature (`CHANGE` ISRs with direct GPIO register reads + M/T low-speed estimator, `1320 PPR`), Arduino-ESP32 v2/v3 compatibility (`LEDC` & `esp_now_recv_info_t`), `portMUX_TYPE` spinlocks for ISR/cross-core shared state, latching 36.0° E-Stop (`estop_latched`), XOR checksum + sequence deduplication on `GlovePacket_t`, and safe upright enable sequencing.
- **50 Hz Chatter, Differential Turn PI & Battery Current Model:** Added implicit-ZOH friction cap (`zoh_cap = 0.0055 * |omega|`), retuned turn PI (`KP_TURN=0.70, KI_TURN=4.00`) lowering differential yaw RMS tracking error (`4.53 °/s -> 3.96 °/s`), parameterized `DCMotorModel` with `estimate_battery_current()`, and removed mutable global `SCENARIOS` side effects in `analysis/controllers/pid/simulation_runner.py`.
- **Plotting, CAD SSOT & Documentation Alignment:** Refactored `docs/cad/generate_printable_pdf.py` to derive all cut/pocket/reference features directly from `generate_chassis.plates()` with consistency assertion in `tests/test_chassis_geometry.py`; aligned 41-test suite metadata (`pyproject.toml`, `CITATION.cff`, `README.md`, `AGENTS.md`, `esp32/robot/README.md`, `analysis/README.md`).

## [1.0.0] - 2026-11-01

### Fixed
- **Chassis M4 rod standardization:** Standardized chassis through-cut holes to Ø4.4 mm (radius 2.2 mm) for M4 stainless steel threaded rods (gijon), updated CAD generator (`docs/cad/generate_chassis.py`), regenerated SVG/DXF templates, updated `tests/test_chassis_geometry.py`, and updated Webots cylinder radius to 0.0020 m.
- **E-stop threshold alignment:** Aligned fall protection tilt limit in `self_balancing_robot/config.py` and documentation to 36.0 degrees, matching system architecture and flowchart specifications.
- **Pytest simulation test discovery:** Added `@pytest.mark.simulation` markers, `has_webots()` detection, and explicit `test_simulation_*` test functions so all 34 tests run seamlessly under `pytest -v` or `-m "not simulation"`.
- **Webots wheel joint damping & test early exit:** Added viscous joint damping (`dampingConstant 0.001 N*m*s/rad`) to both wheels in Webots world, and enabled early test termination upon robot fall in `webots_main.py`.
- **Chassis fabrication geometry:** Generated matching millimetre SVG/DXF drawings; corrected pocket, fuse, LED, rod and strap dimensions, separated placement references from through cuts, and widened wheel track to 190 mm for 2.5 mm clearance per side. Matched Webots collision width and 80 x 26 mm inner cassette dimensions.
- **IR receiver hardware consistency:** Standardized CAD, architecture references, simulation descriptions and plot labels on the selected TSOP2238. Documented TSOP38438 pin/AGC/package differences, revision-specific supply compatibility, burst timing, and the gap between digital receiver outputs and the ideal optical/geometric simulation. Marked SVG receiver symbols as placement references and IR mounting geometry as unverified for fabrication; control behavior is unchanged.
- **Conditional Integration & Clamping Anti-Windup:** Implemented saturation-aware conditional integration and strict clamping limits (`MAX_POS_INT = 0.030 rad`) on the outer loop position integrator to eliminate cascade windup and prevent runaway backward drift.
- **Discrete 50 Hz Chatter Elimination:** Applied a low-pass filter on the gyro rate (`filtered_rate = 0.70 * filtered_rate + 0.30 * gyro_vals[0]`) to remove discrete Nyquist oscillation at 100 Hz sampling.
- **Simulation Fall Protection Deadlock:** Moved keyboard sampling and reset key ('R') evaluation before the fall threshold check in the voltage controller adapter, allowing physics recovery even when tilted beyond limit.
- **Medicine Box Drop Coordinate Reference:** Converted medicine box tracking from world frame to the robot local body frame via the transpose of the rotation matrix (R^T), eliminating false drop triggers during pitch tilt.
- **Telemetry Ground Truth Pitch Logging:** Separated true ground truth body roll (`pitch_deg`) from complementary filter estimation (`pitch_est_deg`), enabling precise sensor lag and dynamic acceleration error analysis.
- **Backward Driving Negative Velocity:** Corrected reverse driving velocity direction and assertion bounds to ensure negative linear speed is strictly verified.
- **Test Suite Early Exit Vulnerability:** Added process return code validation (`res.returncode == 0`) and strict time/step completion assertions (`time_s >= ...`, `step >= ...`) across all test runners.
- **Cross-Platform Test Execution:** Replaced hardcoded Windows Webots binary paths in all test runners with dynamic resolution (`WEBOTS_EXECUTABLE` environment variable, `PATH`, and standard platform defaults).

### Changed
- Unified per-wheel back-EMF feedforward in `PIDController` (`self_balancing_robot/pid_controller.py`), encoder-feedback PI differential turning, and direct Webots Optuna multi-seed evaluation in `analysis/controllers/pid/`.
- **Floor Environment Simplification:** Updated the arena to a compact 4x4m dark-gray planar indoor test room for high visual contrast with the 30 cm approach sector.
- **Controller Speed Configuration:** Parameterized nominal driving speed and all subsystem constants via frozen SSOT dataclasses in `config.py`.

### Added
- **Single Source of Truth (SSOT) Configuration (`self_balancing_robot/config.py`):** Structured frozen `MechanicsConfig`, `ControlConfig`, `MotorConfig`, `FusionConfig`, `HomingConfig`, and root `RobotConfig` (`CONFIG`) consumed across all core modules and verified by `tests/test_config_consistency.py`.
- **Autonomous IR Receiver-Transmitter Docking & Funnel Guide (`self_balancing_robot/ir_homing.py`):** Implemented differential IR intensity homing, in-place radar scan (`search_turn_rate`), `TCRT5000` proximity stop detection, dynamic Layer 4 status LED (`STATUS_LED_MAT`), and elevated frictionless funnel guide rails (`ir_dock_station`) in `webots/worlds/webots_self_balancing_robot.wbt`, verified by `tests/test_ir_homing.py` and `tests/test_simulation_ir_homing.py`.
- **300 DPI Academic Validation Figures (`analysis/comparison/plot_tuned_system.py`):** Added automated figure generation script producing `python_fig1` through `python_fig5` in `analysis/figures/python/`.
- **Physical DC Motor & TB6612 Voltage/Torque Model:** Implemented `DCMotorModel` (`self_balancing_robot/dc_motor_model.py`) and `pid_controller.py` modeling armature resistance, gear reduction, Back-EMF feedforward, Coulomb/viscous friction, and traction slip limits for direct ESP32 firmware parity.
- **Voltage Controller World & Test Runner:** Added dedicated Webots world `webots/worlds/webots_self_balancing_robot.wbt`, adapter `webots/controllers/webots_main/webots_main.py`, and test runner `tests/test_simulation_pid.py` verifying 30s standing equilibrium under physical torque control.
- **Disturbance Rejection & Push Recovery:** Added interactive impulse simulation (`P` key) delivering lateral perturbing forces via Webots Supervisor API (`addForceWithOffset`) and verified recovery.
- **Physical Dynamic Medicine Box (Spec Module E):** Converted the static medicine box shape into an independent dynamic `Solid` entity (25 g Aspirin box) seated inside a four-walled cassette holster on Layer 4, with realistic contact friction.
- **MPU-6050 Sensor Noise & Complementary Filter:** Injected realistic Gaussian sensor noise on gyro (0.002 rad/s) and accelerometer (0.012 m/s²) and implemented the 98% Gyro + 2% Accel complementary filter in the voltage controller adapter mirroring physical ESP32 firmware.
- **Webots R2025a Simulation Worlds:** Worlds with 4-deck golden ratio chassis (135x95 mm), 4x M3 tij support columns, 85 mm rubber wheels, MPU-6050 IMU, JGB37 motors, 3S battery, and medicine box holster.
- **Keyboard Teleoperation:** Teleoperation support (W/S/A/D/Space/P/R) for driving, turning, braking, external push perturbation, and physics reset.
- **Comprehensive Project Documentation:** Architecture documentation (`AGENTS.md`), project memory, power budget analysis for 3S 18650 Li-ion configuration with 10A BMS, and laser-cutting CAD templates (`docs/cad/`).
