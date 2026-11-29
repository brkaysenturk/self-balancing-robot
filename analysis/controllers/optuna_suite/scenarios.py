"""Canonical search spaces, scenario suites, and target resolution for Optuna."""

from __future__ import annotations

from pathlib import Path

from analysis.optuna_registry import STUDY_SPECS
import self_balancing_robot.config as _robot_cfg_mod
from self_balancing_robot.config import RobotConfig

ROOT = Path(__file__).resolve().parents[3]

TARGETS: tuple[str, ...] = (
    "pid",
    "lqi",
    "dob",
    "lqi_dob",
    "pid_dob",
    "fusion",
    "turning",
    "homing",
)

PID_KEYS: tuple[str, ...] = (
    "KP_VOLT",
    "KD_VOLT",
    "KV_VEL",
    "KP_POS",
    "KP_VEL_DRIVE",
)

FUSION_KEYS: tuple[str, ...] = (
    "kf_q_angle",
    "kf_q_bias",
    "kf_r_accel",
    "rate_ema_alpha",
)

TURNING_KEYS: tuple[str, ...] = (
    "kp_turn",
    "ki_turn",
    "kp_yaw_hold",
    "turn_friction_tanh_gain",
    "turn_damping_ke_ratio",
)

HOMING_KEYS: tuple[str, ...] = (
    "kp_ir_turn",
    "kp_bearing_turn",
    "cruise_speed_mps",
    "creep_speed_mps",
    "max_homing_turn_rate",
    "dock_align_tolerance_rad",
)

PID_SPACE: dict[str, tuple[float, float]] = {
    k: STUDY_SPECS["pid"].search_space[k] for k in PID_KEYS
}

PID_TRIM_SPACE: dict[str, tuple[float, float]] = {
    "KI_VEL_TRIM": STUDY_SPECS["pid"].search_space["KI_VEL_TRIM"],
}

LQI_QR_SPACE: dict[str, tuple[float, float]] = {
    "q_x": (30.0, 2000.0),
    "q_v": (100.0, 5000.0),
    "q_theta": (500.0, 60000.0),
    "q_theta_dot": (0.15, 18.0),
    "q_i": (10.0, 600.0),
    "r_weight": (0.05, 25.0),
}

LQI_GAIN_SPACE: dict[str, tuple[float, float]] = dict(STUDY_SPECS["lqi"].search_space)
DOB_SPACE: dict[str, tuple[float, float]] = dict(STUDY_SPECS["dob"].search_space)
FUSION_SPACE: dict[str, tuple[float, float]] = dict(STUDY_SPECS["fusion"].search_space)
TURNING_SPACE: dict[str, tuple[float, float]] = dict(STUDY_SPECS["turning"].search_space)
HOMING_SPACE: dict[str, tuple[float, float]] = dict(STUDY_SPECS["homing"].search_space)

LOG_SCALE_PARAMS: frozenset[str] = frozenset(
    set(LQI_QR_SPACE.keys()) | {"kf_q_angle", "kf_q_bias", "kf_r_accel"}
)

DEFAULT_SCENARIOS: dict[str, tuple[int, float, dict[str, str]]] = {
    "push": (3000, 1.0, {"TEST_PUSH_COMMANDS": "500:1.5,1700:-1.5"}),
    "driving": (
        3000,
        1.2,
        {"TEST_DRIVE_COMMANDS": "200:W,1000:SPACE,1600:S,2400:SPACE"},
    ),
    "turns": (
        2200,
        0.9,
        {"TEST_DRIVE_COMMANDS": "200:A,700:SPACE,1000:D,1500:SPACE"},
    ),
    "imu_offset": (
        2200,
        1.1,
        {
            "TEST_PUSH_COMMANDS": "500:1.5,1400:-1.5",
            "DOMAIN_PITCH_OFFSET_DEG": "1.0",
            "DOMAIN_COM_OFFSET_Y_MM": "-1.0",
            "DOMAIN_MOTOR_ASYMMETRY": "-0.04",
        },
    ),
    "low_batt": (
        2200,
        1.0,
        {
            "TEST_DRIVE_COMMANDS": "200:W,900:SPACE",
            "DOMAIN_V_BATTERY": "10.5",
            "DOMAIN_MASS_SCALE": "1.12",
            "DOMAIN_PITCH_OFFSET_DEG": "-0.5",
            "DOMAIN_COM_OFFSET_Y_MM": "1.0",
            "DOMAIN_COM_OFFSET_X_MM": "3.0",
            "DOMAIN_COM_OFFSET_Z_MM": "5.0",
            "DOMAIN_MOTOR_ASYMMETRY": "0.05",
        },
    ),
}

PID_ACCEPTANCE_SCENARIOS: dict[str, tuple[int, float, dict[str, str]]] = {
    "push": DEFAULT_SCENARIOS["push"],
    "push_4n": (1000, 1.0, {"TEST_PUSH_COMMANDS": "400:4.0"}),
    "driving_pid": (
        2600,
        1.2,
        {"TEST_DRIVE_COMMANDS": "200:W,650:SPACE,1600:S,2100:SPACE"},
    ),
    "turns": DEFAULT_SCENARIOS["turns"],
    "imu_offset": DEFAULT_SCENARIOS["imu_offset"],
    "low_batt": DEFAULT_SCENARIOS["low_batt"],
}

FAST_SCENARIOS: dict[str, tuple[int, float, dict[str, str]]] = {
    "driving": (
        1800,
        1.2,
        {"TEST_DRIVE_COMMANDS": "150:W,550:SPACE,950:S,1350:SPACE"},
    ),
    "imu_offset": (
        1600,
        1.1,
        {"TEST_PUSH_COMMANDS": "400:1.5,1000:-1.5", "DOMAIN_PITCH_OFFSET_DEG": "1.0"},
    ),
}

HOMING_SCENARIO: tuple[int, float, dict[str, str]] = (
    2200,
    1.2,
    {"TEST_INIT_POSE": "-0.10,1.12,-0.22", "TEST_DRIVE_COMMANDS": "100:H"},
)

FUSION_SCENARIOS: dict[str, tuple[int, float, dict[str, str]]] = {
    "push": DEFAULT_SCENARIOS["push"],
    "driving_pid": PID_ACCEPTANCE_SCENARIOS["driving_pid"],
    "imu_offset": (
        2200,
        1.2,
        {
            "TEST_PUSH_COMMANDS": "500:1.5,1400:-1.5",
            "DOMAIN_PITCH_OFFSET_DEG": "1.0",
            "DOMAIN_GYRO_BIAS_RADS": "0.015",
        },
    ),
    "low_batt": DEFAULT_SCENARIOS["low_batt"],
}

FUSION_FAST_SCENARIOS: dict[str, tuple[int, float, dict[str, str]]] = {
    "driving": FAST_SCENARIOS["driving"],
    "imu_offset": (
        1600,
        1.2,
        {
            "TEST_PUSH_COMMANDS": "400:1.5,1000:-1.5",
            "DOMAIN_PITCH_OFFSET_DEG": "1.0",
            "DOMAIN_GYRO_BIAS_RADS": "0.015",
        },
    ),
}

TURNING_SCENARIOS: dict[str, tuple[int, float, dict[str, str]]] = {
    "turns": DEFAULT_SCENARIOS["turns"],
    "turns_reverse": (
        2200,
        1.1,
        {"TEST_DRIVE_COMMANDS": "200:A,650:D,1150:SPACE,1450:D,1900:SPACE"},
    ),
    "driving": DEFAULT_SCENARIOS["driving"],
    "low_batt": DEFAULT_SCENARIOS["low_batt"],
}

TURNING_FAST_SCENARIOS: dict[str, tuple[int, float, dict[str, str]]] = {
    "turns": DEFAULT_SCENARIOS["turns"],
    "turns_reverse": (
        1800,
        1.1,
        {"TEST_DRIVE_COMMANDS": "150:A,550:D,950:SPACE,1200:D,1550:SPACE"},
    ),
}

HOMING_SUITE_SCENARIOS: dict[str, tuple[int, float, dict[str, str]]] = {
    "homing_left": (
        2200,
        1.1,
        {"TEST_INIT_POSE": "-0.10,1.12,-0.22", "TEST_DRIVE_COMMANDS": "100:H"},
    ),
    "homing_right": (
        2200,
        1.1,
        {"TEST_INIT_POSE": "0.10,1.12,0.22", "TEST_DRIVE_COMMANDS": "100:H"},
    ),
    "homing_center_angled": (
        2200,
        1.2,
        {"TEST_INIT_POSE": "0.03,1.16,-0.32", "TEST_DRIVE_COMMANDS": "100:H"},
    ),
}

CLEARED_ENV_KEYS: tuple[str, ...] = (
    "PID_PARAMS_FILE",
    "PID_TRIM_GAIN",
    "LQI_GAINS_FILE",
    "DOB_PARAMS_FILE",
    "FUSION_PARAMS_FILE",
    "TURN_PARAMS_FILE",
    "HOMING_PARAMS_FILE",
    "FUSION_RATE_EMA_ALPHA",
    "TEST_INIT_POSE",
    "TEST_DRIVE_COMMANDS",
    "TEST_PUSH_COMMANDS",
    "DOMAIN_V_BATTERY",
    "DOMAIN_MASS_SCALE",
    "DOMAIN_PITCH_OFFSET_DEG",
    "DOMAIN_GYRO_BIAS_RADS",
    "DOMAIN_ENCODER_PPR",
)


def scoring_profile_for_target(target: str) -> str:
    """Hedef kontrolcu/alt-sistem icin uygun maliyet profilini dondurur."""
    if target in ("fusion", "turning", "homing"):
        return target
    return "balance"


def scenarios_for_target(
    target: str,
    *,
    fast: bool = False,
    include_homing: bool = False,
    include_pid_acceptance: bool = True,
) -> dict[str, tuple[int, float, dict[str, str]]]:
    """Hedef alt-sistem icin senaryo paketini olusturur."""
    if target == "fusion":
        raw_scenarios = FUSION_FAST_SCENARIOS if fast else FUSION_SCENARIOS
    elif target == "turning":
        raw_scenarios = TURNING_FAST_SCENARIOS if fast else TURNING_SCENARIOS
    elif target == "homing":
        items = list(HOMING_SUITE_SCENARIOS.items())
        raw_scenarios = dict(items[:2] if fast else items)
    elif target in ("pid", "pid_dob") and not fast and include_pid_acceptance:
        raw_scenarios = PID_ACCEPTANCE_SCENARIOS
    else:
        raw_scenarios = FAST_SCENARIOS if fast else DEFAULT_SCENARIOS

    base_scenarios: dict[str, tuple[int, float, dict[str, str]]] = {
        k: (st, w, dict(ev)) for k, (st, w, ev) in raw_scenarios.items()
    }
    if include_homing and target != "homing":
        base_scenarios["homing"] = (
            HOMING_SCENARIO[0],
            HOMING_SCENARIO[1],
            dict(HOMING_SCENARIO[2]),
        )
    return base_scenarios


def resolve_base_controller(target: str, base_controller: str | None = None) -> str:
    """Hedef optimizasyon modu icin gecerli temel kontrolcuyu ('pid' | 'lqi') dondurur."""
    if target not in TARGETS:
        raise ValueError(f"Unsupported optimization target: {target!r}")
    if base_controller is not None and base_controller not in ("pid", "lqi"):
        raise ValueError(f"Unsupported base_controller: {base_controller!r}")

    if target in ("pid", "pid_dob"):
        if base_controller == "lqi":
            raise ValueError(f"Target {target!r} requires base_controller='pid'")
        return "pid"
    if target in ("lqi", "lqi_dob"):
        if base_controller == "pid":
            raise ValueError(f"Target {target!r} requires base_controller='lqi'")
        return "lqi"
    if target in ("fusion", "turning", "homing"):
        return base_controller or "pid"
    return base_controller or "lqi"


def get_search_space(
    target: str,
    include_trim: bool = False,
) -> dict[str, tuple[float, float]]:
    """Secili hedef icin Optuna arama uzayini olusturur."""
    if target not in TARGETS:
        raise ValueError(f"Unsupported optimization target: {target!r}")

    space: dict[str, tuple[float, float]] = {}
    if target in ("pid", "pid_dob"):
        space.update(PID_SPACE)
        if include_trim:
            space.update(PID_TRIM_SPACE)
    if target in ("lqi", "lqi_dob"):
        space.update(LQI_GAIN_SPACE)
    if target in ("dob", "lqi_dob", "pid_dob"):
        space.update(DOB_SPACE)
    if target == "fusion":
        space.update(FUSION_SPACE)
    elif target == "turning":
        space.update(TURNING_SPACE)
    elif target == "homing":
        space.update(HOMING_SPACE)
    return space


def baseline_trial_params(
    target: str,
    include_trim: bool = False,
    *,
    config: RobotConfig | None = None,
) -> dict[str, float]:
    """Trial 0 karsilastirmasi icin mevcut SSOT taban parametrelerini dondurur."""
    if target not in TARGETS:
        raise ValueError(f"Unsupported optimization target: {target!r}")

    active_cfg = config if config is not None else _robot_cfg_mod.CONFIG
    c = active_cfg.control
    f = active_cfg.fusion
    h = active_cfg.homing
    params: dict[str, float] = {}
    if target in ("pid", "pid_dob"):
        params.update(
            {
                "KP_VOLT": float(c.kp_volt),
                "KD_VOLT": float(c.kd_volt),
                "KV_VEL": float(c.kv_vel),
                "KP_POS": float(c.kp_pos),
                "KP_VEL_DRIVE": float(c.kp_vel_drive),
            }
        )
        if include_trim:
            params["KI_VEL_TRIM"] = float(c.ki_vel_trim)
    if target in ("lqi", "lqi_dob"):
        params.update(
            {
                "k_x": float(c.lqi_k_x),
                "k_v": float(c.lqi_k_v),
                "k_theta": float(c.lqi_k_theta),
                "k_theta_dot": float(c.lqi_k_theta_dot),
                "k_i": float(c.lqi_k_i),
            }
        )
    if target in ("dob", "lqi_dob", "pid_dob"):
        params.update(
            {
                "dob_omega": float(c.dob_omega),
                "dob_q_omega": float(c.dob_q_omega),
                "dob_max_slew_rad_s": float(c.dob_max_slew_rad_s),
                "dob_max_angle_rad": float(c.dob_max_angle_rad),
            }
        )
    if target == "fusion":
        params.update(
            {
                "kf_q_angle": float(f.kf_q_angle),
                "kf_q_bias": float(f.kf_q_bias),
                "kf_r_accel": float(f.kf_r_accel),
                "rate_ema_alpha": float(f.rate_ema_alpha),
            }
        )
    elif target == "turning":
        params.update(
            {
                "kp_turn": float(c.kp_turn),
                "ki_turn": float(c.ki_turn),
                "kp_yaw_hold": float(c.kp_yaw_hold),
                "turn_friction_tanh_gain": float(c.turn_friction_tanh_gain),
                "turn_damping_ke_ratio": float(c.turn_damping_ke_ratio),
            }
        )
    elif target == "homing":
        params.update(
            {
                "kp_ir_turn": float(h.kp_ir_turn),
                "kp_bearing_turn": float(h.kp_bearing_turn),
                "cruise_speed_mps": float(h.cruise_speed_mps),
                "creep_speed_mps": float(h.creep_speed_mps),
                "max_homing_turn_rate": float(h.max_homing_turn_rate),
                "dock_align_tolerance_rad": float(h.dock_align_tolerance_rad),
            }
        )
    return params
