#!/usr/bin/env python3
"""
================================================================================
MODUL: 5-DURUMLU AYRIK ZAMANLI LQI (DARE) KAZANC TASARIM ARACI
================================================================================
Webots dijital ikizinin fiziksel kutle, agirlik merkezi, eylemsizlik momenti ve
JGB37-520 / TB6612FNG elektromekanik parametrelerinden 100 Hz ayrik zamanli
durum-uzayi matrislerini (A_d, B_d) kurar ve saf NumPy Riccati (DARE) cozucusu
ile 5 durumlu optimal LQI kazanc vektorunu K = [k_x, k_v, k_theta, k_theta_dot, k_i]
hesaplar.

Durum vektoru (ileri +Y ve one egim +theta_fwd konvansiyonu):
    x = [x_pos, v_lin, theta_fwd, theta_dot_fwd, z_int]^T
Giris:
    u_fwd = ileri yonlu motor gerilimi (Webots u_volts = -u_fwd)
================================================================================
"""

from dataclasses import dataclass
import json
from pathlib import Path
import sys

import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[3]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from self_balancing_robot import CONFIG  # noqa: E402


@dataclass(frozen=True)
class PlantParameters:
    """Webots iki tekerlekli denge robotunun fiziksel durum-uzayi parametreleri."""

    m_body: float = 0.910        # Govde + ilac kutusu (1100 g toplam - 2x 95 g tekerlek)
    m_wheel: float = 0.095       # Tek tekerlek + pirinc kaplin kutlesi (kg); webots/worlds/self_balancing_robot.wbt ile eslesir
    wheel_radius: float = CONFIG.mechanics.wheel_radius  # 0.0425 m
    com_height: float = 0.0302   # Tekerlek milinden efektif govde+yuk CoM yuksekligi (m); toplam CoM = 0.025 m
    i_body: float = 0.0021       # 1100 g tam donanimli govde yunuslama (pitch) eylemsizlik momenti (kg*m^2)
    gravity: float = 9.81
    r_total: float = CONFIG.motor.r_armature + CONFIG.motor.driver_resistance  # 4.7 Ohm
    kt_wheel: float = CONFIG.motor.kt_motor * CONFIG.motor.gear_ratio * CONFIG.motor.efficiency
    ke_wheel: float = CONFIG.motor.ke_motor * CONFIG.motor.gear_ratio
    back_emf_ff_ratio: float = CONFIG.control.back_emf_ff_ratio  # 0.85
    viscous_total: float = CONFIG.motor.viscous_friction + 0.001  # Motor + Webots eklem sonumleme
    dt: float = 0.01             # 100 Hz kontrol dongusu


def build_continuous_model(p: PlantParameters = PlantParameters()) -> tuple[np.ndarray, np.ndarray]:
    """
    Dogrusallastirilmis 4-durumlu [x, v, theta_fwd, theta_dot_fwd] surekli zaman
    durum-uzayi modelini (A_c, B_c) dondurur.
    """
    i_wheel = 0.5 * p.m_wheel * (p.wheel_radius ** 2)

    m11 = p.m_body + 2.0 * p.m_wheel + 2.0 * i_wheel / (p.wheel_radius ** 2)
    m12 = p.m_body * p.com_height
    m21 = p.m_body * p.com_height
    m22 = p.i_body + p.m_body * (p.com_height ** 2)
    m_mat = np.array([[m11, m12], [m21, m22]], dtype=float)
    m_inv = np.linalg.inv(m_mat)

    alpha_u = 2.0 * (p.kt_wheel / p.r_total)
    rem_ke = (1.0 - p.back_emf_ff_ratio) * p.ke_wheel
    beta_w = 2.0 * ((p.kt_wheel * rem_ke / p.r_total) + p.viscous_total)

    f_tau = np.array([1.0 / p.wheel_radius, -1.0], dtype=float)
    f_grav = np.array([0.0, p.m_body * p.gravity * p.com_height], dtype=float)

    acc_u = m_inv @ (alpha_u * f_tau)
    acc_v = m_inv @ (-beta_w / p.wheel_radius * f_tau)
    acc_theta = m_inv @ f_grav
    acc_theta_dot = m_inv @ (beta_w * f_tau)

    a_c = np.array(
        [
            [0.0, 1.0, 0.0, 0.0],
            [0.0, acc_v[0], acc_theta[0], acc_theta_dot[0]],
            [0.0, 0.0, 0.0, 1.0],
            [0.0, acc_v[1], acc_theta[1], acc_theta_dot[1]],
        ],
        dtype=float,
    )
    b_c = np.array([[0.0], [acc_u[0]], [0.0], [acc_u[1]]], dtype=float)
    return a_c, b_c


def discretize_zoh(a_c: np.ndarray, b_c: np.ndarray, dt: float) -> tuple[np.ndarray, np.ndarray]:
    """
    Sifirinci dereceden tutucu (ZOH) ayriklastirmasini blok matris usteli
    (18 terimli Taylor serisi) ile SciPy gerektirmeden hesaplar.
    """
    n = a_c.shape[0]
    m = b_c.shape[1]
    aug = np.zeros((n + m, n + m), dtype=float)
    aug[:n, :n] = a_c * dt
    aug[:n, n:] = b_c * dt

    exp_aug = np.eye(n + m, dtype=float)
    term = np.eye(n + m, dtype=float)
    for k in range(1, 18):
        term = (term @ aug) / float(k)
        exp_aug = exp_aug + term

    return exp_aug[:n, :n], exp_aug[:n, n:]


def solve_dare(
    a_d: np.ndarray,
    b_d: np.ndarray,
    q_mat: np.ndarray,
    r_mat: np.ndarray,
    max_iter: int = 5000,
    tol: float = 1e-11,
) -> tuple[np.ndarray, np.ndarray]:
    """Ayrik zamanli cebirsel Riccati denklemini (DARE) iteratif olarak cozer."""
    p_mat = q_mat.copy()
    for _ in range(max_iter):
        bt_p = b_d.T @ p_mat
        s_mat = r_mat + bt_p @ b_d
        k_gain = np.linalg.solve(s_mat, bt_p @ a_d)
        p_next = q_mat + a_d.T @ p_mat @ (a_d - b_d @ k_gain)
        p_next = 0.5 * (p_next + p_next.T)
        if np.max(np.abs(p_next - p_mat)) <= tol * max(1.0, float(np.max(np.abs(p_next)))):
            p_mat = p_next
            break
        p_mat = p_next
    else:
        raise RuntimeError("DARE yakinsamadi; Q/R agirliklarini kontrol edin.")

    bt_p = b_d.T @ p_mat
    k_opt = np.linalg.solve(r_mat + bt_p @ b_d, bt_p @ a_d)
    return k_opt, p_mat


def design_lqi(
    q_diag: tuple[float, float, float, float, float] = (1785.0591, 191.6501, 40264.7278, 0.2487, 158.9742),
    r_weight: float = 0.0635,
    plant: PlantParameters = PlantParameters(),
) -> dict[str, object]:
    """
    5-durumlu [x, v, theta_fwd, theta_dot_fwd, z_int] ayrik zamanli LQI kazanc
    vektorunu ve kapali cevrim kutuplarini hesaplar.
    """
    a_c, b_c = build_continuous_model(plant)
    a_d4, b_d4 = discretize_zoh(a_c, b_c, plant.dt)

    a_d5 = np.zeros((5, 5), dtype=float)
    a_d5[:4, :4] = a_d4
    a_d5[4, 0] = plant.dt
    a_d5[4, 4] = 1.0

    b_d5 = np.zeros((5, 1), dtype=float)
    b_d5[:4, :] = b_d4

    q_mat = np.diag(q_diag)
    r_mat = np.array([[r_weight]], dtype=float)

    k_opt, _ = solve_dare(a_d5, b_d5, q_mat, r_mat)
    k_pos = -k_opt[0]
    cl_eigs = np.linalg.eigvals(a_d5 - b_d5 @ k_opt)
    spectral_radius = float(np.max(np.abs(cl_eigs)))

    return {
        "k_x": float(k_pos[0]),
        "k_v": float(k_pos[1]),
        "k_theta": float(k_pos[2]),
        "k_theta_dot": float(k_pos[3]),
        "k_i": float(k_pos[4]),
        "q_diag": list(q_diag),
        "r_weight": float(r_weight),
        "spectral_radius": spectral_radius,
        "eigenvalues_abs": [float(abs(z)) for z in cl_eigs],
    }


def main(argv: list[str] | None = None) -> None:
    import argparse
    parser = argparse.ArgumentParser(description="5-Durumlu DARE LQI Tasarimi")
    parser.add_argument("--write-gains", action="store_true", help="Mevcut lqi_gains.json uzerine yazmaya izin ver.")
    args = parser.parse_args(argv)

    res = design_lqi()
    out_path = Path(__file__).resolve().parent / "lqi_gains.json"
    if args.write_gains or not out_path.exists():
        out_path.write_text(json.dumps(res, indent=2) + "\n", encoding="utf-8")
        print(f"  Kaydedildi: {out_path}")
    else:
        print(f"  [KORUMA] {out_path} mevcut (direct_gains ezilmedi). Yazmak icin --write-gains verin.")
    print("5-Durumlu Ayrik Zamanli LQI (DARE) Tasarim Ozeti:")
    print(f"  k_x         = {res['k_x']:.4f} V/m")
    print(f"  k_v         = {res['k_v']:.4f} V/(m/s)")
    print(f"  k_theta     = {res['k_theta']:.4f} V/rad")
    print(f"  k_theta_dot = {res['k_theta_dot']:.4f} V/(rad/s)")
    print(f"  k_i         = {res['k_i']:.4f} V/(m*s)")
    print(f"  Spektral yaricap max|lambda| = {res['spectral_radius']:.6f} (< 1.0 kararli)")


if __name__ == "__main__":
    main()
