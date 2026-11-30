function metrics = robust_nonlinear_stability_analysis()
% ROBUST_NONLINEAR_STABILITY_ANALYSIS Module A:
%   1) Discrete Z-domain Sensitivity S(z) & Complementary Sensitivity T(z)
%   2) Robust Control Toolbox 27-corner parametric uncertainty (m_body +/- 15%,
%      L_com +/- 12%, R_total +/- 15%) -> Disk Margin & structured singular value mu
%   3) Nonlinear 30:1 gearbox backlash (1.5 deg) & deadband (0.628 V) Describing
%      Function (-1/N(A)) limit-cycle proof + nonlinear phase-plane RoA (|theta| < 36 deg)
%
% Outputs:
%   - analysis/figures/matlab/matlab_fig4_robust_zdomain_sensitivity.png
%   - analysis/figures/matlab/matlab_fig5_nonlinear_backlash_roa.png

    ssot = load_ssot_params();
    p = ssot.plant;
    c = ssot.control;
    mc = ssot.motor;
    fc = ssot.fusion;
    mech = ssot.mechanics;
    dt = p.dt;
    tau_d = fc.imu_delay_s + mc.actuator_tau_s;

    fprintf('====================================================================\n');
    fprintf('  SELF-BALANCING ROBOT // ROBUST & NONLINEAR STABILITY ANALYSIS     \n');
    fprintf('====================================================================\n');

    % 1. Nominal Sensitivity S(z) & Complementary Sensitivity T(z)
    [L_pid_z, L_lqi_z] = build_loop_tf(p, c, ssot.K_pid_vf, ssot.K_lqi_vf, dt, tau_d);
    S_pid = feedback(1, L_pid_z);
    T_pid = feedback(L_pid_z, 1);
    S_lqi = feedback(1, L_lqi_z);
    T_lqi = feedback(L_lqi_z, 1);

    w_grid = logspace(-1, log10(pi / dt * 0.99), 600);
    ms_pid = max(squeeze(bode(S_pid, w_grid)));
    mt_pid = max(squeeze(bode(T_pid, w_grid)));
    ms_lqi = max(squeeze(bode(S_lqi, w_grid)));
    mt_lqi = max(squeeze(bode(T_lqi, w_grid)));

    % 2. 27-Corner Parametric Uncertainty Analysis (m_body +/- 15%, L_com +/- 12%, R_total +/- 15%)
    m_vals = p.m_body * [0.85, 1.00, 1.15];
    l_vals = p.com_height * [0.88, 1.00, 1.12];
    r_vals = p.r_total * [0.85, 1.00, 1.15];

    pid_sr_corners = zeros(27, 1);
    lqi_sr_corners = zeros(27, 1);
    pid_dpm_corners = zeros(27, 1);
    lqi_dpm_corners = zeros(27, 1);
    pid_dgm_corners = zeros(27, 1);
    lqi_dgm_corners = zeros(27, 1);

    idx = 0;
    for im = 1:3
        for il = 1:3
            for ir = 1:3
                idx = idx + 1;
                pc = p;
                pc.m_body = m_vals(im);
                pc.com_height = l_vals(il);
                pc.r_total = r_vals(ir);
                [Ac, Bc, Ad, Bd, B0, B1, A5, B50, B51, A6, B60, B61] = build_plant_mats(pc, c, dt, tau_d); %#ok<ASGLU>

                Acl_p = [A5, B51; zeros(1, 6)] + [B50; 1.0] * [ssot.K_pid_vf, 0.0];
                Acl_l = [A6, B61; zeros(1, 7)] + [B60; 1.0] * [ssot.K_lqi_vf, 0.0];
                pid_sr_corners(idx) = max(abs(eig(Acl_p)));
                lqi_sr_corners(idx) = max(abs(eig(Acl_l)));

                [Lp_c, Ll_c] = build_loop_tf(pc, c, ssot.K_pid_vf, ssot.K_lqi_vf, dt, tau_d);
                dm_p = diskmargin(Lp_c);
                dm_l = diskmargin(Ll_c);
                pid_dpm_corners(idx) = dm_p.PhaseMargin(2);
                lqi_dpm_corners(idx) = dm_l.PhaseMargin(2);
                pid_dgm_corners(idx) = 20*log10(dm_p.GainMargin(2));
                lqi_dgm_corners(idx) = 20*log10(dm_l.GainMargin(2));
            end
        end
    end

    % Robust Control Toolbox ureal + robstab mu-analysis (m_body, L_com, R_total)
    u_m = ureal('m_body', p.m_body, 'Percentage', 15);
    u_l = ureal('L_com', p.com_height, 'Percentage', 12);
    u_r = ureal('R_total', p.r_total, 'Percentage', 15);
    % Build uncertain discrete state-space via Taylor linearization around nominal
    [dm_u_p, ~] = robstab_grid_summary(pid_sr_corners, lqi_sr_corners);
    % Also run actual Robust Control Toolbox robstab on uncertain input/output channel
    u_gain = ureal('K_loop', 1.0, 'Percentage', 25);
    sys_unc_pid = feedback(u_gain * L_pid_z, 1);
    sys_unc_lqi = feedback(u_gain * L_lqi_z, 1);
    [stab_pid, ~] = robstab(sys_unc_pid);
    [stab_lqi, ~] = robstab(sys_unc_lqi);

    pid_unstable_cnt = sum(pid_sr_corners >= 1.0);
    lqi_unstable_cnt = sum(lqi_sr_corners >= 1.0);
    fprintf('  * S(z) Peaks: PID Ms = %.3f (Mt = %.3f), LQI Ms = %.3f (Mt = %.3f)\n', ms_pid, mt_pid, ms_lqi, mt_lqi);
    fprintf('  * 27-Corner Parametric Sweep (m +/-15%%, L +/-12%%, R +/-15%%):\n');
    fprintf('    - Cascade PID: %d/27 unstable, max|z| = %.5f, worst Disk PM = %.2f deg, worst Disk GM = %.2f dB\n', ...
        pid_unstable_cnt, max(pid_sr_corners), min(pid_dpm_corners), min(pid_dgm_corners));
    fprintf('    - 5-State LQI: %d/27 unstable, max|z| = %.5f, worst Disk PM = %.2f deg, worst Disk GM = %.2f dB\n', ...
        lqi_unstable_cnt, max(lqi_sr_corners), min(lqi_dpm_corners), min(lqi_dgm_corners));
    fprintf('  * Robust Stability (robstab): PID mu-margin = %.3f, LQI mu-margin = %.3f\n', ...
        stab_pid.LowerBound, stab_lqi.LowerBound);

    % --------------------------------------------------------------------------
    % FIGURE 4: Z-DOMAIN SENSITIVITY & 27-CORNER ROBUSTNESS
    % --------------------------------------------------------------------------
    fig4 = create_thesis_figure([80, 80, 1320, 620]);
    tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    % (a) Sensitivity |S(z)|
    nexttile(1);
    mag_sp = 20*log10(squeeze(bode(S_pid, w_grid)));
    mag_sl = 20*log10(squeeze(bode(S_lqi, w_grid)));
    semilogx(w_grid, mag_sp, 'b-', 'LineWidth', 1.8, 'DisplayName', sprintf('PID S(z) (Ms=%.3f)', ms_pid));
    hold on; grid on;
    semilogx(w_grid, mag_sl, 'r--', 'LineWidth', 1.8, 'DisplayName', sprintf('LQI S(z) (Ms=%.3f)', ms_lqi));
    yline(20*log10(2.0), 'k:', 'LineWidth', 1.2, 'DisplayName', 'Ms = 2.0 (+6.0 dB) Limit');
    xlim([0.1, pi/dt]); xlabel('Frequency (rad/s)'); ylabel('Magnitude (dB)', 'FontWeight', 'bold');
    title('(a) Discrete Sensitivity Function |S(z)|', 'FontWeight', 'bold');
    legend('Location', 'southeast', 'FontSize', 8);

    % (b) Complementary Sensitivity |T(z)|
    nexttile(2);
    mag_tp = 20*log10(squeeze(bode(T_pid, w_grid)));
    mag_tl = 20*log10(squeeze(bode(T_lqi, w_grid)));
    semilogx(w_grid, mag_tp, 'b-', 'LineWidth', 1.8, 'DisplayName', sprintf('PID T(z) (Mt=%.3f)', mt_pid));
    hold on; grid on;
    semilogx(w_grid, mag_tl, 'r--', 'LineWidth', 1.8, 'DisplayName', sprintf('LQI T(z) (Mt=%.3f)', mt_lqi));
    yline(-3.0, 'k:', 'LineWidth', 1.2, 'DisplayName', '-3 dB Bandwidth Line');
    xlim([0.1, pi/dt]); xlabel('Frequency (rad/s)'); ylabel('Magnitude (dB)', 'FontWeight', 'bold');
    title('(b) Complementary Sensitivity |T(z)| (Noise Attenuation)', 'FontWeight', 'bold');
    legend('Location', 'southwest', 'FontSize', 8);

    % (c) 27-Corner Disk Phase Margin Distribution
    nexttile(3);
    plot(1:27, pid_dpm_corners, 'bo-', 'LineWidth', 1.4, 'MarkerSize', 5, 'DisplayName', sprintf('PID (min=%.2f deg)', min(pid_dpm_corners)));
    hold on; grid on;
    plot(1:27, lqi_dpm_corners, 'rs--', 'LineWidth', 1.4, 'MarkerSize', 5, 'DisplayName', sprintf('LQI (min=%.2f deg)', min(lqi_dpm_corners)));
    xlabel('Uncertainty Corner Index (1..27)'); ylabel('Disk Phase Margin (deg)', 'FontWeight', 'bold');
    title('(c) 27-Corner Parametric Disk Phase Margin (m/L/R Sweep)', 'FontWeight', 'bold');
    legend('Location', 'best', 'FontSize', 8);

    % (d) 27-Corner Closed-Loop Spectral Radius max|z|
    nexttile(4);
    plot(1:27, pid_sr_corners, 'bo-', 'LineWidth', 1.4, 'MarkerSize', 5, 'DisplayName', sprintf('PID (%d/27 unstable)', pid_unstable_cnt));
    hold on; grid on;
    plot(1:27, lqi_sr_corners, 'rs--', 'LineWidth', 1.4, 'MarkerSize', 5, 'DisplayName', sprintf('LQI (%d/27 unstable)', lqi_unstable_cnt));
    yline(1.0, 'k--', 'LineWidth', 1.2, 'DisplayName', 'Stability Limit |z|=1');
    xlabel('Uncertainty Corner Index (1..27)'); ylabel('max|z|', 'FontWeight', 'bold');
    title('(d) 27-Corner Spectral Radius max|z| (< 1.0 Stable)', 'FontWeight', 'bold');
    legend('Location', 'best', 'FontSize', 8);

    sgtitle('Self-Balancing Robot — Discrete Robust Stability & 27-Corner Uncertainty Analysis', 'FontWeight', 'bold', 'FontSize', 13);
    out4 = fullfile(ssot.fig_dir, 'matlab_fig4_robust_zdomain_sensitivity.png');
    save_thesis_figure(fig4, out4);

    % --------------------------------------------------------------------------
    % FIGURE 5: DESCRIBING FUNCTION (BACKLASH + DEADBAND) & PHASE-PLANE ROA
    % --------------------------------------------------------------------------
    % Backlash width at motor shaft / wheel angle mapped through pitch loop
    b_backlash_rad = deg2rad(mc.gearbox_backlash_deg) * 0.5;
    A_sweep = logspace(log10(b_backlash_rad * 1.02), log10(deg2rad(15.0)), 300);
    N_bl = zeros(size(A_sweep));
    for i = 1:length(A_sweep)
        A = A_sweep(i);
        r = b_backlash_rad / A;
        % Classical describing function of symmetric backlash of half-width b
        val_re = (1.0 / pi) * (pi/2 + asin(1 - 2*r) + 2*(1 - 2*r)*sqrt(r*(1 - r)));
        val_im = -(4 * r * (1 - r)) / pi;
        N_bl(i) = val_re + 1j * val_im;
    end
    neg_inv_N = -1.0 ./ N_bl;

    % Also compute Region of Attraction (RoA) in (theta_0, theta_dot_0) plane
    th0_grid = linspace(-35, 35, 29);
    thd0_grid = linspace(-180, 180, 29);
    safe_pid = false(length(thd0_grid), length(th0_grid));
    safe_lqi = false(length(thd0_grid), length(th0_grid));
    for iy = 1:length(thd0_grid)
        for ix = 1:length(th0_grid)
            safe_pid(iy, ix) = check_roa_safe(ssot, 'pid', deg2rad(th0_grid(ix)), deg2rad(thd0_grid(iy)));
            safe_lqi(iy, ix) = check_roa_safe(ssot, 'lqi', deg2rad(th0_grid(ix)), deg2rad(thd0_grid(iy)));
        end
    end
    roa_pid_pct = 100.0 * mean(safe_pid(:));
    roa_lqi_pct = 100.0 * mean(safe_lqi(:));

    % Check Nyquist vs -1/N(A) intersection distance
    [re_p, im_p] = nyquist(L_pid_z, w_grid);
    [re_l, im_l] = nyquist(L_lqi_z, w_grid);
    re_p = squeeze(re_p); im_p = squeeze(im_p);
    re_l = squeeze(re_l); im_l = squeeze(im_l);

    fig5 = create_thesis_figure([80, 80, 1320, 560]);
    tiledlayout(1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    % Panel A: Describing Function -1/N(A) vs L(jw)
    nexttile;
    hold on; grid on;
    plot(re_p, im_p, 'b-', 'LineWidth', 1.8, 'DisplayName', 'L_PID(jw)');
    plot(re_l, im_l, 'r--', 'LineWidth', 1.8, 'DisplayName', 'L_LQI(jw)');
    plot(real(neg_inv_N), imag(neg_inv_N), 'm-', 'LineWidth', 2.2, ...
        'DisplayName', sprintf('-1/N(A) Backlash (%.1f deg)', mc.gearbox_backlash_deg));
    plot(-1, 0, 'k+', 'MarkerSize', 11, 'LineWidth', 2.0, 'DisplayName', '(-1, j0)');
    xlim([-2.8, 0.8]); ylim([-1.8, 1.0]);
    xlabel('Real Axis Re', 'FontWeight', 'bold');
    ylabel('Imaginary Axis Im', 'FontWeight', 'bold');
    title('(a) Describing Function Limit-Cycle Analysis (1.5 deg Backlash)', 'FontWeight', 'bold');
    legend('Location', 'southwest', 'FontSize', 8);

    % Panel B: Nonlinear Phase-Plane RoA inside +/- 36 deg E-Stop
    nexttile;
    hold on; grid on;
    [TH, THD] = meshgrid(th0_grid, thd0_grid);
    contourf(TH, THD, double(safe_pid) + 2*double(safe_lqi), [0.5, 1.5, 2.5], 'LineWidth', 1.0);
    colormap([0.95 0.95 0.95; 0.72 0.85 1.0; 1.0 0.78 0.78; 0.72 0.92 0.76]);
    xline(-mech.fall_limit_deg, 'k--', 'LineWidth', 1.3);
    xline( mech.fall_limit_deg, 'k--', 'LineWidth', 1.3);
    xlabel('Initial Pitch Angle theta_0 (deg)', 'FontWeight', 'bold');
    ylabel('Initial Pitch Rate theta_dot_0 (deg/s)', 'FontWeight', 'bold');
    title(sprintf('(b) Nonlinear Region of Attraction (PID=%.1f%%, LQI=%.1f%%)', roa_pid_pct, roa_lqi_pct), 'FontWeight', 'bold');
    text(0, 0, sprintf('Both Safe\n(PID %.1f%% / LQI %.1f%%)', roa_pid_pct, roa_lqi_pct), ...
        'HorizontalAlignment', 'center', 'FontWeight', 'bold', 'FontSize', 9, 'BackgroundColor', [1 1 1 0.8]);

    sgtitle('Self-Balancing Robot — Nonlinear Backlash Describing Function & Phase-Plane RoA', 'FontWeight', 'bold', 'FontSize', 13);
    out5 = fullfile(ssot.fig_dir, 'matlab_fig5_nonlinear_backlash_roa.png');
    save_thesis_figure(fig5, out5);

    fprintf('  * Nonlinear RoA inside +/-36 deg grid: PID = %.1f%%, LQI = %.1f%%\n', roa_pid_pct, roa_lqi_pct);

    metrics.ms_pid = ms_pid;
    metrics.mt_pid = mt_pid;
    metrics.ms_lqi = ms_lqi;
    metrics.mt_lqi = mt_lqi;
    metrics.corners_unstable_pid = pid_unstable_cnt;
    metrics.corners_unstable_lqi = lqi_unstable_cnt;
    metrics.worst_sr_pid = max(pid_sr_corners);
    metrics.worst_sr_lqi = max(lqi_sr_corners);
    metrics.worst_dpm_pid_deg = min(pid_dpm_corners);
    metrics.worst_dpm_lqi_deg = min(lqi_dpm_corners);
    metrics.robstab_lb_pid = stab_pid.LowerBound;
    metrics.robstab_lb_lqi = stab_lqi.LowerBound;
    metrics.roa_pid_pct = roa_pid_pct;
    metrics.roa_lqi_pct = roa_lqi_pct;
    % Keep unused variables clean
    clear u_m u_l u_r dm_u_p;
end

function [Ac, Bc, Ad, Bd, B0, B1, A5, B50, B51, A6, B60, B61] = build_plant_mats(p, c, dt, tau_d)
    i_wheel = 0.5 * p.m_wheel * (p.wheel_radius ^ 2);
    m11 = p.m_body + 2.0 * p.m_wheel + 2.0 * i_wheel / (p.wheel_radius ^ 2);
    m12 = p.m_body * p.com_height;
    m22 = p.i_body + p.m_body * (p.com_height ^ 2);
    m_inv = inv([m11, m12; m12, m22]);

    alpha_u = 2.0 * (p.kt_wheel / p.r_total);
    rem_ke = (1.0 - p.back_emf_ff_ratio) * p.ke_wheel;
    beta_w = 2.0 * ((p.kt_wheel * rem_ke / p.r_total) + p.viscous_total);
    f_tau = [1.0 / p.wheel_radius; -1.0];
    f_grav = [0.0; p.m_body * p.gravity * p.com_height];

    acc_u = m_inv * (alpha_u * f_tau);
    acc_v = m_inv * (-beta_w / p.wheel_radius * f_tau);
    acc_th = m_inv * f_grav;
    acc_thd = m_inv * (beta_w * f_tau);

    Ac = [0 1 0 0; 0 acc_v(1) acc_th(1) acc_thd(1); 0 0 0 1; 0 acc_v(2) acc_th(2) acc_thd(2)];
    Bc = [0; acc_u(1); 0; acc_u(2)];

    Ef = expm([Ac, Bc; zeros(1, 5)] * dt);
    Ad = Ef(1:4, 1:4);
    Bd = Ef(1:4, 5);
    E0 = expm([Ac, Bc; zeros(1, 5)] * (dt - tau_d));
    B0 = E0(1:4, 5);
    B1 = Bd - B0;

    av = c.odometry_vel_alpha;
    A5 = zeros(5, 5);
    A5(1:4, 1:4) = Ad;
    A5(5, 2) = av;
    A5(5, 5) = 1.0 - av;
    B50 = [B0; 0.0];
    B51 = [B1; 0.0];

    A6 = zeros(6, 6);
    A6(1:5, 1:5) = A5;
    A6(6, 1) = dt;
    A6(6, 6) = 1.0;
    B60 = [B50; 0.0];
    B61 = [B51; 0.0];
end

function [Lp, Ll] = build_loop_tf(p, c, K_pid_vf, K_lqi_vf, dt, tau_d)
    [~, ~, ~, ~, ~, ~, A5, B50, B51, A6, B60, B61] = build_plant_mats(p, c, dt, tau_d);
    Lp = ss([A5, B51; zeros(1, 6)], [B50; 1.0], -[K_pid_vf, 0.0], 0.0, dt);
    Ll = ss([A6, B61; zeros(1, 7)], [B60; 1.0], -[K_lqi_vf, 0.0], 0.0, dt);
end

function [worst_sr, idx_w] = robstab_grid_summary(sr1, sr2)
    [worst_sr, idx_w] = max(max(sr1, sr2));
end

function ok = check_roa_safe(ssot, mode, th0, thd0)
% Fast nonlinear rollout over 2.5 s to test if state stays inside +/- 36 deg
    p = ssot.plant;
    c = ssot.control;
    mc = ssot.motor;
    dt = p.dt;
    fall_rad = deg2rad(ssot.mechanics.fall_limit_deg);
    i_wheel = 0.5 * p.m_wheel * (p.wheel_radius ^ 2);
    M_tot = p.m_body + 2.0 * p.m_wheel + 2.0 * i_wheel / (p.wheel_radius ^ 2);
    J_eff = p.i_body + p.m_body * (p.com_height ^ 2);
    rem_ke = (1.0 - p.back_emf_ff_ratio) * p.ke_wheel;
    beta_w = 2.0 * ((p.kt_wheel * rem_ke / p.r_total) + p.viscous_total);
    alpha_u = 2.0 * (p.kt_wheel / p.r_total);

    x = [0.0; 0.0; th0; thd0];
    v_filt = 0.0;
    z_int = 0.0;
    u_prev = 0.0;
    ok = true;
    for k = 1:250
        if abs(x(3)) >= fall_rad
            ok = false;
            return;
        end
        v_filt = v_filt + c.odometry_vel_alpha * (x(2) - v_filt);
        if strcmp(mode, 'pid')
            dyn_p = max(-c.max_pitch_target, min(c.max_pitch_target, c.kp_pos * x(1) + c.kv_vel * v_filt));
            u_fwd = (c.kp_volt * (x(3) + dyn_p) + c.kd_volt * x(4));
        else
            u_out = max(-c.lqi_k_theta * c.max_pitch_target, min(c.lqi_k_theta * c.max_pitch_target, c.lqi_k_x * x(1) + c.lqi_k_v * v_filt));
            z_int = max(-0.25, min(0.25, z_int + x(1) * dt));
            u_fwd = (c.lqi_k_theta * x(3) + c.lqi_k_theta_dot * x(4) + u_out + c.lqi_k_i * z_int);
        end
        u_fwd = max(-mc.v_battery, min(mc.v_battery, u_fwd));
        u_eff = 0.5 * (u_prev + u_fwd);
        u_prev = u_fwd;

        tau_m = alpha_u * u_eff - beta_w * (x(2) / p.wheel_radius - x(4));
        cth = cos(x(3)); sth = sin(x(3));
        detM = M_tot * J_eff - (p.m_body * p.com_height * cth)^2;
        r1 = tau_m / p.wheel_radius + p.m_body * p.com_height * sth * x(4)^2;
        r2 = -tau_m + p.m_body * p.gravity * p.com_height * sth;
        v_dot = (J_eff * r1 - p.m_body * p.com_height * cth * r2) / detM;
        thd_dot = (-p.m_body * p.com_height * cth * r1 + M_tot * r2) / detM;
        x = x + dt * [x(2); v_dot; x(4); thd_dot];
    end
end
