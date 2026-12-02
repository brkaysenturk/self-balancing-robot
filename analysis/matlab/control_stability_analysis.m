function metrics = control_stability_analysis()
% CONTROL_STABILITY_ANALYSIS SSOT classical & discrete stability proof
% for the Two-Wheeled Self-Balancing Robot (Cascade PID Trial #118 vs.
% 5-State LQI Trial #120 + Shared DOB Trial #63) with exact 8 ms hardware lag.
%
% Outputs:
%   - analysis/figures/matlab/matlab_fig1_stability_root_locus.png
%   - analysis/figures/matlab/matlab_fig2_stability_bode_nyquist.png
%   - analysis/figures/matlab/matlab_fig3_stability_step_push_response.png

    ssot = load_ssot_params();
    p = ssot.plant;
    c = ssot.control;
    m_cfg = ssot.motor;
    f_cfg = ssot.fusion;
    mech = ssot.mechanics;
    dt = p.dt;

    fprintf('====================================================================\n');
    fprintf('  SELF-BALANCING ROBOT // CLASSICAL & DISCRETE STABILITY ANALYSIS   \n');
    fprintf('====================================================================\n');

    % Exact ZOH fractional delay split: tau_d = imu_delay_s + actuator_tau_s (8 ms < 10 ms)
    tau_d = f_cfg.imu_delay_s + m_cfg.actuator_tau_s;
    [B_d0, B_d1] = zoh_delay_split(ssot.A_c, ssot.B_c, dt, tau_d);

    % Open-loop continuous poles
    ol_poles_s = eig(ssot.A_c);

    % Nominal closed-loop discrete poles (0 ms vs 8 ms exact lag, including SSOT odometry_vel_alpha)
    cl_pid_nom = eig(ssot.A_d_vf + ssot.B_d_vf * ssot.K_pid_vf);
    cl_lqi_nom = eig(ssot.A_aug_vf + ssot.B_aug_vf * ssot.K_lqi_vf);

    % Delayed closed-loop discrete matrices:
    % PID state: [x(4); v_filt(1); u_prev(1)] (6 states)
    B_d0_vf = [B_d0; 0.0];
    B_d1_vf = [B_d1; 0.0];
    A_lp_pid = [ssot.A_d_vf, B_d1_vf; zeros(1, 6)];
    B_lp_pid = [B_d0_vf; 1.0];
    K_pid_ext = [ssot.K_pid_vf, 0.0];
    A_cl_pid_del = A_lp_pid + B_lp_pid * K_pid_ext;
    cl_pid_del = eig(A_cl_pid_del);

    % LQI state: [x(4); v_filt(1); z_int(1); u_prev(1)] (7 states)
    B_aug0_vf = [B_d0_vf; 0.0];
    B_aug1_vf = [B_d1_vf; 0.0];
    A_lp_lqi = [ssot.A_aug_vf, B_aug1_vf; zeros(1, 7)];
    B_lp_lqi = [B_aug0_vf; 1.0];
    K_lqi_ext = [ssot.K_lqi_vf, 0.0];
    A_cl_lqi_del = A_lp_lqi + B_lp_lqi * K_lqi_ext;
    cl_lqi_del = eig(A_cl_lqi_del);

    sr_pid_nom = max(abs(cl_pid_nom));
    sr_lqi_nom = max(abs(cl_lqi_nom));
    sr_pid_del = max(abs(cl_pid_del));
    sr_lqi_del = max(abs(cl_lqi_del));

    % Open-loop SISO loop transfer functions L(z) for negative-feedback convention (1 + L = 0 => A + B*K)
    L_pid_z = ss(A_lp_pid, B_lp_pid, -K_pid_ext, 0.0, dt);
    L_lqi_z = ss(A_lp_lqi, B_lp_lqi, -K_lqi_ext, 0.0, dt);

    % Gain & Phase margins (allmargin handles conditional inverted-pendulum crossings)
    am_pid = allmargin(L_pid_z);
    am_lqi = allmargin(L_lqi_z);
    [gm_pid_hf, pm_pid_hf, wcg_pid_hf, wcp_pid_hf, gm_pid_lf] = extract_ip_margins(am_pid);
    [gm_lqi_hf, pm_lqi_hf, wcg_lqi_hf, wcp_lqi_hf, gm_lqi_lf] = extract_ip_margins(am_lqi);

    % Disk margins (modern symmetric loop-at-a-time margin for unstable plants)
    dm_pid = diskmargin(L_pid_z);
    dm_lqi = diskmargin(L_lqi_z);

    fprintf('  * Open-loop unstable pole s = +%.4f rad/s\n', max(real(ol_poles_s)));
    fprintf('  * Cascade PID (T#118): max|z|_nom = %.5f, max|z|_8ms = %.5f\n', sr_pid_nom, sr_pid_del);
    fprintf('    HF GM = %.2f dB (@ %.2f rad/s), LF GM = %.2f dB, PM = %.2f deg (@ %.2f rad/s), Disk PM = %.2f deg\n', ...
        gm_pid_hf, wcg_pid_hf, gm_pid_lf, pm_pid_hf, wcp_pid_hf, dm_pid.PhaseMargin(2));
    fprintf('  * 5-State LQI (T#120): max|z|_nom = %.5f, max|z|_8ms = %.5f\n', sr_lqi_nom, sr_lqi_del);
    fprintf('    HF GM = %.2f dB (@ %.2f rad/s), LF GM = %.2f dB, PM = %.2f deg (@ %.2f rad/s), Disk PM = %.2f deg\n', ...
        gm_lqi_hf, wcg_lqi_hf, gm_lqi_lf, pm_lqi_hf, wcp_lqi_hf, dm_lqi.PhaseMargin(2));

    % --------------------------------------------------------------------------
    % FIGURE 1: POLE-ZERO & GAIN ROOT LOCUS SWEEP
    % --------------------------------------------------------------------------
    fig1 = create_thesis_figure([80, 80, 1280, 560]);
    tiledlayout(1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    % Panel A: Discrete z-plane Closed-Loop Poles (with 8 ms hardware lag)
    nexttile;
    hold on; grid on; axis equal;
    th_uc = linspace(0, 2*pi, 400);
    plot(cos(th_uc), sin(th_uc), 'k--', 'LineWidth', 1.1, 'DisplayName', 'Unit Circle |z|=1');
    plot(real(cl_pid_del), imag(cl_pid_del), 'bo', 'MarkerSize', 8, 'LineWidth', 1.8, ...
        'MarkerFaceColor', [0.85, 0.92, 1.0], 'DisplayName', sprintf('Cascade PID T#118 (max|z|=%.4f)', sr_pid_del));
    plot(real(cl_lqi_del), imag(cl_lqi_del), 'rs', 'MarkerSize', 8, 'LineWidth', 1.8, ...
        'MarkerFaceColor', [1.0, 0.88, 0.88], 'DisplayName', sprintf('5-State LQI T#120 (max|z|=%.4f)', sr_lqi_del));
    ol_z = eig(ssot.A_d);
    plot(real(ol_z), imag(ol_z), 'kx', 'MarkerSize', 9, 'LineWidth', 1.8, ...
        'DisplayName', sprintf('Open-Loop Plant (unstable z=%.4f)', max(abs(ol_z))));
    xlim([0.25, 1.18]); ylim([-0.42, 0.42]);
    xlabel('Real Axis Re(z)', 'FontWeight', 'bold');
    ylabel('Imaginary Axis Im(z)', 'FontWeight', 'bold');
    title('(a) 100 Hz z-Plane Closed-Loop Poles (8 ms Lag)', 'FontWeight', 'bold');
    legend('Location', 'southwest', 'FontSize', 9);

    % Panel B: Parametric Gain Sweep (Kp_volt & Kd_volt stability region)
    nexttile;
    hold on; grid on;
    kp_grid = linspace(10, 140, 180);
    kd_vals = [0.40, c.kd_volt, 1.80];
    cols_kd = {[0.65, 0.35, 0.10], [0.05, 0.42, 0.78], [0.10, 0.58, 0.32]};
    for idx_k = 1:length(kd_vals)
        kd_test = kd_vals(idx_k);
        sr_curve = zeros(size(kp_grid));
        for j = 1:length(kp_grid)
            K_tmp = [kp_grid(j) * c.kp_pos, 0.0, kp_grid(j), kd_test, kp_grid(j) * c.kv_vel, 0.0];
            A_tmp = A_lp_pid + B_lp_pid * K_tmp;
            sr_curve(j) = max(abs(eig(A_tmp)));
        end
        lbl = sprintf('Kd_volt = %.4f V/(rad/s)', kd_test);
        if abs(kd_test - c.kd_volt) < 1e-6
            lbl = sprintf('Kd_volt = %.4f (SSOT T#118)', kd_test);
        end
        plot(kp_grid, sr_curve, 'LineWidth', 2.0, 'Color', cols_kd{idx_k}, 'DisplayName', lbl);
    end
    yline(1.0, 'r--', 'LineWidth', 1.4, 'DisplayName', 'Stability Boundary |z|=1');
    plot(c.kp_volt, sr_pid_del, 'bp', 'MarkerSize', 12, 'MarkerFaceColor', [0.15, 0.55, 0.95], ...
        'DisplayName', sprintf('Active SSOT PID (Kp=%.2f, max|z|=%.4f)', c.kp_volt, sr_pid_del));
    xlim([10, 140]); ylim([0.92, 1.15]);
    xlabel('Inner Angle Gain Kp_volt (V/rad)', 'FontWeight', 'bold');
    ylabel('Closed-Loop Spectral Radius max|z|', 'FontWeight', 'bold');
    title('(b) Inner-Loop Gain Sweep & Stability Window (8 ms Lag)', 'FontWeight', 'bold');
    legend('Location', 'northwest', 'FontSize', 9);

    sgtitle('Self-Balancing Robot — Discrete z-Plane Pole Placement & Gain Stability (SSOT)', 'FontWeight', 'bold', 'FontSize', 13);
    out1 = fullfile(ssot.fig_dir, 'matlab_fig1_stability_root_locus.png');
    save_thesis_figure(fig1, out1);

    % --------------------------------------------------------------------------
    % FIGURE 2: BODE & NYQUIST WITH EXACT 8 ms DELAY
    % --------------------------------------------------------------------------
    w_grid = logspace(-1, log10(pi / dt * 0.99), 800);
    [mag_p, ph_p] = bode(L_pid_z, w_grid);
    [mag_l, ph_l] = bode(L_lqi_z, w_grid);
    mag_p = squeeze(mag_p); ph_p = unwrap(deg2rad(squeeze(ph_p))) * 180 / pi;
    mag_l = squeeze(mag_l); ph_l = unwrap(deg2rad(squeeze(ph_l))) * 180 / pi;
    % Align initial phase near 0 or -180 consistently for visualization
    if ph_p(1) > 90, ph_p = ph_p - 360; end
    if ph_l(1) > 90, ph_l = ph_l - 360; end

    fig2 = create_thesis_figure([80, 80, 1320, 620]);
    tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    % Bode Magnitude
    nexttile(1);
    semilogx(w_grid, 20*log10(mag_p), 'b-', 'LineWidth', 1.9, 'DisplayName', 'Cascade PID (T#118)');
    hold on; grid on;
    semilogx(w_grid, 20*log10(mag_l), 'r--', 'LineWidth', 1.9, 'DisplayName', '5-State LQI (T#120)');
    yline(0, 'k:', 'LineWidth', 1.1, 'HandleVisibility', 'off');
    ylabel('Magnitude |L(jw)| (dB)', 'FontWeight', 'bold');
    title(sprintf('(a) Open-Loop Bode Magnitude (PID GM=%.1f dB, LQI GM=%.1f dB)', gm_pid_hf, gm_lqi_hf), 'FontWeight', 'bold');
    legend('Location', 'southwest', 'FontSize', 9);
    xlim([0.1, pi / dt]);

    % Bode Phase
    nexttile(3);
    semilogx(w_grid, ph_p, 'b-', 'LineWidth', 1.9, 'DisplayName', sprintf('PID PM=%.1f deg @ %.1f rad/s', pm_pid_hf, wcp_pid_hf));
    hold on; grid on;
    semilogx(w_grid, ph_l, 'r--', 'LineWidth', 1.9, 'DisplayName', sprintf('LQI PM=%.1f deg @ %.1f rad/s', pm_lqi_hf, wcp_lqi_hf));
    yline(-180, 'k:', 'LineWidth', 1.1, 'DisplayName', '-180 deg Boundary');
    xlabel('Frequency (rad/s)', 'FontWeight', 'bold');
    ylabel('Phase (deg)', 'FontWeight', 'bold');
    title('(b) Open-Loop Bode Phase (Exact 8 ms Lag Included)', 'FontWeight', 'bold');
    legend('Location', 'southwest', 'FontSize', 9);
    xlim([0.1, pi / dt]);

    % Nyquist Plot (spans right column)
    nexttile(2, [2, 1]);
    [re_p, im_p] = nyquist(L_pid_z, w_grid);
    [re_l, im_l] = nyquist(L_lqi_z, w_grid);
    re_p = squeeze(re_p); im_p = squeeze(im_p);
    re_l = squeeze(re_l); im_l = squeeze(im_l);
    hold on; grid on; axis equal;
    plot(re_p, im_p, 'b-', 'LineWidth', 1.8, 'DisplayName', 'L_PID(z) (w > 0)');
    plot(re_p, -im_p, 'b:', 'LineWidth', 1.1, 'HandleVisibility', 'off');
    plot(re_l, im_l, 'r--', 'LineWidth', 1.8, 'DisplayName', 'L_LQI(z) (w > 0)');
    plot(re_l, -im_l, 'r:', 'LineWidth', 1.1, 'HandleVisibility', 'off');
    plot(-1, 0, 'k+', 'MarkerSize', 12, 'LineWidth', 2.2, 'DisplayName', 'Critical Point (-1, j0)');
    th_c = linspace(0, 2*pi, 200);
    plot(-1 + 0.5*cos(th_c), 0.5*sin(th_c), 'g--', 'LineWidth', 1.1, 'DisplayName', 'Sensitivity Circle |1+L|=0.5 (Ms=2)');
    xlim([-3.5, 1.5]); ylim([-2.5, 2.5]);
    xlabel('Real Axis Re(L)', 'FontWeight', 'bold');
    ylabel('Imaginary Axis Im(L)', 'FontWeight', 'bold');
    title(sprintf('(c) Nyquist Diagram (PID Disk PM=%.1f deg, LQI Disk PM=%.1f deg)', dm_pid.PhaseMargin(2), dm_lqi.PhaseMargin(2)), 'FontWeight', 'bold');
    legend('Location', 'northeast', 'FontSize', 9);

    sgtitle('Self-Balancing Robot — Frequency Domain Stability & Nyquist Margins (100 Hz, 8 ms Lag)', 'FontWeight', 'bold', 'FontSize', 13);
    out2 = fullfile(ssot.fig_dir, 'matlab_fig2_stability_bode_nyquist.png');
    save_thesis_figure(fig2, out2);

    % --------------------------------------------------------------------------
    % FIGURE 3: NONLINEAR TIME-DOMAIN BENCHMARK (PID vs LQI vs LQI+DOB)
    % --------------------------------------------------------------------------
    % Scenario A: +10 deg initial pitch recovery (Spec Module A O1.4, 10 s)
    sim_rec_pid = run_nonlinear_sim(ssot, 'pid', false, 10.0, deg2rad(10.0), 0.0, 0.0);
    sim_rec_lqi = run_nonlinear_sim(ssot, 'lqi', false, 10.0, deg2rad(10.0), 0.0, 0.0);
    sim_rec_dob = run_nonlinear_sim(ssot, 'lqi', true,  10.0, deg2rad(10.0), 0.0, 0.0);

    % Scenario B: 1.5 N / 80 ms external push impulse at t = 2.0 s (Spec Module A O1.2)
    sim_psh_pid = run_nonlinear_sim(ssot, 'pid', false, 8.0, 0.0, 1.5, 0.0);
    sim_psh_lqi = run_nonlinear_sim(ssot, 'lqi', false, 8.0, 0.0, 1.5, 0.0);
    sim_psh_dob = run_nonlinear_sim(ssot, 'lqi', true,  8.0, 0.0, 1.5, 0.0);

    % Scenario C: 1.0 m driving step (Spec Module B, v_cmd = 0.20 m/s for 5.0 s -> hold)
    sim_drv_pid = run_nonlinear_sim(ssot, 'pid', false, 9.0, 0.0, 0.0, mech.drive_speed);
    sim_drv_lqi = run_nonlinear_sim(ssot, 'lqi', false, 9.0, 0.0, 0.0, mech.drive_speed);
    sim_drv_dob = run_nonlinear_sim(ssot, 'lqi', true,  9.0, 0.0, 0.0, mech.drive_speed);

    fig3 = create_thesis_figure([80, 80, 1340, 640]);
    tiledlayout(2, 3, 'TileSpacing', 'compact', 'Padding', 'compact');

    % Row 1: Pitch angle
    nexttile(1);
    plot(sim_rec_pid.t, sim_rec_pid.pitch_deg, 'b-', 'LineWidth', 1.7, 'DisplayName', 'Cascade PID');
    hold on; grid on;
    plot(sim_rec_lqi.t, sim_rec_lqi.pitch_deg, 'r--', 'LineWidth', 1.7, 'DisplayName', '5-State LQI');
    plot(sim_rec_dob.t, sim_rec_dob.pitch_deg, 'g-.', 'LineWidth', 1.6, 'DisplayName', 'LQI + DOB');
    yline(mech.fall_limit_deg, 'k:', 'LineWidth', 1.0, 'HandleVisibility', 'off');
    xlabel('Time (s)'); ylabel('Pitch Angle (deg)', 'FontWeight', 'bold');
    title('(a) +10 deg Pitch Recovery (Spec O1.4)', 'FontWeight', 'bold');
    legend('Location', 'northeast', 'FontSize', 8);

    nexttile(2);
    plot(sim_psh_pid.t, sim_psh_pid.pitch_deg, 'b-', 'LineWidth', 1.7, 'DisplayName', sprintf('PID peak=%.2f deg', max(abs(sim_psh_pid.pitch_deg))));
    hold on; grid on;
    plot(sim_psh_lqi.t, sim_psh_lqi.pitch_deg, 'r--', 'LineWidth', 1.7, 'DisplayName', sprintf('LQI peak=%.2f deg', max(abs(sim_psh_lqi.pitch_deg))));
    plot(sim_psh_dob.t, sim_psh_dob.pitch_deg, 'g-.', 'LineWidth', 1.6, 'DisplayName', sprintf('LQI+DOB peak=%.2f deg', max(abs(sim_psh_dob.pitch_deg))));
    xlabel('Time (s)'); ylabel('Pitch Angle (deg)', 'FontWeight', 'bold');
    title('(b) 1.5 N / 80 ms Push Impulse Pitch (t=2.0 s)', 'FontWeight', 'bold');
    legend('Location', 'northeast', 'FontSize', 8);

    nexttile(3);
    plot(sim_drv_pid.t, sim_drv_pid.x, 'b-', 'LineWidth', 1.7, 'DisplayName', sprintf('PID final=%.3f m', sim_drv_pid.x(end)));
    hold on; grid on;
    plot(sim_drv_lqi.t, sim_drv_lqi.x, 'r--', 'LineWidth', 1.7, 'DisplayName', sprintf('LQI final=%.3f m', sim_drv_lqi.x(end)));
    plot(sim_drv_dob.t, sim_drv_dob.x, 'g-.', 'LineWidth', 1.6, 'DisplayName', sprintf('LQI+DOB final=%.3f m', sim_drv_dob.x(end)));
    yline(0.8, 'k:', 'LineWidth', 1.0, 'HandleVisibility', 'off');
    yline(1.2, 'k:', 'LineWidth', 1.0, 'DisplayName', 'Spec [0.8, 1.2] m');
    xlabel('Time (s)'); ylabel('Position x (m)', 'FontWeight', 'bold');
    title('(c) 5 s Forward Drive + 4 s Hold (Spec Module B)', 'FontWeight', 'bold');
    legend('Location', 'southeast', 'FontSize', 8);

    % Row 2: Control voltage
    nexttile(4);
    plot(sim_rec_pid.t, sim_rec_pid.u, 'b-', 'LineWidth', 1.4, 'DisplayName', 'PID'); hold on; grid on;
    plot(sim_rec_lqi.t, sim_rec_lqi.u, 'r--', 'LineWidth', 1.4, 'DisplayName', 'LQI');
    plot(sim_rec_dob.t, sim_rec_dob.u, 'g-.', 'LineWidth', 1.3, 'DisplayName', 'LQI+DOB');
    xlabel('Time (s)'); ylabel('Motor Voltage (V)', 'FontWeight', 'bold');
    title('(d) +10 deg Recovery Control Effort', 'FontWeight', 'bold');
    legend('Location', 'northeast', 'FontSize', 8);

    nexttile(5);
    plot(sim_psh_pid.t, sim_psh_pid.u, 'b-', 'LineWidth', 1.4, 'DisplayName', 'PID'); hold on; grid on;
    plot(sim_psh_lqi.t, sim_psh_lqi.u, 'r--', 'LineWidth', 1.4, 'DisplayName', 'LQI');
    plot(sim_psh_dob.t, sim_psh_dob.u, 'g-.', 'LineWidth', 1.3, 'DisplayName', 'LQI+DOB');
    xlabel('Time (s)'); ylabel('Motor Voltage (V)', 'FontWeight', 'bold');
    title('(e) 1.5 N Push Recovery Control Effort', 'FontWeight', 'bold');
    legend('Location', 'northeast', 'FontSize', 8);

    nexttile(6);
    plot(sim_drv_pid.t, sim_drv_pid.v, 'b-', 'LineWidth', 1.5, 'DisplayName', 'PID'); hold on; grid on;
    plot(sim_drv_lqi.t, sim_drv_lqi.v, 'r--', 'LineWidth', 1.5, 'DisplayName', 'LQI');
    plot(sim_drv_dob.t, sim_drv_dob.v, 'g-.', 'LineWidth', 1.4, 'DisplayName', 'LQI+DOB');
    xlabel('Time (s)'); ylabel('Linear Velocity v (m/s)', 'FontWeight', 'bold');
    title('(f) Drive Linear Velocity Profile (0.20 m/s)', 'FontWeight', 'bold');
    legend('Location', 'southeast', 'FontSize', 8);

    sgtitle('Self-Balancing Robot — Nonlinear Hardware-Fidelity Time-Domain Verification', 'FontWeight', 'bold', 'FontSize', 13);
    out3 = fullfile(ssot.fig_dir, 'matlab_fig3_stability_step_push_response.png');
    save_thesis_figure(fig3, out3);

    metrics = struct();
    metrics.open_loop_unstable_pole_rads = max(real(ol_poles_s));
    metrics.pid_sr_nom = sr_pid_nom;
    metrics.lqi_sr_nom = sr_lqi_nom;
    metrics.pid_sr_8ms = sr_pid_del;
    metrics.lqi_sr_8ms = sr_lqi_del;
    metrics.pid_gm_hf_db = gm_pid_hf;
    metrics.pid_gm_lf_db = gm_pid_lf;
    metrics.pid_pm_deg = pm_pid_hf;
    metrics.pid_disk_pm_deg = dm_pid.PhaseMargin(2);
    metrics.pid_disk_gm_db = 20*log10(dm_pid.GainMargin(2));
    metrics.lqi_gm_hf_db = gm_lqi_hf;
    metrics.lqi_gm_lf_db = gm_lqi_lf;
    metrics.lqi_pm_deg = pm_lqi_hf;
    metrics.lqi_disk_pm_deg = dm_lqi.PhaseMargin(2);
    metrics.lqi_disk_gm_db = 20*log10(dm_lqi.GainMargin(2));
    metrics.push_peak_pitch_pid_deg = max(abs(sim_psh_pid.pitch_deg));
    metrics.push_peak_pitch_lqi_deg = max(abs(sim_psh_lqi.pitch_deg));
    metrics.drive_final_x_pid_m = sim_drv_pid.x(end);
    metrics.drive_final_x_lqi_m = sim_drv_lqi.x(end);
end

function [B_d0, B_d1] = zoh_delay_split(A_c, B_c, dt, tau_d)
% Exact ZOH split for input delay tau_d < dt:
% x(k+1) = A_d * x(k) + B_d0 * u(k) + B_d1 * u(k-1)
    n = size(A_c, 1);
    m = size(B_c, 2);
    aug0 = [A_c, B_c; zeros(m, n + m)] * (dt - tau_d);
    E0 = expm(aug0);
    B_d0 = E0(1:n, n+1:n+m);

    aug_full = [A_c, B_c; zeros(m, n + m)] * dt;
    Ef = expm(aug_full);
    B_full = Ef(1:n, n+1:n+m);
    B_d1 = B_full - B_d0;
end

function [gm_hf_db, pm_hf_deg, wcg_hf, wcp_hf, gm_lf_db] = extract_ip_margins(am)
% Extract upper (high-freq) and lower (conditional low-freq) margins from allmargin
    gm_vals = am.GainMargin;
    gm_freqs = am.GMFrequency;
    if isempty(gm_vals)
        gm_hf_db = Inf; wcg_hf = NaN; gm_lf_db = -Inf;
    else
        [wcg_hf, idx_hf] = max(gm_freqs);
        gm_hf_db = 20*log10(gm_vals(idx_hf));
        [~, idx_lf] = min(gm_freqs);
        gm_lf_db = 20*log10(gm_vals(idx_lf));
    end
    pm_vals = am.PhaseMargin;
    pm_freqs = am.PMFrequency;
    if isempty(pm_vals)
        pm_hf_deg = NaN; wcp_hf = NaN;
    else
        [wcp_hf, idx_p] = max(pm_freqs);
        pm_hf_deg = pm_vals(idx_p);
    end
end

function sim = run_nonlinear_sim(ssot, mode, use_dob, t_end, init_theta_fwd, push_force_n, drive_v)
% Nonlinear 2-wheeled inverted pendulum + hardware lag + motor saturation sim
    p = ssot.plant;
    c = ssot.control;
    mc = ssot.motor;
    fc = ssot.fusion;
    dt = p.dt;
    N = round(t_end / dt) + 1;
    t = (0:N-1)' * dt;

    % Physical inertia/mass constants from SSOT
    i_wheel = 0.5 * p.m_wheel * (p.wheel_radius ^ 2);
    M_tot = p.m_body + 2.0 * p.m_wheel + 2.0 * i_wheel / (p.wheel_radius ^ 2);
    J_eff = p.i_body + p.m_body * (p.com_height ^ 2);

    x_state = [0.0; 0.0; init_theta_fwd; 0.0];
    x_arr = zeros(N, 1);
    v_arr = zeros(N, 1);
    pitch_arr = zeros(N, 1);
    u_arr = zeros(N, 1);

    % Controller internal states
    pitch_trim = 0.0;
    z_int = 0.0;
    target_pos = 0.0;
    is_holding = true;
    hold_blend = 1.0;
    target_vel = 0.0;
    filt_vel = 0.0;
    u_prev = 0.0;
    theta_meas_prev = init_theta_fwd;

    % DOB internal state
    dob_v_ema = 0.0;
    dob_z = 0.0;
    dob_d_hat = 0.0;
    dob_init = false;

    for k = 1:N
        tk = t(k);
        x_pos = x_state(1);
        v_lin = x_state(2);
        th_fwd = x_state(3);
        thd_fwd = x_state(4);

        x_arr(k) = x_pos;
        v_arr(k) = v_lin;
        pitch_arr(k) = rad2deg(-th_fwd); % Webots convention: forward tilt is -pitch

        % 5 ms IMU delay approximation via linear blend
        alpha_imu = fc.imu_delay_s / dt;
        th_meas = (1.0 - alpha_imu) * th_fwd + alpha_imu * theta_meas_prev;
        theta_meas_prev = th_fwd;

        % Drive command schedule (0..5s drive if drive_v > 0, then hold)
        if drive_v > 0 && tk >= 0.5 && tk < 5.5
            desired_v = drive_v;
        else
            desired_v = 0.0;
        end
        target_vel = target_vel + c.cmd_vel_alpha * (desired_v - target_vel);
        filt_vel = filt_vel + c.odometry_vel_alpha * (v_lin - filt_vel);

        % Shared angular-momentum DOB
        if use_dob
            if ~dob_init
                dob_v_ema = v_lin;
                p_mom = c.dob_c_v * dob_v_ema + c.dob_c_w * thd_fwd;
                dob_z = -c.dob_omega * p_mom;
                dob_init = true;
            else
                dob_v_ema = (1.0 - fc.rate_ema_alpha) * dob_v_ema + fc.rate_ema_alpha * v_lin;
                p_mom = c.dob_c_v * dob_v_ema + c.dob_c_w * thd_fwd;
            end
            d_unclamped = dob_z + c.dob_omega * p_mom;
            d_raw = max(-c.dob_max_angle_rad, min(c.dob_max_angle_rad, d_unclamped));
            if d_raw ~= d_unclamped
                dob_z = d_raw - c.dob_omega * p_mom;
            end
            dob_z = dob_z - c.dob_omega * (d_raw + th_meas) * dt;
            q_alpha = max(0.0, min(1.0, c.dob_q_omega * dt));
            max_step = c.dob_max_slew_rad_s * dt;
            d_delta = max(-max_step, min(max_step, q_alpha * (d_raw - dob_d_hat)));
            dob_d_hat = max(-c.dob_max_angle_rad, min(c.dob_max_angle_rad, dob_d_hat + d_delta));
        else
            dob_d_hat = 0.0;
        end

        cmd_is_zero = abs(desired_v) < c.hold_cmd_threshold && abs(target_vel) < c.hold_vel_threshold;
        if strcmp(mode, 'pid')
            pitch_angle = -th_meas;
            rate_angle = -thd_fwd;
            if cmd_is_zero && (is_holding || abs(filt_vel) < c.hold_vel_threshold)
                if ~is_holding
                    is_holding = true;
                    target_pos = x_pos;
                end
                pos_err = x_pos - target_pos;
                hold_blend = min(1.0, hold_blend + dt / 0.25);
                hold_p = c.kp_pos * pos_err + c.kv_vel * filt_vel;
                drv_p = -c.kp_vel_drive * (target_vel - filt_vel);
                dyn_p = max(-c.max_pitch_target, min(c.max_pitch_target, hold_blend * hold_p + (1 - hold_blend) * drv_p));
                if abs(pitch_angle - pitch_trim) < 0.045 && abs(rate_angle) < 0.25
                    tg = c.ki_vel_trim * (0.25 * use_dob + 1.0 * (~use_dob));
                    pitch_trim = max(-c.max_pitch_trim, min(c.max_pitch_trim, pitch_trim + tg * pos_err * dt));
                end
            else
                is_holding = false;
                hold_blend = 0.0;
                target_pos = x_pos;
                dyn_p = -max(-c.max_pitch_target, min(c.max_pitch_target, c.kp_vel_drive * (target_vel - filt_vel)));
            end
            p_tgt = max(-c.max_total_pitch_target, min(c.max_total_pitch_target, dyn_p + pitch_trim));
            u_volts = c.kp_volt * ((pitch_angle - dob_d_hat) - p_tgt) + c.kd_volt * rate_angle;
            u_fwd_cmd = -u_volts;
        else
            u_outer_max = c.lqi_k_theta * c.max_pitch_target;
            u_total_max = c.lqi_k_theta * c.max_total_pitch_target;
            z_int_max = (c.lqi_k_theta * c.max_pitch_trim) / max(c.lqi_k_i, 1e-6);
            if cmd_is_zero && (is_holding || abs(filt_vel) < c.hold_vel_threshold)
                if ~is_holding
                    is_holding = true;
                    target_pos = x_pos;
                end
                pos_err = x_pos - target_pos;
                hold_blend = min(1.0, hold_blend + dt / 0.25);
                u_out = hold_blend * (c.lqi_k_x * pos_err + c.lqi_k_v * filt_vel) + (1 - hold_blend) * c.lqi_k_v * (filt_vel - target_vel);
                u_out = max(-u_outer_max, min(u_outer_max, u_out));
                if abs(th_meas) < 0.045 && abs(thd_fwd) < 0.25
                    z_int = max(-z_int_max, min(z_int_max, z_int + (1.0 - 0.5*use_dob) * pos_err * dt));
                end
            else
                is_holding = false;
                hold_blend = 0.0;
                target_pos = x_pos;
                u_out = max(-u_outer_max, min(u_outer_max, c.lqi_k_v * (filt_vel - target_vel)));
            end
            u_ref = max(-u_total_max, min(u_total_max, u_out + c.lqi_k_i * z_int));
            u_fwd_cmd = (c.lqi_k_theta * (th_meas + dob_d_hat) + u_ref + c.lqi_k_theta_dot * thd_fwd);
        end

        u_fwd_cmd = max(-mc.v_battery, min(mc.v_battery, u_fwd_cmd));
        u_arr(k) = u_fwd_cmd;

        % External push force impulse (1.5 N for 80 ms starting at t = 2.0 s)
        f_ext = 0.0;
        if push_force_n ~= 0.0 && tk >= 2.0 && tk < 2.08
            f_ext = push_force_n;
        end

        % 4 sub-steps RK4 integration with 3 ms actuator lag
        h = dt / 4.0;
        for s_step = 1:4
            u_eff = u_prev + (1.0 - exp(-h * s_step / max(mc.actuator_tau_s, 1e-4))) * (u_fwd_cmd - u_prev);
            k1 = nl_rhs(x_state, u_eff, f_ext, p, M_tot, J_eff);
            k2 = nl_rhs(x_state + 0.5*h*k1, u_eff, f_ext, p, M_tot, J_eff);
            k3 = nl_rhs(x_state + 0.5*h*k2, u_eff, f_ext, p, M_tot, J_eff);
            k4 = nl_rhs(x_state + h*k3, u_eff, f_ext, p, M_tot, J_eff);
            x_state = x_state + (h/6.0)*(k1 + 2*k2 + 2*k3 + k4);
        end
        u_prev = u_fwd_cmd;
    end

    sim.t = t;
    sim.x = x_arr;
    sim.v = v_arr;
    sim.pitch_deg = pitch_arr;
    sim.u = u_arr;
end

function dx = nl_rhs(x, u_fwd, f_ext, p, M_tot, J_eff)
% Nonlinear 2-wheeled inverted pendulum ODE with residual back-EMF & viscous damping
    v = x(2);
    th = x(3);
    thd = x(4);
    rem_ke = (1.0 - p.back_emf_ff_ratio) * p.ke_wheel;
    beta_w = 2.0 * ((p.kt_wheel * rem_ke / p.r_total) + p.viscous_total);
    alpha_u = 2.0 * (p.kt_wheel / p.r_total);

    tau_m = alpha_u * u_fwd - beta_w * (v / p.wheel_radius - thd);
    c_th = cos(th);
    s_th = sin(th);

    M11 = M_tot;
    M12 = p.m_body * p.com_height * c_th;
    M21 = M12;
    M22 = J_eff;
    detM = M11 * M22 - M12 * M21;

    rhs1 = tau_m / p.wheel_radius + p.m_body * p.com_height * s_th * (thd^2) + f_ext;
    rhs2 = -tau_m + p.m_body * p.gravity * p.com_height * s_th + f_ext * p.com_height * c_th;

    v_dot = ( M22 * rhs1 - M12 * rhs2) / detM;
    thd_dot = (-M21 * rhs1 + M11 * rhs2) / detM;
    dx = [v; v_dot; thd; thd_dot];
end
