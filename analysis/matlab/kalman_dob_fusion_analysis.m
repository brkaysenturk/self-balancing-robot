function metrics = kalman_dob_fusion_analysis()
% KALMAN_DOB_FUSION_ANALYSIS Module F:
%   1) Analytical DARE Riccati steady-state analysis of the SSOT 2-state
%      [pitch, gyro_bias] Kalman filter (Optuna Trial #71) vs. v2.1 baseline
%   2) Noise vs. phase-lag Pareto sweep & +1.0 deg mounting-offset / gyro bias rejection
%   3) Shared angular-momentum Disturbance Observer (Trial #63) Q-filter
%      disturbance rejection transfer function |G_d(jw)|
%
% Outputs:
%   - analysis/figures/matlab/matlab_fig9_kalman_dare_and_dob_rejection.png

    ssot = load_ssot_params();
    f = ssot.fusion;
    c = ssot.control;
    dt = ssot.plant.dt;

    fprintf('====================================================================\n');
    fprintf('  SELF-BALANCING ROBOT // KALMAN DARE & DOB REJECTION ANALYSIS      \n');
    fprintf('====================================================================\n');

    % 2-state [pitch; gyro_bias] random-walk discrete model:
    % x(k+1) = [1, -dt; 0, 1] * x(k) + [dt; 0]*gyro + w_k,  y(k) = [1, 0]*x(k) + v_k
    A_kf = [1.0, -dt; 0.0, 1.0];
    C_kf = [1.0, 0.0];

    % Active SSOT Trial #71 vs v2.1 historical baseline (v2_fus)
    Q_t71 = diag([f.kf_q_angle, f.kf_q_bias]);
    R_t71 = f.kf_r_accel;
    [P_t71, K_t71, eig_t71] = idare(A_kf', C_kf', Q_t71, R_t71); %#ok<ASGLU>
    K_t71 = K_t71'; % Steady-state Kalman gain [k_pitch; k_bias]
    % Wait: idare returns K = (C*P*C' + R)^(-1) * C * P * A' -> transpose gives observer gain L = A*P*C'*(C*P*C'+R)^(-1)
    L_t71 = K_t71;
    std_pitch_t71_deg = rad2deg(sqrt(P_t71(1, 1)));
    bw_t71_hz = max(abs(1.0 - eig_t71)) / (2*pi*dt);

    % v2.1 baseline (for quantitative comparison)
    Q_v21 = diag([1.938e-7, 5.532e-8]);
    R_v21 = 0.0031;
    [P_v21, K_v21, eig_v21] = idare(A_kf', C_kf', Q_v21, R_v21); %#ok<ASGLU>
    L_v21 = K_v21';
    std_pitch_v21_deg = rad2deg(sqrt(P_v21(1, 1)));

    % Pareto curve across R_accel and Q_bias
    r_sweep = logspace(-4, -1, 60);
    pareto_std = zeros(size(r_sweep));
    pareto_lag = zeros(size(r_sweep));
    for i = 1:length(r_sweep)
        [Pi, Li, ~] = idare(A_kf', C_kf', Q_t71, r_sweep(i));
        pareto_std(i) = rad2deg(sqrt(Pi(1, 1)));
        % Effective time constant ~ dt / L(1)
        pareto_lag(i) = (dt / max(Li(1), 1e-6)) * 1000.0; % ms
    end
    lag_t71_ms = (dt / max(L_t71(1), 1e-6)) * 1000.0;
    lag_v21_ms = (dt / max(L_v21(1), 1e-6)) * 1000.0;

    % Simulate gyro bias convergence (+0.015 rad/s bias + 0.012 m/s^2 accel noise)
    rng(42);
    N = 1000;
    t = (0:N-1)' * dt;
    true_pitch = deg2rad(3.0 * sin(2*pi*0.4*t) .* (1 - exp(-t/0.5)));
    true_rate  = deg2rad(3.0 * 2*pi*0.4 * cos(2*pi*0.4*t));
    bias_true  = 0.015; % rad/s (~0.86 deg/s)
    gyro_meas  = true_rate + bias_true + f.gyro_noise_std * randn(N, 1);
    accel_meas = true_pitch + (f.accel_noise_std / 9.81) * randn(N, 1);

    [est_t71, bias_t71] = sim_kf(A_kf, C_kf, Q_t71, R_t71, dt, gyro_meas, accel_meas);
    [est_v21, bias_v21] = sim_kf(A_kf, C_kf, Q_v21, R_v21, dt, gyro_meas, accel_meas);
    rmse_t71_deg = rad2deg(sqrt(mean((est_t71(200:end) - true_pitch(200:end)).^2)));
    rmse_v21_deg = rad2deg(sqrt(mean((est_v21(200:end) - true_pitch(200:end)).^2)));
    bias_rmse_t71_degs = rad2deg(sqrt(mean((bias_t71(200:end) - bias_true).^2)));
    bias_rmse_v21_degs = rad2deg(sqrt(mean((bias_v21(200:end) - bias_true).^2)));

    % Shared DOB (Trial #63) effective cascade Q_eff(s) = Q_mom(s) * Q_dob(s)
    s = tf('s');
    Q_dob = c.dob_q_omega / (s + c.dob_q_omega);
    Q_mom = c.dob_omega / (s + c.dob_omega);
    Q_eff = Q_mom * Q_dob;
    w_dob = logspace(-2, 2, 400);
    mag_q = 20*log10(squeeze(bode(Q_dob, w_dob)));
    mag_rej_ideal = 20*log10(squeeze(bode(1 - Q_dob, w_dob)));
    mag_rej = 20*log10(squeeze(bode(1 - Q_eff, w_dob)));
    mag_mom = 20*log10(squeeze(bode(Q_mom, w_dob)));

    fprintf('  * Kalman DARE (Trial #71): SS std = %.4f deg, K = [%.5f, %.5f], tau_eff = %.1f ms\n', ...
        std_pitch_t71_deg, L_t71(1), L_t71(2), lag_t71_ms);
    fprintf('  * Kalman DARE (v2.1 Base): SS std = %.4f deg, K = [%.5f, %.5f], tau_eff = %.1f ms\n', ...
        std_pitch_v21_deg, L_v21(1), L_v21(2), lag_v21_ms);
    fprintf('  * Bias-Rejection RMSE (t>=2 s): T#71 = %.4f deg vs v2.1 = %.4f deg\n', rmse_t71_deg, rmse_v21_deg);
    fprintf('  * Shared DOB (Trial #63): Q-filter fc = %.2f Hz (%.4f rad/s), DC offset attenuation = Inf dB\n', ...
        c.dob_q_omega / (2*pi), c.dob_q_omega);

    % --------------------------------------------------------------------------
    % FIGURE 9: KALMAN DARE & DOB DISTURBANCE REJECTION
    % --------------------------------------------------------------------------
    fig9 = create_thesis_figure([80, 80, 1320, 620]);
    tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    % (a) DARE Noise vs Phase Lag Pareto
    nexttile(1);
    semilogx(pareto_lag, pareto_std, 'k-', 'LineWidth', 1.8, 'DisplayName', 'DARE Pareto Frontier (R_accel sweep)');
    hold on; grid on;
    plot(lag_t71_ms, std_pitch_t71_deg, 'bo', 'MarkerSize', 10, 'MarkerFaceColor', [0.15, 0.55, 0.95], ...
        'DisplayName', sprintf('SSOT T#71 (tau=%.0f ms, std=%.4f deg)', lag_t71_ms, std_pitch_t71_deg));
    plot(lag_v21_ms, std_pitch_v21_deg, 'rs', 'MarkerSize', 9, 'MarkerFaceColor', [0.95, 0.35, 0.35], ...
        'DisplayName', sprintf('v2.1 Base (tau=%.0f ms, std=%.4f deg)', lag_v21_ms, std_pitch_v21_deg));
    xlabel('Effective Correction Time Constant (ms)', 'FontWeight', 'bold');
    ylabel('Steady-State Pitch Std (deg)', 'FontWeight', 'bold');
    title('(a) DARE Riccati Noise vs. Correction Lag Pareto', 'FontWeight', 'bold');
    legend('Location', 'northeast', 'FontSize', 8);

    % (b) Gyro Bias Tracking under 0.015 rad/s Drift
    nexttile(2);
    plot(t, rad2deg(bias_t71), 'b-', 'LineWidth', 1.8, 'DisplayName', sprintf('SSOT (Bias RMSE=%.4f deg/s | Pitch=%.4f deg)', bias_rmse_t71_degs, rmse_t71_deg));
    hold on; grid on;
    plot(t, rad2deg(bias_v21), 'r--', 'LineWidth', 1.6, 'DisplayName', sprintf('v2.1 Base (Bias RMSE=%.4f deg/s | Pitch=%.4f deg)', bias_rmse_v21_degs, rmse_v21_deg));
    yline(rad2deg(bias_true), 'k:', 'LineWidth', 1.4, 'DisplayName', sprintf('True Bias (%.3f deg/s)', rad2deg(bias_true)));
    xlabel('Time (s)'); ylabel('Estimated Gyro Bias (deg/s)', 'FontWeight', 'bold');
    title('(b) Online Gyro Bias Convergence (2-State Kalman)', 'FontWeight', 'bold');
    legend('Location', 'southeast', 'FontSize', 8);

    % (c) DOB Cascade Sensitivity |1 - Q_mom(jw)*Q_dob(jw)|
    nexttile(3);
    semilogx(w_dob, mag_q, 'b-', 'LineWidth', 1.8, 'DisplayName', sprintf('Q-Filter |Q_dob(jw)| (wc=%.2f rad/s)', c.dob_q_omega));
    hold on; grid on;
    semilogx(w_dob, mag_rej, 'g-', 'LineWidth', 1.8, 'DisplayName', 'True Cascade Sensitivity |1 - Q_mom*Q_dob|');
    semilogx(w_dob, mag_rej_ideal, 'g:', 'LineWidth', 1.3, 'DisplayName', 'Q-Filter Alone |1 - Q_dob|');
    semilogx(w_dob, mag_mom, 'r--', 'LineWidth', 1.5, 'DisplayName', sprintf('Momentum Loop |Q_mom| (w_dob=%.4f rad/s)', c.dob_omega));
    xline(c.dob_q_omega, 'k:', 'LineWidth', 1.1, 'HandleVisibility', 'off');
    ylim([-35, 5]); xlabel('Frequency (rad/s)'); ylabel('Magnitude (dB)', 'FontWeight', 'bold');
    title('(c) Shared Momentum DOB (Trial #63) Frequency Shaping', 'FontWeight', 'bold');
    legend('Location', 'southwest', 'FontSize', 8);

    % (d) Rate EMA High-Frequency Noise Attenuation
    nexttile(4);
    z = tf('z', dt);
    alpha_t71 = f.rate_ema_alpha;
    alpha_v21 = 0.9521;
    H_ema_t71 = alpha_t71 / (1 - (1 - alpha_t71)*z^(-1));
    H_ema_v21 = alpha_v21 / (1 - (1 - alpha_v21)*z^(-1));
    w_nyq = logspace(-1, log10(pi/dt), 300);
    semilogx(w_nyq, 20*log10(squeeze(bode(H_ema_t71, w_nyq))), 'b-', 'LineWidth', 1.8, ...
        'DisplayName', sprintf('SSOT T#71 (alpha=%.4f)', alpha_t71));
    hold on; grid on;
    semilogx(w_nyq, 20*log10(squeeze(bode(H_ema_v21, w_nyq))), 'r--', 'LineWidth', 1.8, ...
        'DisplayName', sprintf('v2.1 Base (alpha=%.4f)', alpha_v21));
    xlabel('Frequency (rad/s)'); ylabel('Magnitude (dB)', 'FontWeight', 'bold');
    title('(d) Gyro Rate EMA Filter Frequency Response (100 Hz)', 'FontWeight', 'bold');
    legend('Location', 'southwest', 'FontSize', 8);

    sgtitle('Self-Balancing Robot — 2-State Kalman DARE & Shared DOB Rejection Analysis', 'FontWeight', 'bold', 'FontSize', 13);
    out9 = fullfile(ssot.fig_dir, 'matlab_fig9_kalman_dare_and_dob_rejection.png');
    save_thesis_figure(fig9, out9);

    metrics = struct();
    metrics.t71_ss_pitch_std_deg = std_pitch_t71_deg;
    metrics.v21_ss_pitch_std_deg = std_pitch_v21_deg;
    metrics.t71_tau_ms = lag_t71_ms;
    metrics.v21_tau_ms = lag_v21_ms;
    metrics.t71_bias_rmse_deg = rmse_t71_deg;
    metrics.v21_bias_rmse_deg = rmse_v21_deg;
    metrics.t71_bw_hz = bw_t71_hz;
    metrics.dob_q_cutoff_hz = c.dob_q_omega / (2*pi);
end

function [pitch_est, bias_est] = sim_kf(A, C, Q, R, dt, gyro, accel)
    N = length(gyro);
    pitch_est = zeros(N, 1);
    bias_est = zeros(N, 1);
    x = [accel(1); 0.0];
    P = diag([1e-3, 1e-4]);
    for k = 1:N
        x = A * x + [dt * gyro(k); 0.0];
        P = A * P * A' + Q;
        S = C * P * C' + R;
        K = (P * C') / S;
        x = x + K * (accel(k) - C * x);
        P = (eye(2) - K * C) * P;
        pitch_est(k) = x(1);
        bias_est(k) = x(2);
    end
end
