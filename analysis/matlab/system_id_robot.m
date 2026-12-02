function identified_model = system_id_robot(csv_file)
% SYSTEM_ID_ROBOT Coupled 2-DOF gray-box & actuator system identification
% for the Two-Wheeled Self-Balancing Robot from ESP32 hardware logs or
% Webots digital twin telemetry CSVs.
%
% Usage:
%   identified_model = system_id_robot()              % Auto-discover richest log
%   identified_model = system_id_robot(csv_file_path) % Identify from explicit CSV
%
% Outputs:
%   - analysis/figures/matlab/matlab_fig10_system_id_result.png
%   - analysis/matlab/identified_model.mat

    ssot = load_ssot_params();

    fprintf('====================================================================\n');
    fprintf('  SELF-BALANCING ROBOT // SYSTEM IDENTIFICATION & GRAY-BOX FIT      \n');
    fprintf('====================================================================\n\n');

    % --------------------------------------------------------------------------
    % 1. TELEMETRY AUTO-DISCOVERY & DUAL-FORMAT LOADER (ESP32 / WEBOTS)
    % --------------------------------------------------------------------------
    if nargin < 1 || isempty(csv_file)
        csv_file = discover_richest_telemetry(ssot.project_root);
    elseif ~exist(csv_file, 'file')
        candidate = fullfile(ssot.project_root, csv_file);
        if exist(candidate, 'file')
            csv_file = candidate;
        else
            error('Telemetry file not found: %s', csv_file);
        end
    end

    data = load_robot_telemetry(csv_file, ssot);
    [~, csv_name, csv_ext] = fileparts(csv_file);
    fprintf('>>> Telemetry File : %s%s\n', csv_name, csv_ext);
    fprintf('>>> Data Source    : %s (%s format)\n', data.data_source, data.format_label);

    % Select contiguous valid window centered around peak excitation (max 1500 samples)
    [t, x_meas, u_total_fwd, ~, dt_mean, fs] = select_excited_window(data, ssot);
    theta_fwd = x_meas(:, 3);
    v_meas = x_meas(:, 2);

    fprintf('>>> Analysis Window: %.2f s (%d samples, dt = %.4f s, fs = %.1f Hz)\n\n', ...
        t(end), length(t), dt_mean, fs);

    % --------------------------------------------------------------------------
    % 2. OBSERVABILITY, EXCITATION & NONLINEAR ACTUATOR DIAGNOSTICS
    % --------------------------------------------------------------------------
    fprintf('--- 1) OBSERVABILITY, DELAY, DEADBAND & BACKLASH DIAGNOSTICS ---\n');

    u_std = std(u_total_fwd);
    theta_std_deg = std(rad2deg(theta_fwd));
    v_std = std(v_meas);
    v_max = max(abs(v_meas));

    if u_std > 1e-6 && theta_std_deg > 1e-6
        cmat = corrcoef(u_total_fwd, rad2deg(theta_fwd));
        corr_u_theta = cmat(1, 2);
    else
        corr_u_theta = 0.0;
    end

    low_excitation = (u_std < 0.15) || (theta_std_deg < 0.25);
    if low_excitation
        fprintf('  [WARNING] Low excitation detected (std(u)=%.3f V, std(theta)=%.3f deg).\n', ...
            u_std, theta_std_deg);
        fprintf('            Closed-loop steady holding has limited parameter identifiability.\n');
    end

    % Bench reference constants from docs/hardware_measurements.md
    bench_delay_s = 0.010;
    bench_tau_s = 0.070;
    bench_ke_wheel = 0.3406;
    bench_kw = 1.0 / bench_ke_wheel;
    bench_backlash_deg = 8.25;
    bench_deadband_v = 0.628;

    % Reversal transport delay & mechanical backlash estimation
    reversal_lags = [];
    backlash_vals_deg = [];
    wheel_r = ssot.plant.wheel_radius;
    max_look = max(2, min(25, round(0.25 / dt_mean)));

    for i = 2:(length(u_total_fwd) - max_look)
        if (u_total_fwd(i - 1) * u_total_fwd(i) < 0.0) && ...
                max(abs(u_total_fwd(i - 1)), abs(u_total_fwd(i))) > 0.25
            c_dir = sign(u_total_fwd(i));
            v_start = v_meas(i);
            absorbed_travel_m = 0.0;
            for k = i:min(i + max_look, length(v_meas))
                if k > i
                    absorbed_travel_m = absorbed_travel_m + abs(v_meas(k)) * dt_mean;
                end
                delta_v = (v_meas(k) - v_start) * c_dir;
                if delta_v > 0.008
                    lag_steps = k - i;
                    reversal_lags(end + 1) = lag_steps; %#ok<AGROW>
                    % Effective absorbed wheel angle during reversal engagement
                    est_bl_deg = rad2deg(absorbed_travel_m / max(wheel_r, 1e-4));
                    if est_bl_deg <= 0.05
                        % Fallback angular conversion from velocity threshold crossing
                        est_bl_deg = rad2deg((0.5 * abs(delta_v) * lag_steps * dt_mean) / max(wheel_r, 1e-4));
                    end
                    backlash_vals_deg(end + 1) = est_bl_deg; %#ok<AGROW>
                    break;
                end
            end
        end
    end

    if length(reversal_lags) >= 3
        delay_sec = median(reversal_lags) * dt_mean;
        delay_source = 'Telemetry Reversal Estimation';
    else
        delay_sec = bench_delay_s;
        delay_source = 'Bench Hardware Reference (docs/hardware_measurements.md)';
    end

    if length(backlash_vals_deg) >= 3
        backlash_deg = median(backlash_vals_deg);
        backlash_source = 'Telemetry Reversal Estimation';
    else
        backlash_deg = bench_backlash_deg;
        backlash_source = 'Bench Hardware Reference (docs/hardware_measurements.md)';
    end

    % Breakaway deadband voltage estimation near zero wheel velocity
    dv_dt = [0.0; diff(v_meas)] / dt_mean;
    breakaway_mask = (abs(v_meas) < 0.015) & (abs(dv_dt) > 0.15) & (abs(u_total_fwd) > 0.15);
    deadband_samples = abs(u_total_fwd(breakaway_mask));
    if length(deadband_samples) >= 3
        deadband_v = median(deadband_samples);
        deadband_source = 'Telemetry Breakaway Estimation';
    else
        deadband_v = bench_deadband_v;
        deadband_source = 'Bench Hardware Reference (docs/hardware_measurements.md)';
    end

    fprintf('  * Signal Excitation : std(u) = %.3f V, std(theta) = %.3f deg, std(v) = %.3f m/s (v_max = %.3f m/s)\n', ...
        u_std, theta_std_deg, v_std, v_max);
    fprintf('  * Closed-Loop Corr  : corr(u_fwd, theta_fwd) = %+.4f\n', corr_u_theta);
    fprintf('  * Transport Delay   : %.1f ms [%s]\n', delay_sec * 1000.0, delay_source);
    fprintf('  * Gear Backlash     : %.2f deg [%s]\n', backlash_deg, backlash_source);
    fprintf('  * Breakaway Deadband: %.3f V [%s]\n\n', deadband_v, deadband_source);

    % --------------------------------------------------------------------------
    % 3. PHYSICAL GRAY-BOX COUPLED INVERTED-PENDULUM SYSTEM IDENTIFICATION
    % --------------------------------------------------------------------------
    fprintf('--- 2) GRAY-BOX COUPLED INVERTED-PENDULUM IDENTIFICATION ---\n');

    % Parameter vector: p = [L_com, I_body, kt_scale, b_visc, tau_lag_s]
    p0 = [ssot.plant.com_height, ssot.plant.i_body, 1.0, ssot.plant.viscous_total, ...
          ssot.fusion.imu_delay_s + ssot.motor.actuator_tau_s];
    lb = [0.035, 0.0008, 0.60, 0.0002, 0.000];
    ub = [0.095, 0.0080, 1.40, 0.0150, 0.040];

    horizon_steps = max(2, min(6, round(0.06 / dt_mean)));
    cost_fun = @(p) compute_graybox_cost(p, lb, ub, t, x_meas, u_total_fwd, dt_mean, horizon_steps, ssot);

    opts_opt = optimset('Display', 'off', 'MaxIter', 400, 'TolX', 1e-5, 'TolFun', 1e-5);
    p_raw = fminsearch(cost_fun, p0, opts_opt);
    p_opt = max(lb, min(ub, p_raw));

    % Evaluate both Gray-Box Identified model and SSOT Analytical model over identical horizon
    x_hat_id = simulate_rolling_horizon(p_opt, t, x_meas, u_total_fwd, dt_mean, horizon_steps, ssot);
    x_hat_ssot = simulate_rolling_horizon(p0, t, x_meas, u_total_fwd, dt_mean, horizon_steps, ssot);

    pitch_meas_deg = rad2deg(theta_fwd);
    pitch_id_deg = rad2deg(x_hat_id(:, 3));
    pitch_ssot_deg = rad2deg(x_hat_ssot(:, 3));

    vel_id = x_hat_id(:, 2);
    vel_ssot = x_hat_ssot(:, 2);

    [rmse_pitch_deg, r2_pitch, fit_pitch_pct] = compute_fit_metrics(pitch_meas_deg, pitch_id_deg);
    [rmse_pitch_ssot_deg, r2_pitch_ssot, fit_pitch_ssot_pct] = compute_fit_metrics(pitch_meas_deg, pitch_ssot_deg);

    [rmse_vel_mps, r2_vel, fit_vel_pct] = compute_fit_metrics(v_meas, vel_id);
    [rmse_vel_ssot_mps, r2_vel_ssot, fit_vel_ssot_pct] = compute_fit_metrics(v_meas, vel_ssot);

    % Build physical (back_emf_ff_ratio = 0.0) and control-equivalent (back_emf_ff_ratio = 0.85) models
    [A_c_phys_id, B_c_phys_id, A_d_id, B_d_id] = build_robot_plant(p_opt, ssot, 0.0, dt_mean);
    [A_c_ctrl_id, B_c_ctrl_id, ~, ~] = build_robot_plant(p_opt, ssot, ssot.plant.back_emf_ff_ratio, dt_mean);

    unstable_pole_id_rads = max(real(eig(A_c_ctrl_id)));
    unstable_pole_ssot_rads = max(real(eig(ssot.A_c)));

    L_com_id = p_opt(1);
    I_body_id = p_opt(2);
    kt_scale_id = p_opt(3);
    b_visc_id = p_opt(4);
    tau_lag_id = p_opt(5);
    kt_wheel_id = kt_scale_id * ssot.plant.kt_wheel;

    fprintf('  * Prediction Horizon: %d steps (%.0f ms)\n', horizon_steps, horizon_steps * dt_mean * 1000.0);
    fprintf('  * L_com             : %.4f m (SSOT: %.4f m)\n', L_com_id, ssot.plant.com_height);
    fprintf('  * I_body            : %.5f kg*m^2 (SSOT: %.5f kg*m^2)\n', I_body_id, ssot.plant.i_body);
    fprintf('  * kt_wheel          : %.5f N*m/A (scale=%.3fx, SSOT: %.5f N*m/A)\n', ...
        kt_wheel_id, kt_scale_id, ssot.plant.kt_wheel);
    fprintf('  * Viscous Damping b : %.5f N*m*s/rad (SSOT: %.5f)\n', b_visc_id, ssot.plant.viscous_total);
    fprintf('  * Effective Lag     : %.2f ms (SSOT: %.2f ms)\n', ...
        tau_lag_id * 1000.0, (ssot.fusion.imu_delay_s + ssot.motor.actuator_tau_s) * 1000.0);
    fprintf('  * Open-Loop Pole    : +%.4f rad/s (SSOT: +%.4f rad/s)\n', ...
        unstable_pole_id_rads, unstable_pole_ssot_rads);
    fprintf('  * Pitch Fit (ID)    : RMSE = %.4f deg, R^2 = %.4f, Fit = %.2f%% (SSOT Fit: %.2f%%)\n', ...
        rmse_pitch_deg, r2_pitch, fit_pitch_pct, fit_pitch_ssot_pct);
    fprintf('  * Velocity Fit (ID) : RMSE = %.4f m/s, R^2 = %.4f, Fit = %.2f%% (SSOT Fit: %.2f%%)\n\n', ...
        rmse_vel_mps, r2_vel, fit_vel_pct, fit_vel_ssot_pct);

    % --------------------------------------------------------------------------
    % 4. TRANSFER FUNCTIONS & OPTIONAL SYSTEM IDENTIFICATION TOOLBOX CHECK
    % --------------------------------------------------------------------------
    fprintf('--- 3) IDENTIFIED TRANSFER FUNCTIONS & ACTUATOR COMPARISON ---\n');
    s = tf('s');

    % Bench FOPDT wheel-velocity transfer function from docs/hardware_measurements.md
    G_wheel_bench = (bench_kw / (bench_tau_s * s + 1.0)) * exp(-bench_delay_s * s);

    % Identified effective wheel-velocity FOPDT and SOPDT transfer functions
    d_eq = (kt_wheel_id * ssot.plant.ke_wheel / ssot.plant.r_total) + b_visc_id;
    K_w_id = (kt_wheel_id / ssot.plant.r_total) / max(d_eq, 1e-6);
    J_wheel_eq = 0.5 * ssot.plant.m_wheel * (wheel_r ^ 2) + 0.5 * ssot.plant.m_body * (wheel_r ^ 2);
    tau_w_id = max(0.005, J_wheel_eq / max(d_eq, 1e-6));

    G_wheel_id = (K_w_id / (tau_w_id * s + 1.0)) * exp(-tau_lag_id * s);

    wn = 1.0 / tau_w_id;
    zeta = 0.76; % Reference bench damping ratio for SOPDT visualization (FOPDT-equivalent pole pair)
    G_wheel_sopdt = (K_w_id * (wn ^ 2) / (s ^ 2 + 2.0 * zeta * wn * s + wn ^ 2)) * exp(-tau_lag_id * s);

    % Coupled MIMO/SISO linearized plant transfer functions (control-equivalent convention)
    G_u_to_v = ss(A_c_ctrl_id, B_c_ctrl_id, [0, 1, 0, 0], 0.0, 'InputDelay', tau_lag_id);
    G_u_to_theta = ss(A_c_ctrl_id, B_c_ctrl_id, [0, 0, 1, 0], 0.0, 'InputDelay', tau_lag_id);

    fprintf('1) Bench Motor Wheel-Velocity FOPDT (docs/hardware_measurements.md):\n');
    disp(G_wheel_bench);
    fprintf('2) Identified Wheel-Velocity FOPDT:\n');
    disp(G_wheel_id);
    fprintf('3) Identified Wheel-Velocity SOPDT (wn=%.2f rad/s, zeta=%.2f):\n', wn, zeta);
    disp(G_wheel_sopdt);

    % Optional System Identification Toolbox (iddata + n4sid + tfest + resid) cross-check
    n4sid_summary = struct('available', false, 'fit_percent', NaN, 'order', NaN, 'status', 'Toolbox not invoked');
    sysid_tb = struct('available', false, 'status', 'Toolbox not invoked', ...
        'val_fit_n4sid_pct', NaN, 'val_fit_tf1_pct', NaN, ...
        'resid_whiteness_pct', NaN, 'resid_xcorr_pass_pct', NaN);
    if license('test', 'Identification_Toolbox') && exist('iddata', 'file') && exist('n4sid', 'file')
        try
            y_id_mat = [v_meas, theta_fwd];
            z_id = iddata(y_id_mat, u_total_fwd, dt_mean);
            n_tot = length(v_meas);
            n_tr = max(60, floor(0.70 * n_tot));
            z_tr = z_id(1:n_tr);
            z_val = z_id((n_tr + 1):end);

            sys_n4 = n4sid(z_tr, 4, 'Form', 'canonical');
            [~, fit_n4, ~] = compare(z_val, sys_n4, horizon_steps);
            n4sid_summary.available = true;
            n4sid_summary.order = 4;
            n4sid_summary.fit_percent = mean(fit_n4);
            n4sid_summary.status = 'Converged';

            sysid_tb.available = true;
            sysid_tb.status = 'Converged';
            sysid_tb.val_fit_n4sid_pct = mean(fit_n4);

            if exist('tfest', 'file')
                z_w_tr = iddata(v_meas(1:n_tr), u_total_fwd(1:n_tr), dt_mean);
                z_w_val = iddata(v_meas((n_tr + 1):end), u_total_fwd((n_tr + 1):end), dt_mean);
                sys_w_tf1 = tfest(z_w_tr, 1, 0, NaN);
                [~, fit_w_tf1, ~] = compare(z_w_val, sys_w_tf1);
                pvec_w = getpvec(sys_w_tf1);
                psig_w = sqrt(max(0.0, diag(getcov(sys_w_tf1))));
                e_w = resid(z_w_val, sys_w_tf1);
                [w_white_pct, w_xcorr_pct] = compute_residual_stats( ...
                    double(e_w.OutputData(:)), double(z_w_val.InputData(:)), 20);
                sysid_tb.sys_w_tf1 = sys_w_tf1;
                sysid_tb.tf1_param_vec = pvec_w;
                sysid_tb.tf1_param_sigma = psig_w;
                sysid_tb.val_fit_tf1_pct = fit_w_tf1;
                sysid_tb.resid_whiteness_pct = w_white_pct;
                sysid_tb.resid_xcorr_pass_pct = w_xcorr_pct;
            end

            fprintf('  * System ID Toolbox (70/30 Val) n4sid(4) %d-step Fit: %.2f%%\n', ...
                horizon_steps, n4sid_summary.fit_percent);
            if ~isnan(sysid_tb.val_fit_tf1_pct)
                fprintf('  * System ID Toolbox tfest(1,0) Wheel Val Fit: %.2f%% | Resid 99%% CI: White=%.1f%%, XCorr=%.1f%%\n\n', ...
                    sysid_tb.val_fit_tf1_pct, sysid_tb.resid_whiteness_pct, sysid_tb.resid_xcorr_pass_pct);
            else
                fprintf('\n');
            end
        catch ME
            n4sid_summary.status = sprintf('Skipped (%s)', ME.message);
            sysid_tb.status = n4sid_summary.status;
            fprintf('  * System ID Toolbox cross-check skipped: %s\n\n', ME.message);
        end
    else
        fprintf('  * System ID Toolbox cross-check: unavailable (using gray-box physics solver).\n\n');
    end

    % --------------------------------------------------------------------------
    % 5. THESIS-GRADE 4-PANEL SYSTEM IDENTIFICATION FIGURE (300 DPI)
    % --------------------------------------------------------------------------
    fig = create_thesis_figure([80, 80, 1280, 860]);
    tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    c_meas = [0.106, 0.310, 0.447];   % Navy
    c_id   = [0.663, 0.196, 0.149];   % Crimson
    c_ssot = [0.067, 0.478, 0.396];   % Teal
    c_ref  = [0.424, 0.204, 0.514];   % Purple

    % Panel (a): Pitch Angle Prediction (Measured vs Gray-Box ID vs SSOT)
    ax1 = nexttile(1); %#ok<NASGU>
    plot(t, pitch_meas_deg, 'Color', c_meas, 'LineWidth', 1.6, ...
        'DisplayName', 'Measured Pitch (Telemetry)');
    hold on; grid on; box on;
    plot(t, pitch_id_deg, 'Color', c_id, 'LineWidth', 1.5, ...
        'DisplayName', sprintf('Gray-Box ID (Fit: %.1f%%, RMSE: %.3f deg)', fit_pitch_pct, rmse_pitch_deg));
    plot(t, pitch_ssot_deg, 'Color', c_ssot, 'LineWidth', 1.3, 'LineStyle', '--', ...
        'DisplayName', sprintf('SSOT Analytical (Fit: %.1f%%, RMSE: %.3f deg)', fit_pitch_ssot_pct, rmse_pitch_ssot_deg));
    xlabel('Time (s)', 'FontSize', 10.5, 'FontWeight', 'bold');
    ylabel('Forward Pitch Angle (deg)', 'FontSize', 10.5, 'FontWeight', 'bold');
    title(sprintf('(a) Pitch Dynamics Fit (%d-Step / %.0f ms Horizon)', horizon_steps, horizon_steps * dt_mean * 1000.0), ...
        'FontSize', 11, 'FontWeight', 'bold');
    p_all = [pitch_meas_deg; pitch_id_deg; pitch_ssot_deg];
    p_span = max(0.5, max(abs(p_all)) * 1.25);
    ylim([-p_span, p_span]);
    legend('Location', 'best', 'FontSize', 8.5);

    % Panel (b): Linear Velocity Prediction (Measured vs Gray-Box ID vs SSOT)
    ax2 = nexttile(2); %#ok<NASGU>
    plot(t, v_meas, 'Color', c_meas, 'LineWidth', 1.6, ...
        'DisplayName', 'Measured Velocity (Telemetry)');
    hold on; grid on; box on;
    plot(t, vel_id, 'Color', c_id, 'LineWidth', 1.5, ...
        'DisplayName', sprintf('Gray-Box ID (Fit: %.1f%%, RMSE: %.4f m/s)', fit_vel_pct, rmse_vel_mps));
    plot(t, vel_ssot, 'Color', c_ssot, 'LineWidth', 1.3, 'LineStyle', '--', ...
        'DisplayName', sprintf('SSOT Analytical (Fit: %.1f%%, RMSE: %.4f m/s)', fit_vel_ssot_pct, rmse_vel_ssot_mps));
    xlabel('Time (s)', 'FontSize', 10.5, 'FontWeight', 'bold');
    ylabel('Linear Velocity (m/s)', 'FontSize', 10.5, 'FontWeight', 'bold');
    title('(b) Wheel Odometry Velocity Fit (Coupled 2-DOF Model)', 'FontSize', 11, 'FontWeight', 'bold');
    v_all = [v_meas; vel_id; vel_ssot];
    v_span = max(0.05, max(abs(v_all)) * 1.25);
    ylim([-v_span, v_span]);
    legend('Location', 'best', 'FontSize', 8.5);

    % Panel (c): Actuator Deadband & Voltage-Velocity Hysteresis Map
    ax3 = nexttile(3); %#ok<NASGU>
    idx_sub = 1:min(1200, length(u_total_fwd));
    scatter(u_total_fwd(idx_sub), v_meas(idx_sub), 16, c_meas, 'filled', 'MarkerFaceAlpha', 0.45, ...
        'DisplayName', 'Telemetry Samples (u_fwd vs v)');
    hold on; grid on; box on;
    xline(0.0, 'Color', [0.35 0.35 0.35], 'LineStyle', '--', 'LineWidth', 0.9, 'HandleVisibility', 'off');
    yline(0.0, 'Color', [0.35 0.35 0.35], 'LineStyle', '--', 'LineWidth', 0.9, 'HandleVisibility', 'off');
    xline(deadband_v, 'Color', c_id, 'LineStyle', ':', 'LineWidth', 1.6, ...
        'DisplayName', sprintf('Deadband +/-%.3f V', deadband_v));
    xline(-deadband_v, 'Color', c_id, 'LineStyle', ':', 'LineWidth', 1.6, 'HandleVisibility', 'off');
    u_lim = max([1.5, deadband_v * 1.6, max(abs(u_total_fwd)) * 1.15]);
    xlim([-u_lim, u_lim]);
    ylim([-v_span, v_span]);
    xlabel('Mean Forward Motor Voltage u_fwd (V)', 'FontSize', 10.5, 'FontWeight', 'bold');
    ylabel('Measured Linear Velocity (m/s)', 'FontSize', 10.5, 'FontWeight', 'bold');
    title(sprintf('(c) Actuator Deadband (%.3f V) & Backlash (%.2f deg)', deadband_v, backlash_deg), ...
        'FontSize', 11, 'FontWeight', 'bold');
    legend('Location', 'northwest', 'FontSize', 8.5);

    % Panel (d): Wheel Actuator Step Response (Bench FOPDT vs ID FOPDT vs SOPDT)
    ax4 = nexttile(4); %#ok<NASGU>
    t_step = linspace(0.0, 0.35, 400);
    G_fopdt_bench_tf = tf(bench_kw, [bench_tau_s, 1.0], 'InputDelay', bench_delay_s);
    G_fopdt_id_tf = tf(K_w_id, [tau_w_id, 1.0], 'InputDelay', tau_lag_id);
    G_sopdt_id_tf = tf(K_w_id * (wn ^ 2), [1.0, 2.0 * zeta * wn, wn ^ 2], 'InputDelay', tau_lag_id);

    [y_bench_s, t_out] = step(G_fopdt_bench_tf, t_step);
    [y_id_s, ~] = step(G_fopdt_id_tf, t_step);
    [y_sopdt_s, ~] = step(G_sopdt_id_tf, t_step);
    y_bench_s = squeeze(y_bench_s);
    y_id_s = squeeze(y_id_s);
    y_sopdt_s = squeeze(y_sopdt_s);

    plot(t_out, y_bench_s, 'Color', c_ref, 'LineWidth', 1.7, 'LineStyle', '-.', ...
        'DisplayName', sprintf('Bench FOPDT (Kw=%.2f, tau=%.0f ms, lag=%.0f ms)', bench_kw, bench_tau_s * 1000.0, bench_delay_s * 1000.0));
    hold on; grid on; box on;
    plot(t_out, y_id_s, 'Color', c_id, 'LineWidth', 1.8, ...
        'DisplayName', sprintf('Identified FOPDT (Kw=%.2f, tau=%.1f ms, lag=%.1f ms)', K_w_id, tau_w_id * 1000.0, tau_lag_id * 1000.0));
    plot(t_out, y_sopdt_s, 'Color', c_ssot, 'LineWidth', 1.5, 'LineStyle', '--', ...
        'DisplayName', sprintf('Identified SOPDT (wn=%.1f rad/s, zeta=%.2f)', wn, zeta));
    xline(tau_lag_id, 'Color', [0.25 0.25 0.25], 'LineStyle', ':', 'LineWidth', 1.2, 'HandleVisibility', 'off');
    y_step_max = max([1.0; y_bench_s(:); y_id_s(:); y_sopdt_s(:)]) * 1.22;
    xlim([0.0, 0.35]);
    ylim([-0.05 * y_step_max, y_step_max]);
    xlabel('Time (s)', 'FontSize', 10.5, 'FontWeight', 'bold');
    ylabel('Wheel Angular Speed (rad/s per V)', 'FontSize', 10.5, 'FontWeight', 'bold');
    title(sprintf('(d) Actuator Step & Pole Summary (p_id=+%.2f vs p_ssot=+%.2f rad/s)', ...
        unstable_pole_id_rads, unstable_pole_ssot_rads), 'FontSize', 11, 'FontWeight', 'bold');
    legend('Location', 'southeast', 'FontSize', 8.0);

    sgtitle(sprintf('Self-Balancing Robot — %s System ID (%.1f s Window)\n[L_com=%.4f m, I_body=%.5f kg*m^2, lag=%.1f ms, V_db=%.3f V, Pitch Fit=%.1f%%]', ...
        data.data_source, t(end), L_com_id, I_body_id, tau_lag_id * 1000.0, deadband_v, fit_pitch_pct), ...
        'FontSize', 11.5, 'FontWeight', 'bold', 'Interpreter', 'none');

    fig_path = fullfile(ssot.fig_dir, 'matlab_fig10_system_id_result.png');
    save_thesis_figure(fig, fig_path);
    fprintf('>>> 300 DPI Figure Saved: %s\n', fig_path);

    % --------------------------------------------------------------------------
    % 6. EXPORT IDENTIFIED MODEL (IDENTIFIED_MODEL.MAT)
    % --------------------------------------------------------------------------
    identified_model = struct();
    identified_model.data_source = data.data_source;
    identified_model.format_label = data.format_label;
    identified_model.csv_file = csv_file;
    identified_model.sample_count = length(t);
    identified_model.dt_mean = dt_mean;
    identified_model.fs_hz = fs;
    identified_model.horizon_steps = horizon_steps;
    identified_model.low_excitation = low_excitation;
    identified_model.u_std = u_std;
    identified_model.theta_std_deg = theta_std_deg;
    identified_model.v_std = v_std;
    identified_model.v_max = v_max;
    identified_model.corr_u_theta = corr_u_theta;

    identified_model.L_com_m = L_com_id;
    identified_model.I_body_kgm2 = I_body_id;
    identified_model.kt_scale = kt_scale_id;
    identified_model.kt_wheel = kt_wheel_id;
    identified_model.b_viscous = b_visc_id;
    identified_model.tau_lag_s = tau_lag_id;
    identified_model.tau_lag_ms = tau_lag_id * 1000.0;

    identified_model.delay_s = delay_sec;
    identified_model.delay_ms = delay_sec * 1000.0;
    identified_model.delay_source = delay_source;
    identified_model.backlash_deg = backlash_deg;
    identified_model.backlash_source = backlash_source;
    identified_model.deadband_v = deadband_v;
    identified_model.deadband_source = deadband_source;

    identified_model.A_c_phys_id = A_c_phys_id;
    identified_model.B_c_phys_id = B_c_phys_id;
    identified_model.A_c_ctrl_id = A_c_ctrl_id;
    identified_model.B_c_ctrl_id = B_c_ctrl_id;
    identified_model.A_d_id = A_d_id;
    identified_model.B_d_id = B_d_id;
    identified_model.unstable_pole_id_rads = unstable_pole_id_rads;
    identified_model.unstable_pole_ssot_rads = unstable_pole_ssot_rads;

    identified_model.K_w_id = K_w_id;
    identified_model.tau_w_id_s = tau_w_id;
    identified_model.wn_sopdt = wn;
    identified_model.zeta_sopdt = zeta;
    identified_model.G_wheel_bench = G_wheel_bench;
    identified_model.G_wheel_id = G_wheel_id;
    identified_model.G_wheel_sopdt = G_wheel_sopdt;
    identified_model.G_u_to_v = G_u_to_v;
    identified_model.G_u_to_theta = G_u_to_theta;

    identified_model.rmse_pitch_deg = rmse_pitch_deg;
    identified_model.r2_pitch = r2_pitch;
    identified_model.fit_pitch_pct = fit_pitch_pct;
    identified_model.rmse_pitch_ssot_deg = rmse_pitch_ssot_deg;
    identified_model.r2_pitch_ssot = r2_pitch_ssot;
    identified_model.fit_pitch_ssot_pct = fit_pitch_ssot_pct;

    identified_model.rmse_vel_mps = rmse_vel_mps;
    identified_model.r2_vel = r2_vel;
    identified_model.fit_vel_pct = fit_vel_pct;
    identified_model.rmse_vel_ssot_mps = rmse_vel_ssot_mps;
    identified_model.r2_vel_ssot = r2_vel_ssot;
    identified_model.fit_vel_ssot_pct = fit_vel_ssot_pct;

    identified_model.n4sid = n4sid_summary;
    identified_model.sysid_toolbox = sysid_tb;
    identified_model.fig_path = fig_path;
    identified_model.timestamp = char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss'));

    mat_path = fullfile(ssot.script_dir, 'identified_model.mat');
    save(mat_path, 'identified_model');
    fprintf('>>> Identified Model Saved: %s\n\n', mat_path);
    fprintf('====================================================================\n');
    fprintf('  SYSTEM IDENTIFICATION COMPLETE!                                   \n');
    fprintf('====================================================================\n');
end

% ==============================================================================
% HELPER FUNCTIONS
% ==============================================================================
function csv_file = discover_richest_telemetry(project_root)
    logs_root = fullfile(project_root, 'logs');
    if ~exist(logs_root, 'dir')
        error('Logs directory not found: %s', logs_root);
    end

    % Strict priority tiers: real ESP32 hardware -> driving -> validation -> telemetry
    tier_groups = {
        {fullfile(logs_root, 'hardware'), fullfile(logs_root, 'telemetry', 'hardware')}, ...
        {fullfile(logs_root, 'pid_tuning', 'validation', 'driving')}, ...
        {fullfile(logs_root, 'validation')}, ...
        {fullfile(logs_root, 'telemetry')}
    };

    for t_idx = 1:length(tier_groups)
        candidates = collect_csv_candidates(tier_groups{t_idx});
        if ~isempty(candidates)
            csv_file = select_best_candidate(candidates);
            return;
        end
    end

    error('No telemetry CSV file found under %s', logs_root);
end

function candidates = collect_csv_candidates(dir_list)
    candidates = struct('folder', {}, 'name', {}, 'bytes', {}, 'datenum', {});
    for i = 1:length(dir_list)
        d = dir_list{i};
        if ~exist(d, 'dir')
            continue;
        end
        found = dir(fullfile(d, '**', '*.csv'));
        for j = 1:length(found)
            nm = lower(found(j).name);
            if found(j).isdir || found(j).bytes < 256
                continue;
            end
            if endsWith(nm, '_events.csv') || strcmp(nm, 'evaluation.csv')
                continue;
            end
            candidates(end + 1) = struct( ... %#ok<AGROW>
                'folder', found(j).folder, ...
                'name', found(j).name, ...
                'bytes', found(j).bytes, ...
                'datenum', found(j).datenum);
        end
    end
end

function best_path = select_best_candidate(candidates)
    [~, order] = sort([candidates.datenum], 'descend');
    n_check = min(25, length(order));
    best_clean_score = -1.0;
    best_clean_path = '';
    best_any_score = -1.0;
    best_any_path = fullfile(candidates(order(1)).folder, candidates(order(1)).name);

    for k = 1:n_check
        c = candidates(order(k));
        fpath = fullfile(c.folder, c.name);
        try
            opts = detectImportOptions(fpath);
            opts.VariableNamingRule = 'preserve';
            tbl = readtable(fpath, opts);
            vars = tbl.Properties.VariableNames;

            v_col = [];
            p_col = [];
            rate_col = [];
            if ismember('vel_meas_mps', vars)
                v_col = double(tbl.vel_meas_mps);
            elseif ismember('Vel_mps', vars)
                v_col = double(tbl.Vel_mps);
            end
            if ismember('pitch_deg', vars)
                p_col = double(tbl.pitch_deg);
            elseif ismember('Pitch_Deg', vars)
                p_col = double(tbl.Pitch_Deg);
            elseif ismember('pitch_est_deg', vars)
                p_col = double(tbl.pitch_est_deg);
            end
            if ismember('pitch_rate_dps', vars)
                rate_col = double(tbl.pitch_rate_dps);
            end

            if isempty(v_col) || isempty(p_col) || height(tbl) < 40
                continue;
            end

            valid = isfinite(v_col) & isfinite(p_col);
            if ~isempty(rate_col)
                valid = valid & isfinite(rate_col);
            end
            if sum(valid) < 40
                continue;
            end

            score = std(v_col(valid)) + 0.05 * std(p_col(valid));
            is_clean = (max(abs(p_col(valid))) <= 20.0) && (max(abs(v_col(valid))) <= 0.80);
            if ~isempty(rate_col)
                is_clean = is_clean && (max(abs(rate_col(valid))) <= 180.0);
            end

            if is_clean && score > best_clean_score
                best_clean_score = score;
                best_clean_path = fpath;
            end
            if (max(abs(p_col(valid))) <= 25.0) && score > best_any_score
                best_any_score = score;
                best_any_path = fpath;
            end
        catch
            continue;
        end
    end

    if ~isempty(best_clean_path)
        best_path = best_clean_path;
    else
        best_path = best_any_path;
    end
end

function data = load_robot_telemetry(csv_file, ssot)
    is_hw_path = contains(lower(strrep(csv_file, '\', '/')), '/logs/hardware/') || ...
                 contains(lower(strrep(csv_file, '\', '/')), '/logs/telemetry/hardware/');

    data = struct();
    parsed_tabular = false;

    try
        opts = detectImportOptions(csv_file);
        opts.VariableNamingRule = 'preserve';
        tbl = readtable(csv_file, opts);
        vars = tbl.Properties.VariableNames;
        if ~isempty(vars) && (ismember('pitch_deg', vars) || ismember('pitch_est_deg', vars) || ismember('Pitch_Deg', vars))
            parsed_tabular = true;
        end
    catch
        tbl = table();
        vars = {};
    end

    if parsed_tabular && (ismember('cmd_left_volts', vars) || ismember('pitch_deg', vars) || ismember('pitch_est_deg', vars))
        % Format A: TelemetryLogger / Webots CSV
        n = height(tbl);
        if ismember('time_s', vars)
            t_raw = double(tbl.time_s);
        else
            t_raw = (0:n-1)' * ssot.plant.dt;
        end

        if ismember('pitch_deg', vars)
            pitch_deg_raw = double(tbl.pitch_deg);
        else
            pitch_deg_raw = double(tbl.pitch_est_deg);
        end
        theta_fwd = -deg2rad(pitch_deg_raw);

        if ismember('vel_meas_mps', vars)
            v_meas = double(tbl.vel_meas_mps);
        else
            v_meas = zeros(n, 1);
        end

        if ismember('cmd_left_volts', vars) && ismember('cmd_right_volts', vars)
            u_total_fwd = -0.5 * (double(tbl.cmd_left_volts) + double(tbl.cmd_right_volts));
        elseif ismember('cmd_left_volts', vars)
            u_total_fwd = -double(tbl.cmd_left_volts);
        else
            error('Missing cmd_left_volts/cmd_right_volts columns in Webots telemetry: %s', csv_file);
        end

        dt_est = median(diff(t_raw(isfinite(t_raw))));
        if isempty(dt_est) || ~isfinite(dt_est) || dt_est <= 0
            dt_est = ssot.plant.dt;
        end

        if ismember('pitch_rate_dps', vars)
            theta_dot_fwd = -deg2rad(double(tbl.pitch_rate_dps));
        else
            theta_dot_fwd = gradient(theta_fwd, dt_est);
        end

        if ismember('pos_m', vars)
            pos_m = double(tbl.pos_m);
        else
            pos_m = cumtrapz(t_raw, v_meas);
        end

        data.format_label = 'Webots TelemetryLogger CSV';
        data.data_source = ternary(is_hw_path, 'ESP32 Hardware Telemetry', 'Webots Digital Twin Telemetry');

    elseif parsed_tabular && ismember('Pitch_Deg', vars) && ismember('PWM_L', vars) && ismember('PWM_R', vars)
        % Format B1: Tabular ESP32 Serial Plotter CSV
        n = height(tbl);
        if ismember('time_s', vars)
            t_raw = double(tbl.time_s);
        else
            t_raw = (0:n-1)' * 0.05; % 20 Hz teleopTask period
        end

        pitch_deg_raw = double(tbl.Pitch_Deg);
        theta_fwd = deg2rad(pitch_deg_raw);

        if ismember('Vel_mps', vars)
            v_meas = double(tbl.Vel_mps);
        else
            v_meas = zeros(n, 1);
        end

        pwm_mean = 0.5 * (double(tbl.PWM_L) + double(tbl.PWM_R));
        u_total_fwd = pwm_mean * (ssot.motor.v_battery / ssot.motor.max_pwm);

        dt_est = median(diff(t_raw(isfinite(t_raw))));
        if isempty(dt_est) || ~isfinite(dt_est) || dt_est <= 0
            dt_est = 0.05;
        end
        theta_dot_fwd = gradient(theta_fwd, dt_est);

        if ismember('Pos_m', vars)
            pos_m = double(tbl.Pos_m);
        else
            pos_m = cumtrapz(t_raw, v_meas);
        end

        data.format_label = 'ESP32 Serial Plotter CSV';
        data.data_source = 'ESP32 Hardware Telemetry';

    else
        % Format B2: Raw Arduino Serial Plotter Key:Value lines
        txt = fileread(csv_file);
        lines = regexp(txt, '\r\n|\n|\r', 'split');
        pitch_list = [];
        vel_list = [];
        pwml_list = [];
        pwmr_list = [];

        for i = 1:length(lines)
            ln = strtrim(lines{i});
            if isempty(ln)
                continue;
            end
            mp = regexp(ln, 'Pitch_Deg:\s*([-+]?\d*\.?\d+)', 'tokens', 'once');
            mv = regexp(ln, 'Vel_mps:\s*([-+]?\d*\.?\d+)', 'tokens', 'once');
            ml = regexp(ln, 'PWM_L:\s*([-+]?\d+)', 'tokens', 'once');
            mr = regexp(ln, 'PWM_R:\s*([-+]?\d+)', 'tokens', 'once');
            if ~isempty(mp) && ~isempty(mv) && ~isempty(ml) && ~isempty(mr)
                pitch_list(end + 1, 1) = str2double(mp{1}); %#ok<AGROW>
                vel_list(end + 1, 1) = str2double(mv{1}); %#ok<AGROW>
                pwml_list(end + 1, 1) = str2double(ml{1}); %#ok<AGROW>
                pwmr_list(end + 1, 1) = str2double(mr{1}); %#ok<AGROW>
            end
        end

        if length(pitch_list) < 20
            error('Unsupported or insufficient telemetry rows in: %s', csv_file);
        end

        n = length(pitch_list);
        dt_est = 0.05; % 20 Hz teleopTask period
        t_raw = (0:n-1)' * dt_est;
        pitch_deg_raw = pitch_list;
        theta_fwd = deg2rad(pitch_deg_raw);
        v_meas = vel_list;
        u_total_fwd = 0.5 * (pwml_list + pwmr_list) * (ssot.motor.v_battery / ssot.motor.max_pwm);
        theta_dot_fwd = gradient(theta_fwd, dt_est);
        pos_m = cumtrapz(t_raw, v_meas);

        data.format_label = 'ESP32 Serial Plotter Key:Value Log';
        data.data_source = 'ESP32 Hardware Telemetry';
    end

    data.t = t_raw(:);
    data.pitch_deg = pitch_deg_raw(:);
    data.pos_m = pos_m(:);
    data.v_meas = v_meas(:);
    data.theta_fwd = theta_fwd(:);
    data.theta_dot_fwd = theta_dot_fwd(:);
    data.u_total_fwd = u_total_fwd(:);
end

function [t, x_meas, u_win, pitch_deg_win, dt_mean, fs] = select_excited_window(data, ssot)
    valid = isfinite(data.t) & isfinite(data.pos_m) & isfinite(data.v_meas) & ...
            isfinite(data.theta_fwd) & isfinite(data.theta_dot_fwd) & isfinite(data.u_total_fwd) & ...
            (abs(data.pitch_deg) <= ssot.mechanics.fall_limit_deg);

    if sum(valid) < 25
        error('Too few valid samples within +/- %.1f deg tilt limit.', ssot.mechanics.fall_limit_deg);
    end

    % Find longest contiguous valid segment
    idx_valid = find(valid);
    breaks = [0; find(diff(idx_valid) > 1); length(idx_valid)];
    seg_lens = diff(breaks);
    [~, best_seg] = max(seg_lens);
    seg_indices = idx_valid((breaks(best_seg) + 1):breaks(best_seg + 1));

    max_win = 1500;
    if length(seg_indices) > max_win
        activity = abs(data.v_meas(seg_indices)) + 0.2 * abs(data.u_total_fwd(seg_indices));
        [~, peak_pos] = max(movmean(activity, min(50, length(activity))));
        half_w = floor(max_win / 2);
        s_idx = max(1, peak_pos - half_w);
        e_idx = min(length(seg_indices), s_idx + max_win - 1);
        s_idx = max(1, e_idx - max_win + 1);
        eval_idx = seg_indices(s_idx:e_idx);
    else
        eval_idx = seg_indices;
    end

    t_raw = data.t(eval_idx);
    t = t_raw - t_raw(1);
    dt_diffs = diff(t);
    dt_diffs = dt_diffs(dt_diffs > 1e-5);
    if isempty(dt_diffs)
        dt_mean = ssot.plant.dt;
    else
        dt_mean = median(dt_diffs);
    end
    fs = 1.0 / dt_mean;

    x_meas = [data.pos_m(eval_idx), data.v_meas(eval_idx), ...
              data.theta_fwd(eval_idx), data.theta_dot_fwd(eval_idx)];
    u_win = data.u_total_fwd(eval_idx);
    pitch_deg_win = data.pitch_deg(eval_idx);
end

function [A_c, B_c, A_d, B_d] = build_robot_plant(p, ssot, back_emf_ff_ratio, dt)
    L_com = p(1);
    I_body = p(2);
    kt_scale = p(3);
    b_visc = p(4);

    pl = ssot.plant;
    i_wheel = 0.5 * pl.m_wheel * (pl.wheel_radius ^ 2);
    m11 = pl.m_body + 2.0 * pl.m_wheel + 2.0 * i_wheel / (pl.wheel_radius ^ 2);
    m12 = pl.m_body * L_com;
    m21 = m12;
    m22 = I_body + pl.m_body * (L_com ^ 2);
    m_mat = [m11, m12; m21, m22];
    m_inv = inv(m_mat);

    kt_wheel = kt_scale * pl.kt_wheel;
    alpha_u = 2.0 * (kt_wheel / pl.r_total);
    rem_ke = (1.0 - back_emf_ff_ratio) * pl.ke_wheel;
    beta_w = 2.0 * ((kt_wheel * rem_ke / pl.r_total) + b_visc);

    f_tau = [1.0 / pl.wheel_radius; -1.0];
    f_grav = [0.0; pl.m_body * pl.gravity * L_com];

    acc_u = m_inv * (alpha_u * f_tau);
    acc_v = m_inv * (-beta_w / pl.wheel_radius * f_tau);
    acc_theta = m_inv * f_grav;
    acc_theta_dot = m_inv * (beta_w * f_tau);

    A_c = [
        0.0, 1.0, 0.0, 0.0;
        0.0, acc_v(1), acc_theta(1), acc_theta_dot(1);
        0.0, 0.0, 0.0, 1.0;
        0.0, acc_v(2), acc_theta(2), acc_theta_dot(2)
    ];
    B_c = [0.0; acc_u(1); 0.0; acc_u(2)];

    n = 4;
    m = 1;
    aug = zeros(n + m, n + m);
    aug(1:n, 1:n) = A_c * dt;
    aug(1:n, n+1:n+m) = B_c * dt;
    exp_aug = expm(aug);
    A_d = exp_aug(1:n, 1:n);
    B_d = exp_aug(1:n, n+1:n+m);
end

function x_hat = simulate_rolling_horizon(p, t, x_meas, u_total_fwd, dt, horizon_steps, ssot)
    % Physical identification uses back_emf_ff_ratio = 0.0 because logged
    % u_total_fwd is the actual total motor terminal voltage.
    [~, ~, A_d, B_d] = build_robot_plant(p, ssot, 0.0, dt);

    tau_lag_s = max(0.0, p(5));
    if tau_lag_s > 1e-6 && length(t) > 1
        t_delayed = max(t(1), t - tau_lag_s);
        u_del = interp1(t, u_total_fwd, t_delayed, 'linear', u_total_fwd(1));
    else
        u_del = u_total_fwd;
    end

    N = size(x_meas, 1);
    x_hat = x_meas;

    idx = 1;
    while idx < N
        x_curr = x_meas(idx, :)';
        x_hat(idx, :) = x_curr';
        end_idx = min(N, idx + horizon_steps - 1);
        for k = idx:(end_idx - 1)
            if abs(x_meas(k, 4)) > deg2rad(180.0)
                % Break rollout on unmodeled impact/collision impulse and re-anchor
                end_idx = k + 1;
                x_hat(k + 1, :) = x_meas(k + 1, :);
                break;
            end
            x_curr = A_d * x_curr + B_d * u_del(k);
            x_hat(k + 1, :) = x_curr';
        end
        idx = end_idx;
    end
end

function cost = compute_graybox_cost(p, lb, ub, t, x_meas, u_total_fwd, dt, horizon_steps, ssot)
    % Soft quadratic boundary penalty so fminsearch stays strictly physical
    penalty = 0.0;
    for i = 1:length(p)
        span = max(ub(i) - lb(i), 1e-6);
        if p(i) < lb(i)
            penalty = penalty + 1e4 * ((lb(i) - p(i)) / span) ^ 2;
        elseif p(i) > ub(i)
            penalty = penalty + 1e4 * ((p(i) - ub(i)) / span) ^ 2;
        end
    end

    p_clamped = max(lb, min(ub, p));
    x_hat = simulate_rolling_horizon(p_clamped, t, x_meas, u_total_fwd, dt, horizon_steps, ssot);

    err_pitch_deg = rad2deg(x_meas(:, 3) - x_hat(:, 3));
    err_vel_mps = x_meas(:, 2) - x_hat(:, 2);

    rmse_pitch = sqrt(mean(err_pitch_deg .^ 2));
    rmse_vel_scaled = 15.0 * sqrt(mean(err_vel_mps .^ 2));
    cost = rmse_pitch + rmse_vel_scaled + penalty;
end

function [rmse_val, r_squared, fit_pct] = compute_fit_metrics(y_true, y_pred)
    err = y_true - y_pred;
    rmse_val = sqrt(mean(err .^ 2));
    centered = y_true - mean(y_true);
    ss_tot = sum(centered .^ 2);
    ss_res = sum(err .^ 2);
    denom_norm = norm(centered);
    if ss_tot < 1e-9 || denom_norm < 1e-6
        r_squared = 1.0 - min(1.0, ss_res);
        fit_pct = max(0.0, (1.0 - rmse_val) * 100.0);
    else
        r_squared = 1.0 - (ss_res / ss_tot);
        fit_pct = (1.0 - norm(err) / denom_norm) * 100.0;
    end
end

function out = ternary(cond, a, b)
    if cond
        out = a;
    else
        out = b;
    end
end

function [whiteness_pct, xcorr_pct] = compute_residual_stats(e_vec, u_vec, max_lag)
    e0 = e_vec(:) - mean(e_vec);
    u0 = u_vec(:) - mean(u_vec);
    n = length(e0);
    ci_99 = 2.576 / sqrt(max(n, 1));
    e_norm = sum(e0 .^ 2);
    u_norm = sqrt(sum(e0 .^ 2) * sum(u0 .^ 2));

    ac_pass = 0;
    xc_pass = 0;
    lags = 1:min(max_lag, max(1, floor(n / 4)));
    for L = lags
        ac = sum(e0(1:(n - L)) .* e0((1 + L):n)) / max(e_norm, 1e-12);
        xc = sum(e0((1 + L):n) .* u0(1:(n - L))) / max(u_norm, 1e-12);
        if abs(ac) <= ci_99, ac_pass = ac_pass + 1; end
        if abs(xc) <= ci_99, xc_pass = xc_pass + 1; end
    end
    whiteness_pct = 100.0 * ac_pass / max(length(lags), 1);
    xcorr_pct = 100.0 * xc_pass / max(length(lags), 1);
end
