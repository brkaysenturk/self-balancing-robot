function metrics = mpc_vs_controllers_benchmark()
% MPC_VS_CONTROLLERS_BENCHMARK Module D:
%   Benchmarks Constrained Linear MPC (Model Predictive Control Toolbox:
%   Hp = 25, Hc = 5, |u| <= v_battery, |theta| <= fall_limit_deg, Ts = 0.01 s)
%   against SSOT Cascade PID (T#118), 5-State LQI (T#120), and LQI + DOB (T#63)
%   on the nonlinear hardware-fidelity plant (5 ms IMU lag, 3 ms actuator lag,
%   1.5 deg backlash, 0.20 Ohm 3S battery sag).
%
% Output:
%   - analysis/figures/matlab/matlab_fig7_mpc_benchmark.png

    ssot = load_ssot_params();
    p = ssot.plant;
    c = ssot.control;
    mc = ssot.motor;
    fc = ssot.fusion;
    mech = ssot.mechanics;
    dt = p.dt;

    fprintf('====================================================================\n');
    fprintf('  SELF-BALANCING ROBOT // CONSTRAINED MPC vs PID vs LQI BENCHMARK   \n');
    fprintf('====================================================================\n');

    % Build discrete linear prediction plant (x_pos, v, theta_fwd, theta_dot_fwd)
    % Output y = [x_pos; theta_fwd] (measured states for MPC state estimator)
    C_mpc = [1 0 0 0; 0 0 1 0];
    sys_c = ss(ssot.A_c, ssot.B_c, C_mpc, zeros(2, 1));
    sys_d = c2d(sys_c, dt, 'zoh');
    sys_d = setmpcsignals(sys_d, 'MV', 1, 'MO', [1 2]);

    mpcverbosity('off');
    mpcobj = mpc(sys_d, dt);
    mpcobj.PredictionHorizon = 25;
    mpcobj.ControlHorizon = 5;
    mpcobj.MV.Min = -mc.v_battery;
    mpcobj.MV.Max =  mc.v_battery;
    mpcobj.MV.RateMin = -2.5;
    mpcobj.MV.RateMax =  2.5;
    mpcobj.OV(1).Min = -0.35;
    mpcobj.OV(1).Max =  0.35;
    mpcobj.OV(2).Min = -deg2rad(mech.fall_limit_deg);
    mpcobj.OV(2).Max =  deg2rad(mech.fall_limit_deg);
    mpcobj.Weights.OV = [4.0, 22.0];
    mpcobj.Weights.MV = 0.05;
    mpcobj.Weights.MVRate = 0.35;

    % Benchmark across two scenarios:
    % S1: +10 deg initial tilt recovery (6 s)
    % S2: 1.5 N / 80 ms external push impulse at t = 1.5 s (6 s)
    ctrls = {'pid', 'lqi', 'lqi_dob', 'mpc'};
    labels = {'Cascade PID (T#118)', '5-State LQI (T#120)', 'LQI + DOB (T#63)', 'Constrained MPC'};

    res_rec = cell(1, 4);
    res_psh = cell(1, 4);
    for i = 1:4
        res_rec{i} = sim_benchmark_ctrl(ssot, mpcobj, ctrls{i}, 6.0, deg2rad(10.0), 0.0);
        res_psh{i} = sim_benchmark_ctrl(ssot, mpcobj, ctrls{i}, 6.0, 0.0, 1.5);
        fprintf('  * %-20s | +10d RMS=%.3f deg | Push Peak=%.3f deg | Slew=%.2f V/s | Time=%.3f ms/step\n', ...
            labels{i}, res_rec{i}.pitch_rms_deg, res_psh{i}.peak_pitch_deg, ...
            res_psh{i}.slew_rms_vs, res_psh{i}.solve_ms);
    end

    % --------------------------------------------------------------------------
    % FIGURE 7: 4-PANEL MPC BENCHMARK
    % --------------------------------------------------------------------------
    cols = {[0.08 0.38 0.78], [0.82 0.22 0.22], [0.12 0.60 0.35], [0.48 0.20 0.65]};
    lss  = {'-', '--', '-.', '-'};

    fig7 = create_thesis_figure([80, 80, 1320, 620]);
    tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    % (a) +10 deg Recovery Pitch
    nexttile(1);
    hold on; grid on;
    for i = 1:4
        plot(res_rec{i}.t, res_rec{i}.pitch_deg, lss{i}, 'Color', cols{i}, 'LineWidth', 1.7, ...
            'DisplayName', sprintf('%s (RMS=%.2f deg)', labels{i}, res_rec{i}.pitch_rms_deg));
    end
    xlabel('Time (s)'); ylabel('Pitch Angle (deg)', 'FontWeight', 'bold');
    title('(a) +10 deg Recovery on Nonlinear Hardware-Fidelity Plant', 'FontWeight', 'bold');
    legend('Location', 'northeast', 'FontSize', 8);

    % (b) 1.5 N Push Pitch Angle
    nexttile(2);
    hold on; grid on;
    for i = 1:4
        plot(res_psh{i}.t, res_psh{i}.pitch_deg, lss{i}, 'Color', cols{i}, 'LineWidth', 1.7, ...
            'DisplayName', sprintf('%s (peak=%.2f deg)', labels{i}, res_psh{i}.peak_pitch_deg));
    end
    xlabel('Time (s)'); ylabel('Pitch Angle (deg)', 'FontWeight', 'bold');
    title('(b) 1.5 N / 80 ms Push Impulse Response (t = 1.5 s)', 'FontWeight', 'bold');
    legend('Location', 'northeast', 'FontSize', 8);

    % (c) Voltage Slew RMS vs Pitch RMS Trade-off
    nexttile(3);
    slew_vals = cellfun(@(r) r.slew_rms_vs, res_psh);
    rms_vals  = cellfun(@(r) r.pitch_rms_deg, res_rec);
    b = bar([rms_vals(:), slew_vals(:) / 10.0]);
    b(1).FaceColor = [0.15, 0.45, 0.80];
    b(2).FaceColor = [0.85, 0.38, 0.25];
    xticks(1:4); xticklabels({'PID', 'LQI', 'LQI+DOB', 'MPC'});
    grid on; ylabel('Metric Value', 'FontWeight', 'bold');
    title('(c) Tracking RMS (deg) vs Voltage Slew (x10 V/s)', 'FontWeight', 'bold');
    legend({'+10d Pitch RMS (deg)', 'Push Slew RMS (x10 V/s)'}, 'Location', 'northwest', 'FontSize', 8);

    % (d) Per-Step Compute Cost vs 10 ms ESP32 Budget
    nexttile(4);
    ms_vals = cellfun(@(r) r.solve_ms, res_psh);
    bh = bar(ms_vals, 0.55, 'HandleVisibility', 'off');
    bh.FaceColor = 'flat';
    for i = 1:4, bh.CData(i, :) = cols{i}; end
    hold on; grid on;
    yline(dt * 1000.0, 'r--', 'LineWidth', 1.4, 'DisplayName', '10.0 ms ESP32 Loop Budget (100 Hz)');
    xticks(1:4); xticklabels({'PID', 'LQI', 'LQI+DOB', 'MPC'});
    ylabel('Mean Compute Time (ms/step)', 'FontWeight', 'bold');
    title('(d) Host x86-64 Per-Step Controller Time vs 10 ms Budget', 'FontWeight', 'bold');
    for i = 1:4
        text(i, ms_vals(i) + 0.35, sprintf('%.3f ms', ms_vals(i)), 'HorizontalAlignment', 'center', 'FontSize', 8, 'FontWeight', 'bold');
    end
    legend('Location', 'northwest', 'FontSize', 8);

    sgtitle('Self-Balancing Robot — Constrained MPC vs. Cascade PID, LQI & LQI+DOB Benchmark', 'FontWeight', 'bold', 'FontSize', 13);
    out7 = fullfile(ssot.fig_dir, 'matlab_fig7_mpc_benchmark.png');
    save_thesis_figure(fig7, out7);

    metrics = struct();
    metrics.mpc_rec_pitch_rms_deg = res_rec{4}.pitch_rms_deg;
    metrics.pid_rec_pitch_rms_deg = res_rec{1}.pitch_rms_deg;
    metrics.lqi_rec_pitch_rms_deg = res_rec{2}.pitch_rms_deg;
    metrics.mpc_push_peak_deg = res_psh{4}.peak_pitch_deg;
    metrics.mpc_slew_vs = res_psh{4}.slew_rms_vs;
    metrics.pid_slew_vs = res_psh{1}.slew_rms_vs;
    metrics.lqi_slew_vs = res_psh{2}.slew_rms_vs;
    metrics.mpc_solve_ms = res_psh{4}.solve_ms;
    metrics.pid_solve_ms = res_psh{1}.solve_ms;
    metrics.lqi_solve_ms = res_psh{2}.solve_ms;
    clear fc;
end

function out = sim_benchmark_ctrl(ssot, mpcobj, mode, t_end, init_th, push_f)
    p = ssot.plant;
    c = ssot.control;
    mc = ssot.motor;
    fc = ssot.fusion;
    dt = p.dt;
    N = round(t_end / dt) + 1;
    t = (0:N-1)' * dt;

    i_wheel = 0.5 * p.m_wheel * (p.wheel_radius ^ 2);
    M_tot = p.m_body + 2.0 * p.m_wheel + 2.0 * i_wheel / (p.wheel_radius ^ 2);
    J_eff = p.i_body + p.m_body * (p.com_height ^ 2);
    rem_ke = (1.0 - p.back_emf_ff_ratio) * p.ke_wheel;
    beta_w = 2.0 * ((p.kt_wheel * rem_ke / p.r_total) + p.viscous_total);
    alpha_u = 2.0 * (p.kt_wheel / p.r_total);

    x = [0.0; 0.0; init_th; 0.0];
    pitch_deg = zeros(N, 1);
    u_arr = zeros(N, 1);
    th_prev = init_th;
    u_prev = 0.0;
    v_filt = 0.0;
    z_int = 0.0;
    dob_v = 0.0; dob_z = 0.0; dob_d = 0.0; dob_init = false;
    xmpc = mpcstate(mpcobj);
    ctrl_elapsed_s = 0.0;
    bl_play = 0.0; half_bl_rad = deg2rad(mc.gearbox_backlash_deg) * 0.5;
    c_lash = max(1e-6, (p.kt_wheel * p.ke_wheel) / p.r_total);

    for k = 1:N
        tk = t(k);
        pitch_deg(k) = rad2deg(-x(3));
        alpha_imu = fc.imu_delay_s / dt;
        th_meas = (1.0 - alpha_imu) * x(3) + alpha_imu * th_prev;
        th_prev = x(3);
        v_filt = v_filt + c.odometry_vel_alpha * (x(2) - v_filt);
        t_ctrl = tic;

        if strcmp(mode, 'pid')
            dyn_p = max(-c.max_pitch_target, min(c.max_pitch_target, c.kp_pos * x(1) + c.kv_vel * v_filt));
            u_cmd = (c.kp_volt * (th_meas + dyn_p) + c.kd_volt * x(4));
        elseif strcmp(mode, 'lqi') || strcmp(mode, 'lqi_dob')
            if strcmp(mode, 'lqi_dob')
                if ~dob_init
                    dob_v = x(2);
                    pm = c.dob_c_v * dob_v + c.dob_c_w * x(4);
                    dob_z = -c.dob_omega * pm;
                    dob_init = true;
                else
                    dob_v = (1.0 - fc.rate_ema_alpha) * dob_v + fc.rate_ema_alpha * x(2);
                    pm = c.dob_c_v * dob_v + c.dob_c_w * x(4);
                end
                du = dob_z + c.dob_omega * pm;
                dr = max(-c.dob_max_angle_rad, min(c.dob_max_angle_rad, du));
                if dr ~= du, dob_z = dr - c.dob_omega * pm; end
                dob_z = dob_z - c.dob_omega * (dr + th_meas) * dt;
                qa = min(1.0, c.dob_q_omega * dt);
                ms = c.dob_max_slew_rad_s * dt;
                dob_d = max(-c.dob_max_angle_rad, min(c.dob_max_angle_rad, dob_d + max(-ms, min(ms, qa * (dr - dob_d)))));
            end
            u_out = max(-c.lqi_k_theta * c.max_pitch_target, min(c.lqi_k_theta * c.max_pitch_target, c.lqi_k_x * x(1) + c.lqi_k_v * v_filt));
            z_int_max = (c.lqi_k_theta * c.max_pitch_trim) / max(c.lqi_k_i, 1e-6);
            z_int = max(-z_int_max, min(z_int_max, z_int + x(1) * dt));
            u_cmd = (c.lqi_k_theta * (th_meas + dob_d) + u_out + c.lqi_k_i * z_int + c.lqi_k_theta_dot * x(4));
        else
            y_meas = [x(1); th_meas];
            u_cmd = mpcmove(mpcobj, xmpc, y_meas, [0.0; 0.0]);
        end

        u_cmd = max(-mc.v_battery, min(mc.v_battery, u_cmd));
        ctrl_elapsed_s = ctrl_elapsed_s + toc(t_ctrl);
        u_arr(k) = u_cmd;

        f_ext = 0.0;
        if push_f ~= 0.0 && tk >= 1.5 && tk < 1.58
            f_ext = push_f;
        end

        h = dt / 4.0;
        for s_step = 1:4
            u_eff = u_prev + (1.0 - exp(-h * s_step / max(mc.actuator_tau_s, 1e-4))) * (u_cmd - u_prev);
            i_tot = abs(2.0 * u_eff / p.r_total);
            v_scale = max(0.75, 1.0 - (i_tot * mc.battery_internal_r) / mc.v_battery);
            tau_raw = alpha_u * (u_eff * v_scale) - beta_w * (x(2) / p.wheel_radius - x(4));
            [tau_m, bl_play] = apply_wheel_backlash(tau_raw, bl_play, half_bl_rad, h, c_lash);
            cth = cos(x(3)); sth = sin(x(3));
            detM = M_tot * J_eff - (p.m_body * p.com_height * cth)^2;
            r1 = tau_m / p.wheel_radius + p.m_body * p.com_height * sth * x(4)^2 + f_ext;
            r2 = -tau_m + p.m_body * p.gravity * p.com_height * sth + f_ext * p.com_height * cth;
            xd = [x(2); (J_eff*r1 - p.m_body*p.com_height*cth*r2)/detM; x(4); (-p.m_body*p.com_height*cth*r1 + M_tot*r2)/detM];
            x = x + h * xd;
        end
        u_prev = u_cmd;
    end
    elapsed_ms = ctrl_elapsed_s * 1000.0;

    out.t = t;
    out.pitch_deg = pitch_deg;
    out.u = u_arr;
    out.pitch_rms_deg = sqrt(mean(pitch_deg.^2));
    out.peak_pitch_deg = max(abs(pitch_deg));
    out.slew_rms_vs = sqrt(mean((diff(u_arr) / dt).^2));
    out.solve_ms = elapsed_ms / N;
end

function [tau_out, play] = apply_wheel_backlash(tau_in, play, beta, h, c_lash)
    if beta <= 1e-9 || abs(tau_in) <= 1e-9
        tau_out = tau_in;
        if beta <= 1e-9, play = 0.0; end
        return;
    end
    step_gap = (abs(tau_in) / max(c_lash, 1e-6)) * h;
    if tau_in > 0.0
        if play >= beta - 1e-12
            tau_out = tau_in; play = beta;
        elseif step_gap <= (beta - play)
            tau_out = 0.0; play = play + step_gap;
        else
            frac = (step_gap - (beta - play)) / max(step_gap, 1e-9);
            tau_out = tau_in * frac; play = beta;
        end
    else
        if play <= -beta + 1e-12
            tau_out = tau_in; play = -beta;
        elseif step_gap <= (play + beta)
            tau_out = 0.0; play = play - step_gap;
        else
            frac = (step_gap - (play + beta)) / max(step_gap, 1e-9);
            tau_out = tau_in * frac; play = -beta;
        end
    end
end
