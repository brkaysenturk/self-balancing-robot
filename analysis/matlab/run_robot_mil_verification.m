function metrics = run_robot_mil_verification()
% RUN_ROBOT_MIL_VERIFICATION Module C-MIL:
%   Executes `robot_mil_stateflow.slx` to verify:
%   Part 1: 4 Automated Stateflow MIL Safety & Mission Assertions:
%     Test 1: Nominal Module A -> B -> C -> D Full Mission (BALANCE -> DRIVE -> IR_SCAN -> ALIGN -> APPROACH -> CREEP -> DOCKED_CHARGING)
%     Test 2: Tip-over E-Stop Latch (|pitch| > 36.0 deg -> ESTOP_FALL, motor_en = 0)
%     Test 3: Single Transient I2C Glitch Immunity vs. 3-Consecutive Fault Latch (I2C_FAULT)
%     Test 4: TCRT5000 Charge Indicator LED ON on Dock, OFF < 2.0 s on Undock (Module D)
%   Part 2: 100 Hz Simulink Closed-Loop +10 deg Recovery (Cascade PID vs 5-State LQI)
%
% Output:
%   - analysis/figures/matlab/matlab_fig6_simulink_mil_stateflow.png

    ssot = load_ssot_params();
    dt = ssot.plant.dt;
    model_name = 'robot_mil_stateflow';
    slx_file = fullfile(ssot.script_dir, [model_name '.slx']);
    if ~exist(slx_file, 'file')
        build_robot_mil_stateflow();
    end
    load_system(model_name);

    fprintf('====================================================================\n');
    fprintf('  SELF-BALANCING ROBOT // SIMULINK + STATEFLOW MIL VERIFICATION     \n');
    fprintf('====================================================================\n');

    t_sf = (0:dt:8.0)';

    % Test 1: Nominal Module A -> B -> C -> D Full Mission
    s1 = make_sf_inputs(t_sf);
    s1.drive_cmd.Data(t_sf >= 0.80 & t_sf < 2.50) = 0.20;
    s1.homing_cmd.Data(t_sf >= 2.60) = 1.0;
    s1.ir_seen.Data(t_sf >= 3.20) = 1.0;
    s1.ir_aligned.Data(t_sf >= 3.80) = 1.0;
    s1.dist_m.Data(t_sf >= 4.50) = 0.25; % enters <= 0.30 m slowdown zone -> IR_CREEP
    s1.tcrt_dock.Data(t_sf >= 5.50) = 1.0; % docked -> DOCKED_CHARGING
    out1 = run_sf_case(model_name, s1, 7.0);
    m1 = squeeze(out1.sf_mode_id.Data);
    led1 = squeeze(out1.sf_charge_led.Data);
    t1 = out1.sf_mode_id.Time;
    pass1 = any(m1 == 1) && any(m1 == 2) && any(m1 == 3) && any(m1 == 4) && ...
            any(m1 == 5) && any(m1 == 6) && any(m1 == 7) && (led1(end) == 1);
    assert(pass1, 'MIL Test 1 (Nominal Module A-D Mission) FAILED!');

    % Test 2: Tip-Over E-Stop Latch (|pitch| > 36.0 deg)
    s2 = make_sf_inputs(t_sf);
    s2.drive_cmd.Data(t_sf >= 0.50) = 0.20;
    s2.pitch_deg.Data(t_sf >= 1.50) = ssot.mechanics.fall_limit_deg + 1.5;
    s2.pitch_deg.Data(t_sf >= 2.20) = 0.0; % Even if upright later, ESTOP must remain latched!
    out2 = run_sf_case(model_name, s2, 3.5);
    m2 = squeeze(out2.sf_mode_id.Data);
    mot2 = squeeze(out2.sf_motor_en.Data);
    est2 = squeeze(out2.sf_estop_latched.Data);
    t2 = out2.sf_mode_id.Time;
    pass2 = any(m2 == 8) && (m2(end) == 8) && (mot2(end) == 0) && (est2(end) == 1);
    assert(pass2, 'MIL Test 2 (36 deg Fall E-Stop Latch) FAILED!');

    % Test 3: Single Transient I2C Glitch Immunity vs 3-Consecutive Fault Latch
    s3 = make_sf_inputs(t_sf);
    s3.i2c_pulse.Data(50) = 1.0;        % Single 10 ms glitch at t=0.49 s -> MUST ignore
    s3.i2c_pulse.Data(150:152) = 1.0;   % 3 consecutive pulses at t=1.49..1.51 s -> MUST latch I2C_FAULT
    out3 = run_sf_case(model_name, s3, 3.0);
    m3 = squeeze(out3.sf_mode_id.Data);
    mot3 = squeeze(out3.sf_motor_en.Data);
    t3 = out3.sf_mode_id.Time;
    pass3 = all(m3(1:145) < 8) && (m3(end) == 9) && (mot3(end) == 0);
    assert(pass3, 'MIL Test 3 (I2C Glitch Immunity & 3-Pulse Latch) FAILED!');

    % Test 4: Module D Charge Indicator LED Turns OFF within < 2.0 s on Undock
    s4 = s1;
    s4.homing_cmd.Data(t_sf >= 6.20) = 0.0;
    s4.tcrt_dock.Data(t_sf >= 6.20) = 0.0;
    out4 = run_sf_case(model_name, s4, 7.5);
    led4 = squeeze(out4.sf_charge_led.Data);
    t4 = out4.sf_charge_led.Time;
    idx_drop = find(t4 >= 6.20 & led4 < 0.5, 1, 'first');
    off_delay_s = t4(idx_drop) - 6.20;
    pass4 = ~isempty(idx_drop) && (off_delay_s <= 2.0) && (led4(end) == 0);
    assert(pass4, 'MIL Test 4 (Module D Charge LED < 2s Off) FAILED!');

    fprintf('  [PASS] MIL Test 1: Nominal Module A->B->C->D Sequence (7 states + LED ON)\n');
    fprintf('  [PASS] MIL Test 2: Tip-Over E-Stop Latch (> %.1f deg -> mode=%d, motor_en=%d)\n', ...
        ssot.mechanics.fall_limit_deg, m2(end), mot2(end));
    fprintf('  [PASS] MIL Test 3: Single I2C Glitch Ignored, 3-Consecutive Latched (mode=%d)\n', m3(end));
    fprintf('  [PASS] MIL Test 4: Module D Charge LED Cleared in %.3f s (< 2.0 s spec)\n', off_delay_s);

    % Part 2: 100 Hz Closed-Loop +10 deg Simulink Verification (PID vs LQI)
    si_p = Simulink.SimulationInput(model_name);
    si_p = si_p.setModelParameter('StopTime', '4.0');
    si_p = si_p.setVariable('ctrl_mode_val', 1.0, 'Workspace', model_name);
    so_p = sim(si_p);

    si_l = Simulink.SimulationInput(model_name);
    si_l = si_l.setModelParameter('StopTime', '4.0');
    si_l = si_l.setVariable('ctrl_mode_val', 2.0, 'Workspace', model_name);
    so_l = sim(si_l);

    tp = so_p.sim_state.Time;
    xp = squeeze(so_p.sim_state.Data);
    tl = so_l.sim_state.Time;
    xl = squeeze(so_l.sim_state.Data);
    if size(xp, 1) == 4 && size(xp, 2) ~= 4, xp = xp'; end
    if size(xl, 1) == 4 && size(xl, 2) ~= 4, xl = xl'; end
    pitch_p_deg = rad2deg(-xp(:, 3));
    pitch_l_deg = rad2deg(-xl(:, 3));
    rms_p_deg = sqrt(mean(pitch_p_deg.^2));
    rms_l_deg = sqrt(mean(pitch_l_deg.^2));

    close_system(model_name, 0);

    fprintf('  * Simulink +10 deg Plant Recovery: PID Pitch RMS = %.3f deg, LQI Pitch RMS = %.3f deg\n', ...
        rms_p_deg, rms_l_deg);

    % --------------------------------------------------------------------------
    % FIGURE 6: 4-PANEL SIMULINK + STATEFLOW MIL VERIFICATION
    % --------------------------------------------------------------------------
    fig6 = create_thesis_figure([80, 80, 1320, 620]);
    tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    % (a) Test 1 & Test 4: Mission FSM State Timeline + Charge LED
    nexttile(1);
    stairs(t4, squeeze(out4.sf_mode_id.Data), 'b-', 'LineWidth', 1.8, 'DisplayName', 'FSM Mode ID (1..7)');
    hold on; grid on;
    stairs(t4, 8.2 * led4, 'g--', 'LineWidth', 1.6, 'DisplayName', sprintf('Charge LED (off in %.2fs)', off_delay_s));
    ylim([-0.5, 9.5]); yticks(1:7);
    yticklabels({'BAL','DRV','SCAN','ALN','APP','CRP','DOCK'});
    xlabel('Time (s)'); ylabel('State / LED', 'FontWeight', 'bold');
    title('(a) MIL Test 1 & 4: Module A->B->C->D Mission & Charge LED', 'FontWeight', 'bold');
    legend('Location', 'northwest', 'FontSize', 8);

    % (b) Test 2: Tip-Over E-Stop Latch
    nexttile(2);
    stairs(t2, m2, 'r-', 'LineWidth', 1.8, 'DisplayName', 'FSM Mode (8=ESTOP_FALL)');
    hold on; grid on;
    stairs(t2, 5.0 * mot2, 'b--', 'LineWidth', 1.6, 'DisplayName', 'Motor Enable (x5)');
    xline(1.50, 'k:', 'LineWidth', 1.2, 'DisplayName', '|pitch| > 36 deg');
    ylim([-0.5, 9.5]); xlabel('Time (s)'); ylabel('Mode / Enable', 'FontWeight', 'bold');
    title('(b) MIL Test 2: 36 deg Fall Protection E-Stop Latch', 'FontWeight', 'bold');
    legend('Location', 'east', 'FontSize', 8);

    % (c) Test 3: Single I2C Glitch Immunity vs 3-Consecutive Latch
    nexttile(3);
    stairs(t3, m3, 'm-', 'LineWidth', 1.8, 'DisplayName', 'FSM Mode (9=I2C_FAULT)');
    hold on; grid on;
    stairs(t3, 5.0 * mot3, 'b--', 'LineWidth', 1.6, 'DisplayName', 'Motor Enable (x5)');
    xline(0.49, 'g:', 'LineWidth', 1.4, 'DisplayName', '1-Step Glitch (Ignored)');
    xline(1.49, 'r:', 'LineWidth', 1.4, 'DisplayName', '3-Step Fault (Latched)');
    ylim([-0.5, 10.0]); xlabel('Time (s)'); ylabel('Mode / Enable', 'FontWeight', 'bold');
    title('(c) MIL Test 3: Transient I2C Glitch Filter vs Fault Latch', 'FontWeight', 'bold');
    legend('Location', 'east', 'FontSize', 8);

    % (d) Part 2: Simulink Closed-Loop 100 Hz +10 deg Pitch Recovery
    nexttile(4);
    plot(tp, pitch_p_deg, 'b-', 'LineWidth', 1.8, 'DisplayName', sprintf('Cascade PID (RMS=%.2f deg)', rms_p_deg));
    hold on; grid on;
    plot(tl, pitch_l_deg, 'r--', 'LineWidth', 1.8, 'DisplayName', sprintf('5-State LQI (RMS=%.2f deg)', rms_l_deg));
    xlabel('Time (s)'); ylabel('Body Pitch Angle (deg)', 'FontWeight', 'bold');
    title('(d) Simulink Closed-Loop +10 deg Recovery (8 ms Lag)', 'FontWeight', 'bold');
    legend('Location', 'northeast', 'FontSize', 8);

    sgtitle('Self-Balancing Robot — Simulink & Stateflow MIL Safety & Control Verification (4/4 PASS)', 'FontWeight', 'bold', 'FontSize', 13);
    out6 = fullfile(ssot.fig_dir, 'matlab_fig6_simulink_mil_stateflow.png');
    save_thesis_figure(fig6, out6);

    metrics = struct();
    metrics.mil_tests_passed = 4;
    metrics.mil_tests_total = 4;
    metrics.charge_led_off_delay_s = off_delay_s;
    metrics.simulink_pid_pitch_rms_deg = rms_p_deg;
    metrics.simulink_lqi_pitch_rms_deg = rms_l_deg;
end

function s = make_sf_inputs(t_sf)
    z = zeros(size(t_sf));
    s.pitch_deg  = timeseries(z, t_sf);
    s.drive_cmd  = timeseries(z, t_sf);
    s.homing_cmd = timeseries(z, t_sf);
    s.ir_seen    = timeseries(z, t_sf);
    s.ir_aligned = timeseries(z, t_sf);
    s.dist_m     = timeseries(0.60 * ones(size(t_sf)), t_sf);
    s.tcrt_dock  = timeseries(z, t_sf);
    s.i2c_pulse  = timeseries(z, t_sf);
end

function out = run_sf_case(model_name, s, stop_time)
    si = Simulink.SimulationInput(model_name);
    si = si.setModelParameter('StopTime', num2str(stop_time));
    si = si.setVariable('ts_pitch_deg',  s.pitch_deg,  'Workspace', model_name);
    si = si.setVariable('ts_drive_cmd',  s.drive_cmd,  'Workspace', model_name);
    si = si.setVariable('ts_homing_cmd', s.homing_cmd, 'Workspace', model_name);
    si = si.setVariable('ts_ir_seen',    s.ir_seen,    'Workspace', model_name);
    si = si.setVariable('ts_ir_aligned', s.ir_aligned, 'Workspace', model_name);
    si = si.setVariable('ts_dist_m',     s.dist_m,     'Workspace', model_name);
    si = si.setVariable('ts_tcrt_dock',  s.tcrt_dock,  'Workspace', model_name);
    si = si.setVariable('ts_i2c_pulse',  s.i2c_pulse,  'Workspace', model_name);
    out = sim(si);
end
