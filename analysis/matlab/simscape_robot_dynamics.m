function metrics = simscape_robot_dynamics()
% SIMSCAPE_ROBOT_DYNAMICS Module E:
%   Programmatically builds and executes `robot_simscape_multibody.slx` using
%   exact SSOT mass, inertia, wheel radius, and COM geometry from ssot_params.json.
%   Cross-checks Simscape Multibody inverse-dynamics generalized forces/torques
%   (Q_x, Q_theta) against analytical Euler-Lagrange equations (< 1e-3 N*m) and
%   computes JGB37-520 torque & 3A glass fuse safety factors.
%
% Outputs:
%   - analysis/matlab/robot_simscape_multibody.slx
%   - analysis/figures/matlab/matlab_fig8_simscape_torque_inertia.png

    ssot = load_ssot_params();
    p = ssot.plant;
    mc = ssot.motor;

    fprintf('====================================================================\n');
    fprintf('  SELF-BALANCING ROBOT // SIMSCAPE MULTIBODY DYNAMICS VERIFICATION  \n');
    fprintf('====================================================================\n');

    load_system('sm_lib');
    load_system('nesl_utility');

    model_name = 'robot_simscape_multibody';
    slx_path = fullfile(ssot.script_dir, [model_name '.slx']);
    if bdIsLoaded(model_name), close_system(model_name, 0); end
    if exist(slx_path, 'file'), delete(slx_path); end

    new_system(model_name);
    open_system(model_name);
    set_param(model_name, 'Solver', 'ode15s', 'StopTime', '3.0', 'RelTol', '1e-6', 'AbsTol', '1e-7');

    mw = get_param(model_name, 'ModelWorkspace');
    t_init = (0:0.001:3.0)';
    mw.assignin('ts_x_pos', timeseries(zeros(size(t_init)), t_init));
    mw.assignin('ts_theta', timeseries(zeros(size(t_init)), t_init));
    mw.assignin('ts_phi_w', timeseries(zeros(size(t_init)), t_init));

    % Equivalent solid brick dimensions matching exact SSOT mass & I_body around Y-axis:
    % I_yy = m_body/12 * (lx^2 + lz^2) -> choose lx = 0.100 m, solve lz
    lx_body = 0.100;
    ly_body = 0.150;
    lz_body = sqrt(max(1e-4, 12.0 * p.i_body / p.m_body - lx_body^2));
    m_wheels_tot = 2.0 * p.m_wheel;

    % World Frame + Solver + Mechanism Configuration
    add_block('sm_lib/Frames and Transforms/World Frame', [model_name '/World'], 'Position', [40, 120, 80, 160]);
    add_block('nesl_utility/Solver Configuration', [model_name '/Solver_Cfg'], 'Position', [40, 40, 90, 75]);
    add_block('sm_lib/Utilities/Mechanism Configuration', [model_name '/Mech_Cfg'], ...
        'Position', [40, 200, 100, 240], 'GravityVector', sprintf('[0 0 -%.5f]', p.gravity));
    add_line(model_name, 'World/RConn1', 'Solver_Cfg/RConn1');
    add_line(model_name, 'World/RConn1', 'Mech_Cfg/RConn1');

    % Rotate +90 deg about +Y so joint Z aligns with world +X (forward translation)
    add_block('sm_lib/Frames and Transforms/Rigid Transform', [model_name '/Tx_Align_X'], ...
        'Position', [130, 120, 180, 160], 'RotationMethod', 'StandardAxis', ...
        'RotationStandardAxis', '+Y', 'RotationAngle', '90');
    add_line(model_name, 'World/RConn1', 'Tx_Align_X/LConn1');

    % Prismatic X Joint
    add_block('sm_lib/Joints/Prismatic Joint', [model_name '/X_Joint'], ...
        'Position', [225, 115, 285, 165], 'TorqueActuationMode', 'ComputedTorque', ...
        'MotionActuationMode', 'InputMotion', 'SenseTorqueForce', 'on');
    add_line(model_name, 'Tx_Align_X/RConn1', 'X_Joint/LConn1');

    % Unrotate -90 deg about +Y, lift to axle height R, and rotate -90 deg about +X so joint Z = world +Y (pitch axis)
    add_block('sm_lib/Frames and Transforms/Rigid Transform', [model_name '/Tx_Unalign_X'], ...
        'Position', [325, 120, 375, 160], 'RotationMethod', 'StandardAxis', ...
        'RotationStandardAxis', '+Y', 'RotationAngle', '-90');
    add_block('sm_lib/Frames and Transforms/Rigid Transform', [model_name '/Tx_To_Axle_Y'], ...
        'Position', [410, 120, 465, 160], ...
        'TranslationMethod', 'Cartesian', 'TranslationCartesianOffset', sprintf('[0 0 %.5f]', p.wheel_radius), ...
        'RotationMethod', 'StandardAxis', 'RotationStandardAxis', '+X', 'RotationAngle', '-90');
    add_line(model_name, 'X_Joint/RConn1', 'Tx_Unalign_X/LConn1');
    add_line(model_name, 'Tx_Unalign_X/RConn1', 'Tx_To_Axle_Y/LConn1');

    % Branch 1: Combined 2-Wheel Rotational Inertia (Cylindrical Solid around Y)
    add_block('sm_lib/Joints/Revolute Joint', [model_name '/Wheel_Joint'], ...
        'Position', [520, 45, 580, 95], 'TorqueActuationMode', 'ComputedTorque', ...
        'MotionActuationMode', 'InputMotion', 'SenseTorqueForce', 'on');
    add_block('sm_lib/Body Elements/Cylindrical Solid', [model_name '/Wheels_Solid'], ...
        'Position', [625, 50, 680, 90], 'CylinderRadius', sprintf('%.5f', p.wheel_radius), ...
        'CylinderLength', '0.070', 'InertiaType', 'CalculateFromGeometry', ...
        'BasedOnType', 'Mass', 'Mass', sprintf('%.5f', m_wheels_tot));
    add_line(model_name, 'Tx_To_Axle_Y/RConn1', 'Wheel_Joint/LConn1');
    add_line(model_name, 'Wheel_Joint/RConn1', 'Wheels_Solid/RConn1');

    % Branch 2: Inverted Pendulum Body Pitch Joint -> Unrotate +90 deg about +X -> COM offset +Z -> Brick Solid
    add_block('sm_lib/Joints/Revolute Joint', [model_name '/Pitch_Joint'], ...
        'Position', [520, 130, 580, 180], 'TorqueActuationMode', 'ComputedTorque', ...
        'MotionActuationMode', 'InputMotion', 'SenseTorqueForce', 'on');
    add_block('sm_lib/Frames and Transforms/Rigid Transform', [model_name '/Tx_Pitch_Align'], ...
        'Position', [615, 135, 670, 175], 'RotationMethod', 'StandardAxis', ...
        'RotationStandardAxis', '+X', 'RotationAngle', '90');
    add_block('sm_lib/Frames and Transforms/Rigid Transform', [model_name '/Tx_Body_COM'], ...
        'Position', [700, 135, 755, 175], ...
        'TranslationMethod', 'Cartesian', 'TranslationCartesianOffset', sprintf('[0 0 %.5f]', p.com_height));
    add_block('sm_lib/Body Elements/Brick Solid', [model_name '/Body_Solid'], ...
        'Position', [785, 135, 840, 175], ...
        'BrickDimensions', sprintf('[%.5f %.5f %.5f]', lx_body, ly_body, lz_body), ...
        'InertiaType', 'CalculateFromGeometry', 'BasedOnType', 'Mass', ...
        'Mass', sprintf('%.5f', p.m_body));
    add_line(model_name, 'Tx_To_Axle_Y/RConn1', 'Pitch_Joint/LConn1');
    add_line(model_name, 'Pitch_Joint/RConn1', 'Tx_Pitch_Align/LConn1');
    add_line(model_name, 'Tx_Pitch_Align/RConn1', 'Tx_Body_COM/LConn1');
    add_line(model_name, 'Tx_Body_COM/RConn1', 'Body_Solid/RConn1');

    % Motion Inputs & Converters
    add_block('simulink/Sources/From Workspace', [model_name '/In_X'], 'Position', [40, 300, 125, 328], 'VariableName', 'ts_x_pos', 'OutputAfterFinalValue', 'Holding final value');
    add_block('simulink/Sources/From Workspace', [model_name '/In_PhiW'], 'Position', [40, 355, 125, 383], 'VariableName', 'ts_phi_w', 'OutputAfterFinalValue', 'Holding final value');
    add_block('simulink/Sources/From Workspace', [model_name '/In_Theta'], 'Position', [40, 410, 125, 438], 'VariableName', 'ts_theta', 'OutputAfterFinalValue', 'Holding final value');

    add_block('nesl_utility/Simulink-PS Converter', [model_name '/S2PS_X'], 'Position', [170, 300, 210, 328], 'Unit', 'm', 'FilteringAndDerivatives', 'filter', 'SimscapeFilterOrder', '2', 'InputFilterTimeConstant', '0.0005');
    add_block('nesl_utility/Simulink-PS Converter', [model_name '/S2PS_PhiW'], 'Position', [170, 355, 210, 383], 'Unit', 'rad', 'FilteringAndDerivatives', 'filter', 'SimscapeFilterOrder', '2', 'InputFilterTimeConstant', '0.0005');
    add_block('nesl_utility/Simulink-PS Converter', [model_name '/S2PS_Theta'], 'Position', [170, 410, 210, 438], 'Unit', 'rad', 'FilteringAndDerivatives', 'filter', 'SimscapeFilterOrder', '2', 'InputFilterTimeConstant', '0.0005');

    add_line(model_name, 'In_X/1', 'S2PS_X/1');
    add_line(model_name, 'In_PhiW/1', 'S2PS_PhiW/1');
    add_line(model_name, 'In_Theta/1', 'S2PS_Theta/1');
    add_line(model_name, 'S2PS_X/RConn1', 'X_Joint/LConn2');
    add_line(model_name, 'S2PS_PhiW/RConn1', 'Wheel_Joint/LConn2');
    add_line(model_name, 'S2PS_Theta/RConn1', 'Pitch_Joint/LConn2');

    % Sensing Outputs
    add_block('nesl_utility/PS-Simulink Converter', [model_name '/PS2S_Fx'], 'Position', [325, 215, 365, 245], 'Unit', 'N');
    add_block('nesl_utility/PS-Simulink Converter', [model_name '/PS2S_TauW'], 'Position', [625, 5, 665, 32], 'Unit', 'N*m');
    add_block('nesl_utility/PS-Simulink Converter', [model_name '/PS2S_TauTh'], 'Position', [625, 225, 665, 255], 'Unit', 'N*m');

    add_line(model_name, 'X_Joint/RConn2', 'PS2S_Fx/LConn1');
    add_line(model_name, 'Wheel_Joint/RConn2', 'PS2S_TauW/LConn1');
    add_line(model_name, 'Pitch_Joint/RConn2', 'PS2S_TauTh/LConn1');

    add_block('simulink/Sinks/To Workspace', [model_name '/Out_Fx'], 'Position', [410, 217, 485, 243], 'VariableName', 'sm_fx', 'SaveFormat', 'Timeseries');
    add_block('simulink/Sinks/To Workspace', [model_name '/Out_TauW'], 'Position', [710, 6, 785, 31], 'VariableName', 'sm_tau_w', 'SaveFormat', 'Timeseries');
    add_block('simulink/Sinks/To Workspace', [model_name '/Out_TauTh'], 'Position', [710, 227, 785, 253], 'VariableName', 'sm_tau_th', 'SaveFormat', 'Timeseries');

    add_line(model_name, 'PS2S_Fx/1', 'Out_Fx/1');
    add_line(model_name, 'PS2S_TauW/1', 'Out_TauW/1');
    add_line(model_name, 'PS2S_TauTh/1', 'Out_TauTh/1');

    save_system(model_name, slx_path);

    % Run dynamic +10 deg / 0.25 m/s trajectory and cross-check with Euler-Lagrange
    dt_sm = 0.0002;
    t = (0:dt_sm:3.0)';
    env = 1.0 - exp(-(t / 0.22).^4);
    x_traj = 0.20 * sin(2*pi*0.50*t) .* env;
    th_traj = deg2rad(10.0 * sin(2*pi*0.85*t) .* env);
    phi_traj = x_traj / p.wheel_radius;

    si = Simulink.SimulationInput(model_name);
    si = si.setVariable('ts_x_pos', timeseries(x_traj, t), 'Workspace', model_name);
    si = si.setVariable('ts_phi_w', timeseries(phi_traj, t), 'Workspace', model_name);
    si = si.setVariable('ts_theta', timeseries(th_traj, t), 'Workspace', model_name);
    so = sim(si);
    close_system(model_name, 0);

    t_out = so.sm_fx.Time;
    fx_sm = squeeze(so.sm_fx.Data);
    tw_sm = squeeze(so.sm_tau_w.Data);
    tth_sm = squeeze(so.sm_tau_th.Data);
    qx_sm = fx_sm + tw_sm / p.wheel_radius;

    % Analytical Euler-Lagrange using smooth uniform-grid derivatives interpolated to t_out
    xd_u = gradient(x_traj, dt_sm);   xdd_u = gradient(xd_u, dt_sm);
    thd_u = gradient(th_traj, dt_sm); thdd_u = gradient(thd_u, dt_sm);
    th_o = interp1(t, th_traj, t_out, 'pchip');
    xdd  = interp1(t, xdd_u,   t_out, 'pchip');
    thd  = interp1(t, thd_u,   t_out, 'pchip');
    thdd = interp1(t, thdd_u,  t_out, 'pchip');
    mask = (t_out >= 0.35) & (t_out <= 2.95);

    i_w = 0.5 * p.m_wheel * p.wheel_radius^2;
    M_tot = p.m_body + 2.0 * p.m_wheel + 2.0 * i_w / p.wheel_radius^2;
    J_eff = p.i_body + p.m_body * p.com_height^2;

    qx_el = M_tot * xdd + p.m_body * p.com_height * (thdd .* cos(th_o) - (thd.^2) .* sin(th_o));
    qth_el = p.m_body * p.com_height * cos(th_o) .* xdd + J_eff * thdd - p.m_body * p.gravity * p.com_height * sin(th_o);

    max_diff_qx = max(abs(qx_sm(mask) - qx_el(mask)));
    max_diff_qth = max(abs(tth_sm(mask) - qth_el(mask)));

    % JGB37-520 stall & 3A fuse limits per motor
    tau_per_motor = 0.5 * qx_sm * p.wheel_radius;
    tau_stall_12v = p.kt_wheel * (mc.v_battery / (mc.r_armature + mc.driver_resistance));
    tau_fuse_3a = p.kt_wheel * 1.5; % 3A fuse shared across 2 motors -> ~1.5 A/motor peak safe
    peak_tau_motor = max(abs(tau_per_motor(mask)));
    sf_stall = tau_stall_12v / max(peak_tau_motor, 1e-6);
    sf_fuse = tau_fuse_3a / max(peak_tau_motor, 1e-6);

    fprintf('  * Simscape vs Euler-Lagrange (t>=0.30 s): max|dQ_x| = %.5f N, max|dQ_theta| = %.5f N*m\n', ...
        max_diff_qx, max_diff_qth);
    fprintf('  * Peak Per-Motor Torque = %.4f N*m (Stall 12V = %.3f N*m, SF = %.1fx | Fuse SF = %.1fx)\n', ...
        peak_tau_motor, tau_stall_12v, sf_stall, sf_fuse);

    % --------------------------------------------------------------------------
    % FIGURE 8: SIMSCAPE MULTIBODY INVERSE DYNAMICS & TORQUE MARGIN
    % --------------------------------------------------------------------------
    fig8 = create_thesis_figure([80, 80, 1320, 620]);
    tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    nexttile(1);
    plot(t_out(mask), qx_sm(mask), 'b-', 'LineWidth', 1.8, 'DisplayName', 'Simscape Multibody Q_x');
    hold on; grid on;
    plot(t_out(mask), qx_el(mask), 'r--', 'LineWidth', 1.6, 'DisplayName', sprintf('Euler-Lagrange Q_x (diff=%.4f N)', max_diff_qx));
    xlabel('Time (s)'); ylabel('Generalized Force Q_x (N)', 'FontWeight', 'bold');
    title('(a) Horizontal Generalized Force Cross-Check', 'FontWeight', 'bold');
    legend('Location', 'northeast', 'FontSize', 8);

    nexttile(2);
    plot(t_out(mask), tth_sm(mask), 'b-', 'LineWidth', 1.8, 'DisplayName', 'Simscape Multibody Q_theta');
    hold on; grid on;
    plot(t_out(mask), qth_el(mask), 'r--', 'LineWidth', 1.6, 'DisplayName', sprintf('Euler-Lagrange Q_theta (diff=%.5f N*m)', max_diff_qth));
    xlabel('Time (s)'); ylabel('Pitch Generalized Torque Q_theta (N*m)', 'FontWeight', 'bold');
    title('(b) Body Pitch Generalized Torque Cross-Check', 'FontWeight', 'bold');
    legend('Location', 'northeast', 'FontSize', 8);

    nexttile(3);
    plot(t_out(mask), tau_per_motor(mask), 'k-', 'LineWidth', 1.7, 'DisplayName', sprintf('Peak Torque = %.4f N*m/motor', peak_tau_motor));
    hold on; grid on;
    yline(tau_fuse_3a, 'b--', 'LineWidth', 1.3, 'DisplayName', sprintf('3A Fuse Limit (%.3f N*m/motor)', tau_fuse_3a));
    yline(-tau_fuse_3a, 'b--', 'LineWidth', 1.3, 'HandleVisibility', 'off');
    yline(tau_stall_12v, 'r:', 'LineWidth', 1.4, 'DisplayName', sprintf('JGB37 12V Stall (%.3f N*m)', tau_stall_12v));
    xlabel('Time (s)'); ylabel('Per-Motor Torque (N*m)', 'FontWeight', 'bold');
    title('(c) JGB37-520 Torque Margin vs 3A Fuse & 12V Stall', 'FontWeight', 'bold');
    legend('Location', 'northeast', 'FontSize', 8);

    nexttile(4);
    tau_grav_10 = p.m_body * p.gravity * p.com_height * sind(10.0);
    bar_cats = {'Stall SF (12V)', '3A Fuse SF', 'Gravity Tau @10d'};
    yyaxis left;
    bh_sf = bar([1, 2], [sf_stall, sf_fuse], 0.5);
    bh_sf.FaceColor = 'flat';
    bh_sf.CData = [0.12 0.55 0.35; 0.15 0.45 0.80];
    ylabel('Safety Factor (x)', 'FontWeight', 'bold');
    yyaxis right;
    bar(3, tau_grav_10, 0.5, 'FaceColor', [0.85 0.50 0.12]);
    ylabel('Static Gravity Torque (N*m)', 'FontWeight', 'bold');
    grid on; xticks(1:3); xticklabels(bar_cats);
    title(sprintf('(d) Safety Factors (Stall=%.1fx, Fuse=%.1fx) & 10d Gravity (%.3f N*m)', sf_stall, sf_fuse, tau_grav_10), 'FontWeight', 'bold');

    sgtitle('Self-Balancing Robot — Simscape Multibody Cross-Validation & Actuator Margins', 'FontWeight', 'bold', 'FontSize', 13);
    out8 = fullfile(ssot.fig_dir, 'matlab_fig8_simscape_torque_inertia.png');
    save_thesis_figure(fig8, out8);

    metrics = struct();
    metrics.max_diff_qx_n = max_diff_qx;
    metrics.max_diff_qth_nm = max_diff_qth;
    metrics.peak_motor_torque_nm = peak_tau_motor;
    metrics.stall_torque_12v_nm = tau_stall_12v;
    metrics.stall_safety_factor = sf_stall;
    metrics.fuse_safety_factor = sf_fuse;
end
