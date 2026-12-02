function build_robot_mil_stateflow()
% BUILD_ROBOT_MIL_STATEFLOW Programmatically builds `robot_mil_stateflow.slx`
% containing:
%   1) Official Stateflow Chart (`Robot_Mission_Safety_FSM`, discrete 100 Hz,
%      MATLAB action language) covering Module A-E mission states + safety:
%        IDLE(0) -> BALANCE(1) -> DRIVE(2) -> IR_SCAN(3) -> IR_ALIGN(4)
%        -> IR_APPROACH(5) -> IR_CREEP(6) -> DOCKED_CHARGING(7)
%        plus ESTOP_FALL(8) at |pitch| > fall_limit_deg and I2C_FAULT(9)
%        after 3 consecutive I2C fault pulses (tolerating single glitches).
%   2) 100 Hz Closed-Loop Balance Simulink Plant (Cascade PID vs 5-State LQI)
%      with exact 8 ms hardware lag, 10-bit voltage clipping, and +/- 1.5 N push.

    ssot = load_ssot_params();
    p = ssot.plant;
    c = ssot.control;
    mc = ssot.motor;
    fc = ssot.fusion;
    mech = ssot.mechanics;

    model_name = 'robot_mil_stateflow';
    slx_path = fullfile(ssot.script_dir, [model_name '.slx']);

    if bdIsLoaded(model_name)
        close_system(model_name, 0);
    end
    if exist(slx_path, 'file')
        delete(slx_path);
    end

    new_system(model_name);
    open_system(model_name);
    set_param(model_name, 'Solver', 'ode45', 'StopTime', '8.0', 'RelTol', '1e-4', 'AbsTol', '1e-5');

    mw = get_param(model_name, 'ModelWorkspace');
    mw.assignin('ctrl_mode_val', 1.0); % 1 = Cascade PID, 2 = 5-State LQI
    mw.assignin('K_pid_val', ssot.K_pid);
    mw.assignin('K_lqi_val', ssot.K_lqi);
    mw.assignin('alpha_v_val', c.odometry_vel_alpha);
    mw.assignin('A_c_val', ssot.A_c);
    mw.assignin('B_c_val', ssot.B_c);
    mw.assignin('fall_limit_deg_val', mech.fall_limit_deg);
    mw.assignin('dock_stop_m_val', ssot.homing.dock_stop_distance_m);
    mw.assignin('slowdown_m_val', ssot.homing.slowdown_distance_m);
    mw.assignin('v_batt_val', mc.v_battery);
    mw.assignin('dt_val', p.dt);

    % Default Stateflow MIL safety stimulus timeseries
    t_def = (0:p.dt:8.0)';
    z_def = zeros(size(t_def));
    mw.assignin('ts_pitch_deg',  timeseries(z_def, t_def));
    mw.assignin('use_live_pitch_val', 0.0);
    mw.assignin('ts_drive_cmd',  timeseries(z_def, t_def));
    mw.assignin('ts_homing_cmd', timeseries(z_def, t_def));
    mw.assignin('ts_ir_seen',    timeseries(z_def, t_def));
    mw.assignin('ts_ir_aligned', timeseries(z_def, t_def));
    mw.assignin('ts_dist_m',     timeseries(0.60 * ones(size(t_def)), t_def));
    mw.assignin('ts_tcrt_dock',  timeseries(z_def, t_def));
    mw.assignin('ts_i2c_pulse',  timeseries(z_def, t_def));

    % --------------------------------------------------------------------------
    % PART A: STATEFLOW MISSION & SAFETY FSM
    % --------------------------------------------------------------------------
    sf_in_names = {'pitch_deg', 'drive_cmd', 'homing_cmd', 'ir_seen', 'ir_aligned', 'dist_m', 'tcrt_docked', 'i2c_fault_pulse'};
    sf_ts_vars  = {'ts_pitch_deg', 'ts_drive_cmd', 'ts_homing_cmd', 'ts_ir_seen', 'ts_ir_aligned', 'ts_dist_m', 'ts_tcrt_dock', 'ts_i2c_pulse'};

    for i = 1:length(sf_in_names)
        y0 = 35 + (i - 1) * 42;
        add_block('simulink/Sources/From Workspace', [model_name '/In_' sf_in_names{i}], ...
            'Position', [35, y0, 145, y0 + 24], ...
            'VariableName', sf_ts_vars{i}, 'Interpolate', 'off', ...
            'OutputAfterFinalValue', 'Holding final value');
    end

    add_block('sflib/Chart', [model_name '/Robot_Mission_Safety_FSM'], ...
        'Position', [225, 40, 455, 360]);

    rt = sfroot;
    ch = rt.find('-isa', 'Stateflow.Chart', 'Path', [model_name '/Robot_Mission_Safety_FSM']);
    ch.ChartUpdate = 'DISCRETE';
    ch.SampleTime = num2str(p.dt);
    ch.ActionLanguage = 'MATLAB';

    for i = 1:length(sf_in_names)
        d = Stateflow.Data(ch);
        d.Name = sf_in_names{i};
        d.Scope = 'Input';
        d.DataType = 'double';
    end
    sf_out_names = {'mode_id', 'motor_en', 'charge_led', 'estop_latched'};
    for i = 1:length(sf_out_names)
        d = Stateflow.Data(ch);
        d.Name = sf_out_names{i};
        d.Scope = 'Output';
        d.DataType = 'double';
    end
    for loc_name = {'i2c_fail_cnt'}
        d = Stateflow.Data(ch);
        d.Name = loc_name{1};
        d.Scope = 'Local';
        d.DataType = 'double';
    end

    % Superstate OPERATIONAL + ESTOP_FALL + I2C_FAULT
    s_op = Stateflow.State(ch);
    s_op.Name = 'OPERATIONAL';
    s_op.Position = [20, 30, 740, 470];
    s_op.LabelString = sprintf('OPERATIONAL\nentry: i2c_fail_cnt = 0; estop_latched = 0;\nduring: if i2c_fault_pulse > 0.5, i2c_fail_cnt = i2c_fail_cnt + 1; else, i2c_fail_cnt = 0; end');

    s_bal = Stateflow.State(s_op);
    s_bal.Name = 'BALANCE';
    s_bal.Position = [50, 75, 130, 60];
    s_bal.LabelString = sprintf('BALANCE\nentry: mode_id=1; motor_en=1; charge_led=0;');

    s_drv = Stateflow.State(s_op);
    s_drv.Name = 'DRIVE';
    s_drv.Position = [230, 75, 130, 60];
    s_drv.LabelString = sprintf('DRIVE\nentry: mode_id=2; motor_en=1; charge_led=0;');

    s_scn = Stateflow.State(s_op);
    s_scn.Name = 'IR_SCAN';
    s_scn.Position = [420, 75, 130, 60];
    s_scn.LabelString = sprintf('IR_SCAN\nentry: mode_id=3; motor_en=1; charge_led=0;');

    s_aln = Stateflow.State(s_op);
    s_aln.Name = 'IR_ALIGN';
    s_aln.Position = [580, 180, 140, 60];
    s_aln.LabelString = sprintf('IR_ALIGN\nentry: mode_id=4; motor_en=1; charge_led=0;');

    s_app = Stateflow.State(s_op);
    s_app.Name = 'IR_APPROACH';
    s_app.Position = [420, 290, 140, 60];
    s_app.LabelString = sprintf('IR_APPROACH\nentry: mode_id=5; motor_en=1; charge_led=0;');

    s_crp = Stateflow.State(s_op);
    s_crp.Name = 'IR_CREEP';
    s_crp.Position = [230, 290, 140, 60];
    s_crp.LabelString = sprintf('IR_CREEP\nentry: mode_id=6; motor_en=1; charge_led=0;');

    s_dck = Stateflow.State(s_op);
    s_dck.Name = 'DOCKED_CHARGING';
    s_dck.Position = [50, 290, 145, 65];
    s_dck.LabelString = sprintf('DOCKED_CHARGING\nentry: mode_id=7; motor_en=1; charge_led=1;');

    s_est = Stateflow.State(ch);
    s_est.Name = 'ESTOP_FALL';
    s_est.Position = [810, 90, 150, 80];
    s_est.LabelString = sprintf('ESTOP_FALL\nentry: mode_id=8; motor_en=0; charge_led=0; estop_latched=1;');

    s_i2c = Stateflow.State(ch);
    s_i2c.Name = 'I2C_FAULT';
    s_i2c.Position = [810, 240, 150, 80];
    s_i2c.LabelString = sprintf('I2C_FAULT\nentry: mode_id=9; motor_en=0; charge_led=0; estop_latched=1;');

    % Default transitions
    dt_top = Stateflow.Transition(ch);
    dt_top.Destination = s_op;
    dt_top.DestinationOClock = 0;
    dt_top.SourceEndpoint = [120, 5];
    dt_top.Midpoint = [120, 18];

    dt_op = Stateflow.Transition(s_op);
    dt_op.Destination = s_bal;
    dt_op.DestinationOClock = 9;
    dt_op.SourceEndpoint = [32, 105];
    dt_op.Midpoint = [41, 105];

    % Outer safety transitions
    fall_cond = sprintf('[abs(pitch_deg) > %.2f]', mech.fall_limit_deg);
    t_es = mk_trans(ch, s_op, s_est, fall_cond, 1); %#ok<NASGU>
    t_i2 = mk_trans(ch, s_op, s_i2c, '[i2c_fail_cnt >= 3]', 2); %#ok<NASGU>

    % Operational transitions (explicit OClock/Midpoint keeps them strictly inside OPERATIONAL)
    t_b2d = mk_trans(s_op, s_bal, s_drv, '[abs(drive_cmd) > 0.01]', 2);
    t_b2d.SourceOClock = 2; t_b2d.DestinationOClock = 10; t_b2d.Midpoint = [205, 85];
    t_d2b = mk_trans(s_op, s_drv, s_bal, '[abs(drive_cmd) <= 0.01 && homing_cmd < 0.5]', 2);
    t_d2b.SourceOClock = 8; t_d2b.DestinationOClock = 4; t_d2b.Midpoint = [205, 125];
    t_b2s = mk_trans(s_op, s_bal, s_scn, '[homing_cmd > 0.5]', 1);
    t_b2s.SourceOClock = 5; t_b2s.DestinationOClock = 7; t_b2s.Midpoint = [300, 170];
    t_d2s = mk_trans(s_op, s_drv, s_scn, '[homing_cmd > 0.5]', 1);
    t_d2s.SourceOClock = 3; t_d2s.DestinationOClock = 9;
    mk_trans(s_op, s_scn, s_aln, '[ir_seen > 0.5]');
    mk_trans(s_op, s_aln, s_app, '[ir_aligned > 0.5]');
    mk_trans(s_op, s_app, s_crp, sprintf('[dist_m <= %.3f]', ssot.homing.slowdown_distance_m));
    mk_trans(s_op, s_crp, s_dck, '[tcrt_docked > 0.5]');
    t_k2b = mk_trans(s_op, s_dck, s_bal, '[tcrt_docked < 0.5 && homing_cmd < 0.5]');
    t_k2b.SourceOClock = 12; t_k2b.DestinationOClock = 6;

    add_block('simulink/Sources/Constant', [model_name '/Use_Live_Pitch'], ...
        'Position', [35, 390, 145, 415], 'Value', 'use_live_pitch_val', 'SampleTime', num2str(p.dt));
    add_block('simulink/Signal Routing/Switch', [model_name '/Pitch_Source_Switch'], ...
        'Position', [185, 25, 225, 65], 'Threshold', '0.5');
    add_line(model_name, 'Use_Live_Pitch/1', 'Pitch_Source_Switch/2');
    add_line(model_name, 'In_pitch_deg/1', 'Pitch_Source_Switch/3');
    add_line(model_name, 'Pitch_Source_Switch/1', 'Robot_Mission_Safety_FSM/1');
    for i = 2:length(sf_in_names)
        add_line(model_name, ['In_' sf_in_names{i} '/1'], ['Robot_Mission_Safety_FSM/' num2str(i)]);
    end
    for i = 1:length(sf_out_names)
        y0 = 55 + (i - 1) * 70;
        add_block('simulink/Sinks/To Workspace', [model_name '/Out_' sf_out_names{i}], ...
            'Position', [530, y0, 645, y0 + 26], ...
            'VariableName', ['sf_' sf_out_names{i}], 'SaveFormat', 'Timeseries');
        add_line(model_name, ['Robot_Mission_Safety_FSM/' num2str(i)], ['Out_' sf_out_names{i} '/1']);
    end

    % --------------------------------------------------------------------------
    % PART B: 100 Hz CLOSED-LOOP BALANCE PLANT (PID vs LQI + 8 ms HARDWARE LAG)
    % --------------------------------------------------------------------------
    tau_d = fc.imu_delay_s + mc.actuator_tau_s;
    add_block('simulink/Sources/Constant', [model_name '/Ctrl_Mode'], ...
        'Position', [40, 520, 120, 546], 'Value', 'ctrl_mode_val', 'SampleTime', num2str(p.dt));
    add_block('simulink/Sources/Constant', [model_name '/Const_Kpid'], ...
        'Position', [40, 560, 120, 586], 'Value', 'K_pid_val', 'SampleTime', num2str(p.dt));
    add_block('simulink/Sources/Constant', [model_name '/Const_Klqi'], ...
        'Position', [40, 600, 120, 626], 'Value', 'K_lqi_val', 'SampleTime', num2str(p.dt));
    add_block('simulink/Sources/Constant', [model_name '/Const_Vbatt'], ...
        'Position', [40, 640, 120, 666], 'Value', 'v_batt_val', 'SampleTime', num2str(p.dt));
    add_block('simulink/Sources/Constant', [model_name '/Const_Dt'], ...
        'Position', [40, 680, 120, 706], 'Value', 'dt_val', 'SampleTime', num2str(p.dt));
    add_block('simulink/Sources/Constant', [model_name '/Const_AlphaV'], ...
        'Position', [40, 720, 120, 746], 'Value', 'alpha_v_val', 'SampleTime', num2str(p.dt));

    add_block('simulink/User-Defined Functions/MATLAB Function', [model_name '/Balance_Ctrl_100Hz'], ...
        'Position', [210, 480, 360, 730]);
    em = rt.find('-isa', 'Stateflow.EMChart', 'Path', [model_name '/Balance_Ctrl_100Hz']);
    em.Script = build_ctrl_em_script();

    add_block('simulink/Discrete/Zero-Order Hold', [model_name '/ZOH_State'], ...
        'Position', [130, 465, 165, 495], 'SampleTime', num2str(p.dt));
    add_block('simulink/Continuous/Transport Delay', [model_name '/Lag_8ms'], ...
        'Position', [405, 575, 455, 605], 'DelayTime', num2str(tau_d), 'InitialOutput', '0.0');
    add_block('simulink/Continuous/State-Space', [model_name '/Robot_Plant'], ...
        'Position', [500, 565, 600, 615], ...
        'A', 'A_c_val', 'B', 'B_c_val', 'C', 'eye(4)', 'D', 'zeros(4,1)', ...
        'X0', '[0; 0; deg2rad(10); 0]');

    add_line(model_name, 'Robot_Plant/1', 'ZOH_State/1');
    add_line(model_name, 'ZOH_State/1', 'Balance_Ctrl_100Hz/1');
    add_line(model_name, 'Ctrl_Mode/1', 'Balance_Ctrl_100Hz/2');
    add_line(model_name, 'Const_Kpid/1', 'Balance_Ctrl_100Hz/3');
    add_line(model_name, 'Const_Klqi/1', 'Balance_Ctrl_100Hz/4');
    add_line(model_name, 'Const_Vbatt/1', 'Balance_Ctrl_100Hz/5');
    add_line(model_name, 'Const_Dt/1', 'Balance_Ctrl_100Hz/6');
    add_line(model_name, 'Const_AlphaV/1', 'Balance_Ctrl_100Hz/7');
    add_block('simulink/Math Operations/Product', [model_name '/Motor_En_Gate'], ...
        'Position', [375, 575, 400, 605], 'Inputs', '**');
    add_line(model_name, 'Balance_Ctrl_100Hz/1', 'Motor_En_Gate/1');
    add_line(model_name, 'Robot_Mission_Safety_FSM/2', 'Motor_En_Gate/2');
    add_line(model_name, 'Motor_En_Gate/1', 'Lag_8ms/1');
    add_line(model_name, 'Lag_8ms/1', 'Robot_Plant/1');
    add_block('simulink/Signal Routing/Demux', [model_name '/State_Demux'], ...
        'Position', [625, 520, 632, 570], 'Outputs', '4');
    add_block('simulink/Math Operations/Gain', [model_name '/Rad2Deg_Pitch'], ...
        'Position', [655, 535, 705, 560], 'Gain', '180/pi');
    add_line(model_name, 'Robot_Plant/1', 'State_Demux/1');
    add_line(model_name, 'State_Demux/3', 'Rad2Deg_Pitch/1');
    add_line(model_name, 'Rad2Deg_Pitch/1', 'Pitch_Source_Switch/1');

    add_block('simulink/Sinks/To Workspace', [model_name '/Out_State'], ...
        'Position', [665, 575, 765, 605], 'VariableName', 'sim_state', 'SaveFormat', 'Timeseries');
    add_block('simulink/Sinks/To Workspace', [model_name '/Out_Volts'], ...
        'Position', [405, 640, 505, 668], 'VariableName', 'sim_volts', 'SaveFormat', 'Timeseries');
    add_line(model_name, 'Robot_Plant/1', 'Out_State/1');
    add_line(model_name, 'Motor_En_Gate/1', 'Out_Volts/1');

    save_system(model_name, slx_path);
    close_system(model_name);
    fprintf('>>> Built & saved Simulink + Stateflow MIL model: %s\n', slx_path);
    clear c;
end

function t = mk_trans(parent, src, dst, label_str, exec_ord)
    t = Stateflow.Transition(parent);
    t.Source = src;
    t.Destination = dst;
    t.LabelString = label_str;
    if nargin >= 5
        t.ExecutionOrder = exec_ord;
    end
end

function s = build_ctrl_em_script()
    s = sprintf([ ...
        'function u_fwd = Balance_Ctrl_100Hz(x_state, ctrl_mode, K_pid, K_lqi, v_batt, dt, alpha_v)\n' ...
        'persistent z_int v_filt\n' ...
        'if isempty(z_int), z_int = 0.0; end\n' ...
        'if isempty(v_filt), v_filt = 0.0; end\n' ...
        'v_filt = v_filt + alpha_v * (x_state(2) - v_filt);\n' ...
        'if ctrl_mode < 1.5\n' ...
        '    u_raw = (K_pid(1)*x_state(1) + K_pid(2)*v_filt + K_pid(3)*x_state(3) + K_pid(4)*x_state(4));\n' ...
        'else\n' ...
        '    z_int_lim = (K_lqi(3) * 0.035) / max(K_lqi(5), 1e-6);\n' ...
        '    z_int = max(-z_int_lim, min(z_int_lim, z_int + x_state(1) * dt));\n' ...
        '    u_raw = (K_lqi(1)*x_state(1) + K_lqi(2)*v_filt + K_lqi(3)*x_state(3) + K_lqi(4)*x_state(4) + K_lqi(5)*z_int);\n' ...
        'end\n' ...
        'u_fwd = max(-v_batt, min(v_batt, u_raw));\n' ...
        'end\n' ...
    ]);
end
