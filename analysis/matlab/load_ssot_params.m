function ssot = load_ssot_params()
% LOAD_SSOT_PARAMS Load Single-Source-of-Truth robot/control/plant parameters
% from analysis/matlab/ssot_params.json (exported from self_balancing_robot/config.py
% and analysis/controllers/lqi/design_lqi.py), reconstruct state-space matrices,
% verify < 1e-9 parity with Python, and provide figure export helpers.

    script_dir = fileparts(mfilename('fullpath'));
    project_root = fileparts(fileparts(script_dir));
    json_path = fullfile(script_dir, 'ssot_params.json');
    if ~exist(json_path, 'file')
        error('SSOT JSON missing: %s. Run python -B analysis/matlab/export_ssot_params.py first.', json_path);
    end

    raw = jsondecode(fileread(json_path));
    ssot = raw;
    ssot.script_dir = script_dir;
    ssot.project_root = project_root;
    ssot.fig_dir = fullfile(project_root, 'analysis', 'figures', 'matlab');
    if ~exist(ssot.fig_dir, 'dir')
        mkdir(ssot.fig_dir);
    end

    % Reconstruct 4-state continuous (A_c, B_c) for x = [x_pos; v; theta_fwd; theta_dot_fwd]
    p = raw.plant;
    i_wheel = 0.5 * p.m_wheel * (p.wheel_radius ^ 2);
    m11 = p.m_body + 2.0 * p.m_wheel + 2.0 * i_wheel / (p.wheel_radius ^ 2);
    m12 = p.m_body * p.com_height;
    m21 = m12;
    m22 = p.i_body + p.m_body * (p.com_height ^ 2);
    m_mat = [m11, m12; m21, m22];
    m_inv = inv(m_mat);

    alpha_u = 2.0 * (p.kt_wheel / p.r_total);
    rem_ke = (1.0 - p.back_emf_ff_ratio) * p.ke_wheel;
    beta_w = 2.0 * ((p.kt_wheel * rem_ke / p.r_total) + p.viscous_total);

    f_tau = [1.0 / p.wheel_radius; -1.0];
    f_grav = [0.0; p.m_body * p.gravity * p.com_height];

    acc_u = m_inv * (alpha_u * f_tau);
    acc_v = m_inv * (-beta_w / p.wheel_radius * f_tau);
    acc_theta = m_inv * f_grav;
    acc_theta_dot = m_inv * (beta_w * f_tau);

    A_c = [
        0.0, 1.0, 0.0, 0.0;
        0.0, acc_v(1), acc_theta(1), acc_theta_dot(1);
        0.0, 0.0, 0.0, 1.0;
        0.0, acc_v(2), acc_theta(2), acc_theta_dot(2)
    ];
    B_c = [0.0; acc_u(1); 0.0; acc_u(2)];

    % ZOH discretization via matrix exponential (exact match to design_lqi.py)
    n = size(A_c, 1);
    m = size(B_c, 2);
    aug = zeros(n + m, n + m);
    aug(1:n, 1:n) = A_c * p.dt;
    aug(1:n, n+1:n+m) = B_c * p.dt;
    exp_aug = expm(aug);
    A_d = exp_aug(1:n, 1:n);
    B_d = exp_aug(1:n, n+1:n+m);

    % Verify parity with Python-exported matrices
    py_Ac = double(p.A_c);
    py_Bc = double(p.B_c);
    py_Ad = double(p.A_d);
    py_Bd = double(p.B_d);
    err_Ac = max(abs(A_c(:) - py_Ac(:)));
    err_Bc = max(abs(B_c(:) - py_Bc(:)));
    err_Ad = max(abs(A_d(:) - py_Ad(:)));
    err_Bd = max(abs(B_d(:) - py_Bd(:)));
    max_err = max([err_Ac, err_Bc, err_Ad, err_Bd]);
    if max_err >= 1e-9
        error('SSOT state-space parity mismatch with Python: max_err = %.3e', max_err);
    end

    % 5-state augmented discrete model: [x_pos; v; theta_fwd; theta_dot_fwd; z_int]
    A_aug = zeros(5, 5);
    A_aug(1:4, 1:4) = A_d;
    A_aug(5, 1) = p.dt;
    A_aug(5, 5) = 1.0;
    B_aug = [B_d; 0.0];

    % SSOT feedback vectors for stabilizing law u_fwd = +K * x
    % (In Python/Webots: u_volts = -u_fwd, matching design_lqi.py k_pos = -k_opt)
    c = raw.control;
    K_lqi = [c.lqi_k_x, c.lqi_k_v, c.lqi_k_theta, c.lqi_k_theta_dot, c.lqi_k_i];
    K_pid = [c.kp_volt * c.kp_pos, c.kp_volt * c.kv_vel, c.kp_volt, c.kd_volt];

    % Exact SSOT outer-loop odometry velocity LPF (odometry_vel_alpha = 0.10)
    % State for PID: [x; v; theta_fwd; theta_dot_fwd; v_filt]
    % State for LQI: [x; v; theta_fwd; theta_dot_fwd; v_filt; z_int]
    av = c.odometry_vel_alpha;
    A_d_vf = zeros(5, 5);
    A_d_vf(1:4, 1:4) = A_d;
    A_d_vf(5, 2) = av;
    A_d_vf(5, 5) = 1.0 - av;
    B_d_vf = [B_d; 0.0];
    K_pid_vf = [c.kp_volt * c.kp_pos, 0.0, c.kp_volt, c.kd_volt, c.kp_volt * c.kv_vel];

    A_aug_vf = zeros(6, 6);
    A_aug_vf(1:5, 1:5) = A_d_vf;
    A_aug_vf(6, 1) = p.dt;
    A_aug_vf(6, 6) = 1.0;
    B_aug_vf = [B_d_vf; 0.0];
    K_lqi_vf = [c.lqi_k_x, 0.0, c.lqi_k_theta, c.lqi_k_theta_dot, c.lqi_k_v, c.lqi_k_i];

    ssot.A_c = A_c;
    ssot.B_c = B_c;
    ssot.A_d = A_d;
    ssot.B_d = B_d;
    ssot.A_aug = A_aug;
    ssot.B_aug = B_aug;
    ssot.K_lqi = K_lqi;
    ssot.K_pid = K_pid;
    ssot.A_d_vf = A_d_vf;
    ssot.B_d_vf = B_d_vf;
    ssot.K_pid_vf = K_pid_vf;
    ssot.A_aug_vf = A_aug_vf;
    ssot.B_aug_vf = B_aug_vf;
    ssot.K_lqi_vf = K_lqi_vf;
    ssot.parity_max_err = max_err;
    ssot.m_inv = m_inv;
    ssot.m_mat = m_mat;
    ssot.alpha_u = alpha_u;
    ssot.beta_w = beta_w;

    % Academic publication plot defaults
    set(groot, 'defaultFigureColor', [1 1 1]);
    set(groot, 'defaultAxesColor', [1 1 1]);
    set(groot, 'defaultAxesXColor', [0.15 0.15 0.15]);
    set(groot, 'defaultAxesYColor', [0.15 0.15 0.15]);
    set(groot, 'defaultTextColor', [0.10 0.10 0.10]);
    set(groot, 'defaultLegendTextColor', [0.10 0.10 0.10]);
    set(groot, 'defaultLegendColor', [1 1 1]);
    set(groot, 'defaultLegendEdgeColor', [0.75 0.78 0.82]);
    set(groot, 'defaultAxesGridColor', [0.84 0.86 0.90]);
    set(groot, 'defaultAxesGridAlpha', 0.75);
    set(groot, 'defaultAxesFontName', 'Times New Roman');
    set(groot, 'defaultTextFontName', 'Times New Roman');
    set(groot, 'defaultLegendFontName', 'Times New Roman');
    set(groot, 'defaultTextInterpreter', 'none');
    set(groot, 'defaultLegendInterpreter', 'none');
    set(groot, 'defaultAxesTickLabelInterpreter', 'none');
end
