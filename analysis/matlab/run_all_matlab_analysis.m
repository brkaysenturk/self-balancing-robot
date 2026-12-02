function summary = run_all_matlab_analysis()
% RUN_ALL_MATLAB_ANALYSIS Executes all 6 offline SSOT MATLAB R2025b verification
% modules, generates all 9 300 DPI figures under analysis/figures/matlab/,
% builds both Simulink (.slx) models, and saves
% analysis/matlab/matlab_verification_summary.json.
% (Telemetry/bench log system identification `system_id_robot.m` reads live
% ESP32 or Webots CSV logs on demand and is intentionally excluded from the
% offline batch.)

    ssot = load_ssot_params();
    apply_thesis_theme();
    summary = struct();
    summary.ssot_parity_max_err = ssot.parity_max_err;

    summary.stability = control_stability_analysis();
    summary.robust    = robust_nonlinear_stability_analysis();
    build_robot_mil_stateflow();
    summary.mil       = run_robot_mil_verification();
    summary.mpc       = mpc_vs_controllers_benchmark();
    summary.simscape  = simscape_robot_dynamics();
    summary.kalman_dob = kalman_dob_fusion_analysis();

    expected_figs = {
        'matlab_fig1_stability_root_locus.png', ...
        'matlab_fig2_stability_bode_nyquist.png', ...
        'matlab_fig3_stability_step_push_response.png', ...
        'matlab_fig4_robust_zdomain_sensitivity.png', ...
        'matlab_fig5_nonlinear_backlash_roa.png', ...
        'matlab_fig6_simulink_mil_stateflow.png', ...
        'matlab_fig7_mpc_benchmark.png', ...
        'matlab_fig8_simscape_torque_inertia.png', ...
        'matlab_fig9_kalman_dare_and_dob_rejection.png'
    };

    for i = 1:length(expected_figs)
        fpath = fullfile(ssot.fig_dir, expected_figs{i});
        if ~exist(fpath, 'file')
            error('Expected MATLAB figure was not created: %s', fpath);
        end
        d = dir(fpath);
        if d.bytes < 10000
            error('Generated figure is unexpectedly small (%d bytes): %s', d.bytes, fpath);
        end
    end

    json_out = fullfile(ssot.script_dir, 'matlab_verification_summary.json');
    fid = fopen(json_out, 'w', 'n', 'UTF-8');
    fprintf(fid, '%s\n', jsonencode(summary, 'PrettyPrint', true));
    fclose(fid);

    fprintf('\n====================================================================\n');
    fprintf('  ALL 9 MATLAB R2025b FIGURES & VERIFICATION SUMMARY COMPLETE!       \n');
    fprintf('  Summary saved to: %s\n', json_out);
    fprintf('====================================================================\n');
end
