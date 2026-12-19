function generate_report_figures()
% GENERATE_REPORT_FIGURES Regenerates all 10 final English, light-theme figures
% for the Monza Nonlinear Systems report (report/figures/).
%
% Respects repository ownership strictly:
%   - Does NOT modify official_sim/, controllers/pietro_fcl/, or shared/.
%   - Redirects Simulink cache/codegen to tempdir via Simulink.fileGenControl.
%   - Standardizes terminology across every plot:
%       * English titles, axes, legends
%       * Light/white background (exportgraphics ... 'BackgroundColor', 'white')
%       * Rotational inertia symbol: kappa (not alpha)
%       * Controller acronym: CLF (Control Lyapunov Function)
%
% Outputs written to report/figures/:
%   1) phase2_identification.png
%   2) validate_sim_results.png     (full 1->7 sim_fixed match & estimator)
%   3) nonlinear_analysis.png       (Panel 4 ylim [0, 22] shows N_crit = 18.31)
%   4) level0_single_track.png      (CLF, kappa=1.5)
%   5) simulink_closed_loop.png     (from shared/results/benchmark_results.mat)
%   6) rl_training_curves.png       (NEW: 1908 episodes from train_history.mat)
%   7) nominal_all_diffs.png        (from shared/results/benchmark_results.mat)
%   8) benchmark_nominal_compare.png
%   9) benchmark_ood_compare.png    (smooth 256-level colormap, unambiguous titles)
%  10) benchmark_simulink_compare.png

    report_dir = fileparts(mfilename('fullpath'));
    repo_root  = fileparts(report_dir);
    fig_dir    = fullfile(report_dir, 'figures');
    if ~exist(fig_dir, 'dir'), mkdir(fig_dir); end

    off_dir    = fullfile(repo_root, 'official_sim');
    shared_dir = fullfile(repo_root, 'shared');
    simfix_dir = fullfile(shared_dir, 'sim_fixed');
    pietro_dir = fullfile(repo_root, 'controllers', 'pietro_fcl');
    lorenz_dir = fullfile(repo_root, 'controllers', 'lorenzo_rl');

    addpath(off_dir, shared_dir, simfix_dir, pietro_dir, lorenz_dir);

    prev_cfg  = Simulink.fileGenControl('getConfig');
    cache_dir = fullfile(tempdir, 'monza_report_figures_cache');
    if ~exist(cache_dir, 'dir'), mkdir(cache_dir); end
    Simulink.fileGenControl('set', ...
        'CacheFolder', cache_dir, ...
        'CodeGenFolder', cache_dir, ...
        'createDir', true);
    w_state = warning('off', 'all');
    cleanup_h = onCleanup(@() restore_env(prev_cfg, w_state)); %#ok<NASGU>

    fprintf('=========================================================================\n');
    fprintf(' GENERATING 10 ENGLISH LIGHT-THEME REPORT FIGURES -> report/figures/\n');
    fprintf('=========================================================================\n\n');

    % 1) Phase 2 open-loop identification on official_sim/TFM_SIMULACI_N1.slx
    gen_phase2_identification(fullfile(fig_dir, 'phase2_identification.png'));

    % 2) Fast simulator validation (full 1->7 sim_fixed match + physics_exact + estimator)
    gen_validate_sim_results(fullfile(fig_dir, 'validate_sim_results.png'));

    % 3) Nonlinear dynamical analysis (Panel 4 ylim [0, 22])
    gen_nonlinear_analysis(fullfile(fig_dir, 'nonlinear_analysis.png'));

    % 4) Level-0 single-track CLF + Quasi-SMC verification
    gen_level0_single_track(fullfile(fig_dir, 'level0_single_track.png'));

    % Load shared benchmark results for Figures 5, 7, 8, 9, 10
    bench_s = load(fullfile(shared_dir, 'results', 'benchmark_results.mat'), 'bench');
    bench   = bench_s.bench;

    % 5) Simulink closed-loop 2D trajectories (CLF + Quasi-SMC)
    gen_simulink_closed_loop(bench, fullfile(fig_dir, 'simulink_closed_loop.png'));

    % 6) NEW: RL SAC curriculum training curves (1908 episodes)
    th_path = fullfile(lorenz_dir, 'results', 'train_history.mat');
    gen_rl_training_curves(th_path, fullfile(fig_dir, 'rl_training_curves.png'));

    % 7) RL SAC nominal rollouts across Diff 1..4
    gen_nominal_all_diffs(bench, fullfile(fig_dir, 'nominal_all_diffs.png'));

    % 8) Benchmark nominal 0 ms comparison
    gen_benchmark_nominal_compare(bench, fullfile(fig_dir, 'benchmark_nominal_compare.png'));

    % 9) Benchmark OOD & physics_exact heatmap (smooth 256-level colormap)
    gen_benchmark_ood_compare(bench, fullfile(fig_dir, 'benchmark_ood_compare.png'));

    % 10) Benchmark Simulink closed-loop comparison
    gen_benchmark_simulink_compare(bench, fullfile(fig_dir, 'benchmark_simulink_compare.png'));

    fprintf('\nAll 10 figures generated successfully in: %s\n', fig_dir);
end

%% =========================================================================
%  HELPER: Figure setup & cleanup
%  =========================================================================
function fig = new_light_fig(pos)
    fig = figure('Visible', 'off', 'Color', 'w', 'Position', pos);
    try
        fig.Theme = 'light';
    catch
    end
end

function save_and_close(fig, out_png)
    exportgraphics(fig, out_png, 'Resolution', 150, 'BackgroundColor', 'white');
    close(fig);
    fprintf('  [OK] %s\n', out_png);
end

function restore_env(prev_cfg, w_state)
    warning(w_state);
    Simulink.fileGenControl('setConfig', 'config', prev_cfg);
end

%% =========================================================================
%  FIGURE 1 — phase2_identification.png
%  =========================================================================
function gen_phase2_identification(out_png)
    fprintf('[1/10] Phase 2 identification (official_sim/TFM_SIMULACI_N1.slx)...\n');
    Ts = 0.033; g = 9.8; M_nom = 0.007;

    % Exp 1: viscous damping c_v/M
    u1_const = -0.25;
    t1 = (0:Ts:1.5)';
    u1 = u1_const * ones(size(t1));
    sim1 = sim_official_monza(3, t1, u1, t1(end));
    x1 = sim1.pose_ref(:, 1); y1 = sim1.pose_ref(:, 2); dxt1 = sim1.vel_ref(:, 1);
    res_piso1 = abs(y1 - (-0.54 * x1.^2 + 0.1143));
    on_track1 = (res_piso1 < 1e-4) & (dxt1 > 0.01) & (x1 > -0.1075);
    idx1 = find(on_track1(1:end-1) & on_track1(2:end));
    idx1 = idx1(2:end-1);
    d2x_meas = (dxt1(idx1+1) - dxt1(idx1)) / Ts;
    a_grav   = -g * sin(atan(-1.08 * x1(idx1)) + u1_const);
    y_reg    = a_grav - d2x_meas;
    phi_reg  = dxt1(idx1);
    cv_over_M_hat = (phi_reg' * y_reg) / (phi_reg' * phi_reg);
    cv_hat        = cv_over_M_hat * M_nom;
    rmse_exp1     = sqrt(mean((y_reg - cv_over_M_hat * phi_reg).^2));
    fprintf('       Exp1: c_v/M = %.6f s^-1, c_v = %.6f N*s/m, RMSE = %.2e (N=%d)\n', ...
        cv_over_M_hat, cv_hat, rmse_exp1, numel(idx1));

    % Exp 2: initial launch V_0
    t2 = (0:Ts:3.0)';
    u2 = zeros(size(t2));
    u_steps_exp2 = [0.00, -0.04, -0.07, -0.085, -0.095, -0.11, -0.13, -0.16, -0.16, -0.16];
    for k = 1:length(t2)
        blk = min(floor(t2(k) / (10*Ts)) + 1, length(u_steps_exp2));
        u2(k) = u_steps_exp2(blk);
    end
    sim2 = sim_official_monza(3, t2, u2, t2(end));
    dxt2 = sim2.vel_ref(:, 1); tt2 = sim2.t;
    k_launch = find(abs(dxt2) > 1e-4, 1, 'first');
    V0_hat   = dxt2(k_launch);

    % Exp 3: ZOH 0.33 s verification
    t3 = (0:Ts:1.32)';
    t_cmd_switch = 0.43;
    u3 = -0.25 * ones(size(t3));
    u3(t3 >= t_cmd_switch) = +0.25;
    sim3 = sim_official_monza(3, t3, u3, t3(end));
    x3 = sim3.pose_ref(:, 1); dxt3 = sim3.vel_ref(:, 1); tt3 = sim3.t;
    d2x3     = (dxt3(2:end) - dxt3(1:end-1)) / Ts;
    arg_asin = max(-1, min(1, -(d2x3 + cv_over_M_hat * dxt3(1:end-1)) / g));
    u_eff3   = asin(arg_asin) - atan(-1.08 * x3(1:end-1));
    tt3_mid  = tt3(1:end-1);
    k_after  = find(tt3_mid >= t_cmd_switch);
    k_eff_sw = k_after(find(abs(u_eff3(k_after) - (-0.25)) > 0.1, 1, 'first'));
    t_eff_sw = tt3_mid(k_eff_sw);

    % Exp 4: Coulomb static friction
    t4 = (0:Ts:6.60)';
    u4 = zeros(size(t4));
    for k = 1:length(t4)
        tk = t4(k);
        if tk < 0.33
            u4(k) = -0.25;
        elseif tk < 0.66
            u4(k) = +0.03;
        elseif tk < 1.32
            u4(k) = 0.00;
        else
            step_idx = floor((tk - 1.32) / (10*Ts)) + 1;
            u4(k) = -0.004 * step_idx;
        end
    end
    sim4 = sim_official_monza(3, t4, u4, t4(end));
    x4 = sim4.pose_ref(:, 1); tt4 = sim4.t;
    dx_step4 = abs(diff(x4));
    idx_after_brake = find(tt4(1:end-1) >= 0.70 & x4(1:end-1) > -0.08);
    stuck_mask  = (dx_step4 < 1e-9) & (x4(1:end-1) > -0.08);
    k_stuck_rel = find(stuck_mask(idx_after_brake), 1, 'first');
    k_stuck = NaN; k_break = NaN;
    if ~isempty(k_stuck_rel)
        k_stuck = idx_after_brake(k_stuck_rel);
        k_break_rel = find(~stuck_mask(k_stuck:end), 1, 'first');
        if ~isempty(k_break_rel)
            k_break = k_stuck + k_break_rel - 1;
        else
            k_break = length(tt4);
        end
    end

    fig = new_light_fig([80 80 1240 820]);

    subplot(2, 2, 1);
    plot(phi_reg, y_reg, 'o', 'Color', [0.12 0.38 0.78], 'MarkerSize', 6, 'LineWidth', 1.3); hold on;
    x_line = linspace(0, max(phi_reg)*1.05, 50);
    plot(x_line, cv_over_M_hat * x_line, 'r-', 'LineWidth', 1.9);
    grid on;
    xlabel('Velocity $\dot{x}$ [m/s]', 'Interpreter', 'latex');
    ylabel('$a_g - \ddot{x}$ [m/s$^2$]', 'Interpreter', 'latex');
    title(sprintf('Exp 1: OLS Fit c_v/M = %.4f s^{-1} (c_v = %.5f N\\cdots/m)', cv_over_M_hat, cv_hat));
    legend('Simulink data', 'OLS regression', 'Location', 'northwest');

    subplot(2, 2, 2);
    yyaxis left;
    plot(tt2, dxt2, '-', 'Color', [0.12 0.38 0.78], 'LineWidth', 1.7); hold on;
    plot(tt2(k_launch), dxt2(k_launch), 'ro', 'MarkerSize', 8, 'LineWidth', 1.8);
    ylabel('Velocity $\dot{x}$ [m/s]', 'Interpreter', 'latex');
    yyaxis right;
    stairs(t2, u2, 'k--', 'LineWidth', 1.2);
    ylabel('Input u [rad]');
    xlim([0 max(tt2)]); grid on; xlabel('Time [s]');
    title(sprintf('Exp 2: Initial Launch at t = %.3f s, V_0 = %.4f m/s', tt2(k_launch), V0_hat));
    legend('Velocity dx/dt', 'Launch sample', 'Command u', 'Location', 'northwest');

    subplot(2, 2, 3);
    stairs(t3, u3, 'k--', 'LineWidth', 1.4); hold on;
    stairs(tt3_mid, u_eff3, '-', 'Color', [0.12 0.38 0.78], 'LineWidth', 1.9);
    xline(t_cmd_switch, 'r:', 'LineWidth', 1.4);
    xline(0.66, '-', 'Color', [0.10 0.62 0.25], 'LineStyle', ':', 'LineWidth', 1.5);
    xlim([0 max(tt3)]); ylim([-0.36 0.36]); grid on;
    xlabel('Time [s]'); ylabel('Disk angle [rad]');
    title(sprintf('Exp 3: Input ZOH 0.33 s (cmd @ %.2f s \\rightarrow eff @ %.2f s)', t_cmd_switch, t_eff_sw));
    legend('Commanded u', 'Reconstructed u_{eff}', 'Command switch', 'ZOH edge 0.66 s', 'Location', 'northwest');

    subplot(2, 2, 4);
    yyaxis left;
    plot(tt4, x4, '-', 'Color', [0.12 0.38 0.78], 'LineWidth', 1.7); hold on;
    if ~isnan(k_stuck)
        xline(tt4(k_stuck), 'r--', 'LineWidth', 1.3);
        xline(tt4(k_break), 'g--', 'LineWidth', 1.3, 'Color', [0.10 0.62 0.25]);
    end
    ylabel('Position x [m]');
    yyaxis right;
    stairs(t4, u4, 'k:', 'LineWidth', 1.3);
    ylabel('Input u [rad]');
    xlim([0 max(tt4)]); grid on; xlabel('Time [s]');
    title('Exp 4: Coulomb Stiction (Lock-in & Break-free)');
    if ~isnan(k_stuck)
        legend('Position x', sprintf('Lock-in (%.2f s)', tt4(k_stuck)), ...
            sprintf('Break-free (%.2f s)', tt4(k_break)), 'Input ramp u', 'Location', 'northwest');
    end

    sgtitle('Experimental Open-Loop Identification on official\_sim/TFM\_SIMULACI\_N1.slx', 'FontWeight', 'bold');
    save_and_close(fig, out_png);
end

%% =========================================================================
%  FIGURE 2 — validate_sim_results.png (Full 1->7 sim_fixed + physics_exact)
%  =========================================================================
function gen_validate_sim_results(out_png)
    fprintf('[2/10] Fast simulator validation (full 1->7 sim_fixed + physics_exact + estimator)...\n');
    Ts = 0.033;

    % Full 1->7 descent on Diff. 1 (identical demo controller as build_and_verify_sim_fixed.m)
    p_goal = monza_default_params(1, 'simulink_match');
    p_goal.fix_piso67_bugs = true;
    p_goal.max_time = 25.0;

    [st, obs_raw] = monza_reset(p_goal);
    est = monza_state_estimator(obs_raw.pose_ref, obs_raw.vel_ref, 1, []);

    u_hist = [];
    tr_fast.t = []; tr_fast.pose_ref = []; tr_fast.vel_ref = []; tr_fast.piso = []; tr_fast.cont = [];
    for k = 1:80
        x_cur = obs_raw.pose_ref(1);
        v_cur = obs_raw.vel_ref(1);
        phi_x = atan(-1.08 * x_cur);
        if est.piso < 7
            if est.in_caduta
                u_k = 0.0;
            else
                v_mag = 0.22;
                if est.piso == 6, v_mag = 0.28; end
                v_des = v_mag * est.dir_target;
                a_des = 3.2 * v_cur + 4.0 * (v_des - v_cur);
                u_k = asin(max(-0.5, min(0.5, -a_des / 9.8))) - phi_x;
            end
        else
            x_mid = -0.0765;
            a_des = 3.2 * v_cur + 14.0 * (x_mid - x_cur) - 9.0 * v_cur;
            u_k = asin(max(-0.65, min(0.65, -a_des / 9.8))) - phi_x;
        end
        u_hist(end+1) = u_k; %#ok<AGROW>
        [st, obs_raw, info_] = monza_env_step(st, u_k, p_goal);
        s = info_.substeps_trace;
        for j = 2:numel(s.t)
            est = monza_state_estimator(s.pose_ref(j,:), s.vel_ref(j,:), 1, est);
        end
        est = monza_state_estimator(obs_raw.pose_ref, obs_raw.vel_ref, 1, est);
        tr_fast.t        = [tr_fast.t;        s.t];
        tr_fast.pose_ref = [tr_fast.pose_ref; s.pose_ref];
        tr_fast.vel_ref  = [tr_fast.vel_ref;  s.vel_ref];
        tr_fast.piso     = [tr_fast.piso;     s.piso];
        tr_fast.cont     = [tr_fast.cont;     s.cont];
        if info_.terminated, break; end
    end

    % Run the exact same u_hist on shared/sim_fixed/TFM_SIMULACI_N1_fixed.slx
    plant_mdl = 'TFM_SIMULACI_N1_fixed';
    t_in = (0:numel(u_hist)-1)' * 0.33;
    ds = Simulink.SimulationData.Dataset;
    ds = ds.addElement(timeseries(ones(size(t_in)), t_in), 'DIFICULTAD');
    ds = ds.addElement(timeseries(u_hist(:), t_in), 'U');

    simIn = Simulink.SimulationInput(plant_mdl);
    simIn = simIn.setVariable('Ts', Ts);
    simIn = simIn.setExternalInput(ds);
    simIn = simIn.setModelParameter( ...
        'StartTime', '0', ...
        'StopTime', num2str(info_.sim_time + Ts, '%.6f'), ...
        'SolverType', 'Fixed-step', ...
        'Solver', 'FixedStepDiscrete', ...
        'FixedStep', '0.033', ...
        'SaveTime', 'on', ...
        'SaveOutput', 'on', ...
        'SaveFormat', 'Dataset', ...
        'ReturnWorkspaceOutputs', 'on');
    out = sim(simIn);
    if bdIsLoaded(plant_mdl), close_system(plant_mdl, 0); end

    t_slx = out.tout(:);
    pr_slx = squeeze(out.yout.getElement(2).Values.Data);
    if size(pr_slx, 2) ~= 2, pr_slx = pr_slx.'; end

    N_cmp = min(numel(tr_fast.t), size(pr_slx, 1));
    tt    = tr_fast.t(1:N_cmp);
    err_x = tr_fast.pose_ref(1:N_cmp, 1) - pr_slx(1:N_cmp, 1);
    err_y = tr_fast.pose_ref(1:N_cmp, 2) - pr_slx(1:N_cmp, 2);
    fprintf('       Full 1->7 sim_fixed match: N_fast=%d, N_slx=%d, N_cmp=%d, reason=%s, T=%.2f s\n', ...
        numel(tr_fast.t), size(pr_slx, 1), N_cmp, info_.reason, info_.sim_time);
    fprintf('       max|err_x| = %.3e m (RMSE %.3e m) | max|err_y| = %.3e m (RMSE %.3e m)\n', ...
        max(abs(err_x)), sqrt(mean(err_x.^2)), max(abs(err_y)), sqrt(mean(err_y.^2)));

    % Panel 3: simulink_match vs physics_exact (kappa = 1.0 and 1.5) from validate_sim.m Test 2
    u_seq = [-0.25, -0.25, -0.15, 0.25, 0.25, 0.20, -0.25, -0.25, -0.20, 0.25, 0.25, 0.20];
    pm_for = monza_default_params(1, 'simulink_match');
    pm_for.fix_piso67_bugs = false;
    tr_m  = rollout_open_loop(u_seq, pm_for);
    pe10  = monza_default_params(1, 'physics_exact'); pe10.roll_inertia_factor = 1.0;
    tr_10 = rollout_open_loop(u_seq, pe10);
    pe15  = monza_default_params(1, 'physics_exact'); pe15.roll_inertia_factor = 1.5;
    tr_15 = rollout_open_loop(u_seq, pe15);
    N_ex  = min([numel(tr_m.t), numel(tr_10.t), numel(tr_15.t)]);
    fprintf('       Test 2 max|x_ex - x_sim|: kappa=1.0 -> %.4f m | kappa=1.5 -> %.4f m (N_ex=%d)\n', ...
        max(abs(tr_10.pose_ref(1:N_ex,1) - tr_m.pose_ref(1:N_ex,1))), ...
        max(abs(tr_15.pose_ref(1:N_ex,1) - tr_m.pose_ref(1:N_ex,1))), N_ex);

    % Panel 4: anti-cheating state estimator over FULL 1->7 trajectory
    [piso_clean, cad_clean] = run_estimator_trace(tr_fast, 1, 0.0);
    rng(42);
    [piso_noisy, cad_noisy] = run_estimator_trace(tr_fast, 1, 0.002);
    on_track = (tr_fast.cont == 0 | tr_fast.cont == 2 | tr_fast.cont == 100);
    true_cad = (tr_fast.cont == 1);
    acc_p_clean = 100 * mean(piso_clean(on_track) == tr_fast.piso(on_track));
    acc_c_clean = 100 * mean(cad_clean == true_cad);
    acc_p_noisy = 100 * mean(piso_noisy(on_track) == tr_fast.piso(on_track));
    acc_c_noisy = 100 * mean(cad_noisy == true_cad);
    fprintf('       Full 1->7 Estimator: Clean piso=%.1f%%, in_caduta=%.1f%% | OOD 2mm piso=%.1f%%, in_caduta=%.1f%%\n', ...
        acc_p_clean, acc_c_clean, acc_p_noisy, acc_c_noisy);

    fig = new_light_fig([80 70 1280 860]);

    subplot(2, 2, 1);
    plot(t_slx(1:N_cmp), pr_slx(1:N_cmp, 1), 'k-', 'LineWidth', 2.2); hold on;
    plot(tt, tr_fast.pose_ref(1:N_cmp, 1), 'r--', 'LineWidth', 1.4);
    grid on; xlabel('Time [s]'); ylabel('x_{ref} [m]');
    title(sprintf('Full 1\\rightarrow7 Match x(t) — max |err| = %.2e m (N=%d)', max(abs(err_x)), N_cmp));
    legend('TFM\_SIMULACI\_N1\_fixed.slx', 'monza\_env\_step (simulink\_match)', 'Location', 'best');

    subplot(2, 2, 2);
    plot(t_slx(1:N_cmp), pr_slx(1:N_cmp, 2), 'k-', 'LineWidth', 2.2); hold on;
    plot(tt, tr_fast.pose_ref(1:N_cmp, 2), 'r--', 'LineWidth', 1.4);
    grid on; xlabel('Time [s]'); ylabel('y_{ref} [m]');
    title(sprintf('Full 1\\rightarrow7 Match y(t) — max |err| = %.2e m', max(abs(err_y))));
    legend('TFM\_SIMULACI\_N1\_fixed.slx', 'monza\_env\_step (simulink\_match)', 'Location', 'best');

    subplot(2, 2, 3);
    plot(tr_m.t(1:N_ex), tr_m.pose_ref(1:N_ex, 1), 'k-', 'LineWidth', 1.8); hold on;
    plot(tr_10.t(1:N_ex), tr_10.pose_ref(1:N_ex, 1), 'b--', 'LineWidth', 1.5);
    plot(tr_15.t(1:N_ex), tr_15.pose_ref(1:N_ex, 1), 'm:', 'LineWidth', 2.0);
    grid on; xlabel('Time [s]'); ylabel('x_{ref} [m]');
    title('Model Discrepancy: simulink\_match vs. physics\_exact');
    legend('simulink\_match', 'physics\_exact (\kappa = 1.0)', 'physics\_exact (\kappa = 1.5)', 'Location', 'best');

    subplot(2, 2, 4);
    stairs(tr_fast.t, tr_fast.piso, 'k-', 'LineWidth', 2.2); hold on;
    stairs(tr_fast.t, piso_clean, 'Color', [0.10 0.65 0.25], 'LineStyle', '--', 'LineWidth', 1.5);
    stairs(tr_fast.t, piso_noisy, 'r:', 'LineWidth', 1.5);
    ylim([0.5 7.5]); xlim([0 max(tr_fast.t)]);
    yticks(1:7); grid on; xlabel('Time [s]'); ylabel('Track index (piso)');
    title(sprintf('State Estimator 1\\rightarrow7 (Clean %.1f%%, OOD 2 mm %.1f%%)', acc_p_clean, acc_p_noisy));
    legend('True (internal)', 'Estimated (clean)', 'Estimated (OOD 2 mm)', 'Location', 'northwest');

    sgtitle('Fast Simulator & Anti-Cheating State Estimator Validation (Diff. 1)', 'FontWeight', 'bold');
    save_and_close(fig, out_png);
end

function tr = rollout_open_loop(u_seq, params)
    [st, ~] = monza_reset(params);
    tr.t = []; tr.pose_ref = [];
    for k = 1:numel(u_seq)
        [st, ~, info_] = monza_env_step(st, u_seq(k), params);
        if ~isempty(info_.substeps_trace)
            tr.t        = [tr.t;        info_.substeps_trace.t];
            tr.pose_ref = [tr.pose_ref; info_.substeps_trace.pose_ref];
        end
        if info_.terminated, break; end
    end
end

function [piso_est, cad_est] = run_estimator_trace(tr, dif, noise_std)
    N = numel(tr.t);
    piso_est = zeros(N, 1);
    cad_est  = false(N, 1);
    est = [];
    for k = 1:N
        pr = tr.pose_ref(k, :) + noise_std * randn(1, 2);
        vr = tr.vel_ref(k, :);
        est = monza_state_estimator(pr, vr, dif, est);
        piso_est(k) = est.piso;
        cad_est(k)  = est.in_caduta;
    end
end

%% =========================================================================
%  FIGURE 3 — nonlinear_analysis.png (Panel 4 ylim [0, 22])
%  =========================================================================
function gen_nonlinear_analysis(out_png)
    fprintf('[3/10] Nonlinear analysis (ylim [0, 22] in Panel 4)...\n');
    cfg = pietro_controller_params();
    g = cfg.g; gam = cfg.gamma;

    J0 = [0, 1; 1.08 * g, -gam];
    [V_eig, D_eig] = eig(J0);
    [lam, ord] = sort(diag(D_eig), 'descend');
    V_eig = V_eig(:, ord);

    w = logspace(-1, 1.3, 1500);
    Ts_u = cfg.Ts_u;
    G_zoh  = (1 - exp(-1j * w * Ts_u)) ./ (1j * w * Ts_u);
    G_loop = (1 ./ (1j * w + cfg.k_s)) .* G_zoh;
    idx_cross = find(imag(G_loop(1:end-1)) < 0 & imag(G_loop(2:end)) >= 0, 1, 'first');
    if isempty(idx_cross)
        [~, idx_cross] = min(abs(angle(G_loop) + pi));
    end
    re_pi     = real(G_loop(idx_cross));
    crit_qsmc = -cfg.Phi / cfg.K_rob;
    N_crit    = 1 / abs(re_pi);

    fig = new_light_fig([60 60 1360 880]);

    % Panel 1: Phase portrait
    subplot(2, 2, 1); hold on; grid on;
    [Xg, Vg] = meshgrid(linspace(-0.22, 0.22, 19), linspace(-0.6, 0.6, 19));
    dX = Vg;
    dV = -g * sin(atan(-1.08 * Xg)) - gam * Vg;
    mag = sqrt(dX.^2 + dV.^2) + 1e-6;
    quiver(Xg, Vg, dX./mag, dV./mag, 0.55, 'Color', [0.65 0.65 0.65]);

    f_ol = @(t, z) [z(2); -g * sin(atan(-1.08 * z(1))) - gam * z(2)];
    ics = [-0.15 0.45; -0.15 0.25; -0.15 0.05; 0.15 -0.45; 0.15 -0.25; 0.15 -0.05; -0.04 0.0; 0.04 0.0];
    for i = 1:size(ics, 1)
        [~, Z] = ode45(f_ol, [0 1.2], ics(i, :)');
        mask = abs(Z(:,1)) <= 0.22 & abs(Z(:,2)) <= 0.62;
        h_nl = plot(Z(mask, 1), Z(mask, 2), 'b-', 'LineWidth', 1.3);
        if i > 1, set(h_nl, 'HandleVisibility', 'off'); end
    end
    s_vec = linspace(-0.18, 0.18, 50);
    plot(s_vec * V_eig(1,1), s_vec * V_eig(2,1), 'r--', 'LineWidth', 2.0);
    plot(s_vec * V_eig(1,2), s_vec * V_eig(2,2), 'Color', [0.10 0.65 0.25], 'LineStyle', '--', 'LineWidth', 2.0);
    plot(0, 0, 'ko', 'MarkerSize', 8, 'MarkerFaceColor', [0.98 0.85 0.15]);
    xlim([-0.22 0.22]); ylim([-0.6 0.6]);
    xlabel('Position x [m]'); ylabel('Velocity v [m/s]');
    title('1) Open-Loop Phase Portrait (u = 0): Saddle & Hartman–Grobman');
    legend('Vector field', 'Nonlinear trajectories', ...
        sprintf('Unstable eig. (\\lambda_1 = %+.2f)', lam(1)), ...
        sprintf('Stable eig. (\\lambda_2 = %+.2f)', lam(2)), ...
        'Saddle (0, 0)', 'Location', 'southeast');

    % Panel 2: Potential energy & Bendixson-Dulac
    subplot(2, 2, 2); hold on; grid on;
    x_pot = linspace(-0.21, 0.21, 200);
    U_pot = -(g / 1.08) * (sqrt(1 + (1.08 * x_pot).^2) - 1);
    plot(x_pot, U_pot, 'k-', 'LineWidth', 2.2);
    xline(0, 'r:', 'LineWidth', 1.5);
    xlabel('Position x [m]'); ylabel('Potential energy U(x) [J/kg]');
    title('2) Potential U(x) (Max at x = 0) & div(f) = -3.19 s^{-1} < 0');
    text(-0.19, -0.055, {'Bendixson–Dulac Criterion:', ...
        sprintf('div(f) = -c_v/M = -%.4f s^{-1} < 0', gam), ...
        '\Rightarrow No open-loop limit cycles'}, ...
        'BackgroundColor', 'w', 'EdgeColor', 'k', 'FontSize', 9.5);

    % Panel 3: Describing Function Nyquist
    subplot(2, 2, 3); hold on; grid on;
    plot(real(G_loop), imag(G_loop), 'b-', 'LineWidth', 2.0);
    plot(real(G_loop), -imag(G_loop), 'b:', 'LineWidth', 1.0);
    plot([-0.8, 0], [0, 0], 'r--', 'LineWidth', 2.4);
    plot([-0.8, crit_qsmc], [0, 0], 'Color', [0.10 0.68 0.28], 'LineWidth', 4.5);
    plot(re_pi, 0, 'ro', 'MarkerSize', 8, 'MarkerFaceColor', 'r');
    plot(crit_qsmc, 0, 's', 'Color', [0.10 0.68 0.28], 'MarkerSize', 9, 'MarkerFaceColor', [0.10 0.68 0.28]);
    xlim([-0.75 0.70]); ylim([-0.55 0.55]);
    xlabel('Re'); ylabel('Im');
    title('3) Describing Function: ZOH Nyquist Locus vs. -1/N(A)');
    legend('G_s(j\omega)\cdotZOH(j\omega)', 'Conjugate branch', ...
        '-1/N(A) ideal SMC (\Phi = 0, intersects)', ...
        '-1/N(A) Quasi-SMC (\Phi = 0.25, separated)', ...
        'Crossing G(j\omega_\pi)', 'Endpoint -\Phi/K_{rob}', 'Location', 'southwest');

    % Panel 4: N(A) with ylim([0, 22]) so N_crit = 18.31 IS CLEARLY VISIBLE
    subplot(2, 2, 4); hold on; grid on;
    A = linspace(0.03, 1.0, 400);
    N_sign = 4 * cfg.K_rob ./ (pi * A);
    N_sat  = zeros(size(A));
    for i = 1:numel(A)
        if A(i) <= cfg.Phi
            N_sat(i) = cfg.K_rob / cfg.Phi;
        else
            r = cfg.Phi / A(i);
            N_sat(i) = (2 * cfg.K_rob / (pi * cfg.Phi)) * (asin(r) + r * sqrt(1 - r^2));
        end
    end
    plot(A, N_sign, 'r--', 'LineWidth', 1.9);
    plot(A, N_sat,  'Color', [0.10 0.68 0.28], 'LineWidth', 2.4);
    yline(N_crit, 'b:', 'LineWidth', 2.0);
    text(0.62, N_crit + 0.85, sprintf('N_{crit} = %.2f s^{-1}', N_crit), ...
        'Color', 'b', 'FontWeight', 'bold', 'FontSize', 9);
    ylim([0, 22]);
    xlim([0, 1.0]);
    xlabel('Oscillation amplitude A on surface s [m/s]');
    ylabel('Equivalent gain N(A) [s^{-1}]');
    title('4) Describing Function N(A): Chattering Suppression (\Phi = 0.25)');
    legend('Ideal SMC: 4K_{rob}/(\pi A) \rightarrow \infty', ...
        'Quasi-SMC: sat(s/\Phi) (bounded at K_{rob}/\Phi = 2.20)', ...
        sprintf('ZOH instability threshold: 1/|Re(G(j\\omega_\\pi))| = %.2f', N_crit), ...
        'Location', 'northeast');

    sgtitle('Nonlinear Dynamical Analysis of the Monza Track Dynamics', 'FontWeight', 'bold');
    save_and_close(fig, out_png);
end

%% =========================================================================
%  FIGURE 4 — level0_single_track.png (English, CLF, kappa = 1.5)
%  =========================================================================
function gen_level0_single_track(out_png)
    fprintf('[4/10] Level-0 single-track CLF + Quasi-SMC verification...\n');
    cfg_fcl  = pietro_controller_params(0.0);
    cfg_qsmc = pietro_controller_params();
    cfg_smc  = cfg_qsmc; cfg_smc.Phi = 0.0;

    ref_saddle = @(t) struct('mode', 'pos', 'x_ref', 0.0, 'v_ref', 0.0, 'a_ref', 0.0);
    p_nom = monza_default_params(3, 'simulink_match');

    res_s_fcl  = run_l0_sim(p_nom, ref_saddle, cfg_fcl,  5.0);
    res_s_qsmc = run_l0_sim(p_nom, ref_saddle, cfg_qsmc, 5.0);
    res_s_smc  = run_l0_sim(p_nom, ref_saddle, cfg_smc,  5.0);

    ref_steps = @(t) make_l0_step_ref(t);
    res_t_fcl  = run_l0_sim(p_nom, ref_steps, cfg_fcl,  7.5);
    res_t_qsmc = run_l0_sim(p_nom, ref_steps, cfg_qsmc, 7.5);
    rmse_t_fcl  = sqrt(mean((res_t_fcl.x  - res_t_fcl.x_ref).^2));
    rmse_t_qsmc = sqrt(mean((res_t_qsmc.x - res_t_qsmc.x_ref).^2));

    p_k15 = monza_default_params(3, 'physics_exact');
    p_k15.roll_inertia_factor = 1.5;
    res_k15_fcl  = run_l0_sim(p_k15, ref_saddle, cfg_fcl,  5.0);
    res_k15_qsmc = run_l0_sim(p_k15, ref_saddle, cfg_qsmc, 5.0);

    fig = new_light_fig([80 80 1320 860]);

    subplot(2, 2, 1);
    plot(res_s_fcl.t,  res_s_fcl.x,  'b-',  'LineWidth', 1.8); hold on;
    plot(res_s_qsmc.t, res_s_qsmc.x, 'r-',  'LineWidth', 1.8);
    plot(res_s_smc.t,  res_s_smc.x,  'k--', 'LineWidth', 1.2);
    yline(0, 'Color', [0.10 0.65 0.25], 'LineStyle', ':', 'LineWidth', 1.5);
    grid on; xlabel('Time [s]'); ylabel('Position x [m]');
    title('L0.1: Saddle Stabilization at x_{ref} = 0');
    legend('Pure CLF (K_{rob} = 0)', 'CLF + Quasi-SMC (K_{rob} = 0.55)', ...
        'Ideal SMC (\Phi = 0, chattering)', 'x_{ref} = 0', 'Location', 'southeast');

    subplot(2, 2, 2);
    stairs(res_s_fcl.t_u,  res_s_fcl.u_cmd,  'b-',  'LineWidth', 1.6); hold on;
    stairs(res_s_qsmc.t_u, res_s_qsmc.u_cmd, 'r-',  'LineWidth', 1.6);
    stairs(res_s_smc.t_u,  res_s_smc.u_cmd,  'k--', 'LineWidth', 1.1);
    yline( cfg_qsmc.u_max, 'm:', 'LineWidth', 1.1);
    yline(-cfg_qsmc.u_max, 'm:', 'LineWidth', 1.1);
    grid on; xlabel('Time [s]'); ylabel('Command u [rad]');
    title('L0.1: ZOH Control Input (0.33 s) — Boundary-Layer Effect');
    legend('Pure CLF', 'CLF + Quasi-SMC', 'Ideal SMC (\Phi = 0)', '\pm\pi/4 bounds', 'Location', 'northeast');

    subplot(2, 2, 3);
    plot(res_t_qsmc.t, res_t_qsmc.x_ref, 'k--', 'LineWidth', 1.5); hold on;
    plot(res_t_fcl.t,  res_t_fcl.x,      'b-',  'LineWidth', 1.6);
    plot(res_t_qsmc.t, res_t_qsmc.x,     'r-',  'LineWidth', 1.8);
    grid on; xlabel('Time [s]'); ylabel('Position x [m]');
    title(sprintf('L0.2: Multi-Setpoint Tracking (RMSE: CLF %.4f m, QSMC %.4f m)', rmse_t_fcl, rmse_t_qsmc));
    legend('x_{ref}(t)', 'Pure CLF (K_{rob} = 0)', 'CLF + Quasi-SMC (K_{rob} = 0.55)', 'Location', 'southwest');

    subplot(2, 2, 4);
    plot(res_k15_fcl.t,  res_k15_fcl.x,  'b-', 'LineWidth', 1.8); hold on;
    plot(res_k15_qsmc.t, res_k15_qsmc.x, 'r-', 'LineWidth', 1.8);
    yline(0, 'Color', [0.10 0.65 0.25], 'LineStyle', ':', 'LineWidth', 1.5);
    grid on; xlabel('Time [s]'); ylabel('Position x [m]');
    title('L0.4: OOD Stabilization on physics\_exact (\kappa = 1.5, rolling disk)');
    legend('Pure CLF (K_{rob} = 0)', 'CLF + Quasi-SMC (K_{rob} = 0.55)', 'x_{ref} = 0', 'Location', 'southeast');

    sgtitle('Level-0 Single-Track Validation: CLF / Artstein + Discrete Quasi-SMC', 'FontWeight', 'bold');
    save_and_close(fig, out_png);
end

function ref = make_l0_step_ref(t)
    if t < 2.5
        xr = -0.05;
    elseif t < 5.0
        xr = +0.06;
    else
        xr = -0.02;
    end
    ref = struct('mode', 'pos', 'x_ref', xr, 'v_ref', 0.0, 'a_ref', 0.0);
end

function res = run_l0_sim(params, ref_fn, cfg, t_end)
    params.max_time = max(params.max_time, t_end + 1.0);
    [st, obs] = monza_reset(params);
    n_ctrl = ceil(t_end / params.dt_ctrl);
    t_all = []; x_all = []; xref_all = [];
    t_u = zeros(n_ctrl, 1); u_cmd = zeros(n_ctrl, 1);
    k_exec = 0;
    for k = 1:n_ctrl
        tk = st.sim_time;
        ref = ref_fn(tk);
        uk = fcl_qsmc_law(obs.pose_ref(1), obs.vel_ref(1), ref, cfg);
        k_exec = k; t_u(k) = tk; u_cmd(k) = uk;
        [st, obs, info_] = monza_env_step(st, uk, params);
        tr = info_.substeps_trace;
        if ~isempty(tr)
            t_all    = [t_all;    tr.t]; %#ok<AGROW>
            x_all    = [x_all;    tr.pose_ref(:, 1)]; %#ok<AGROW>
            xref_all = [xref_all; repmat(ref.x_ref, numel(tr.t), 1)]; %#ok<AGROW>
        end
        if info_.terminated, break; end
    end
    res.t = t_all; res.x = x_all; res.x_ref = xref_all;
    res.t_u = t_u(1:k_exec); res.u_cmd = u_cmd(1:k_exec);
end

%% =========================================================================
%  FIGURE 5 — simulink_closed_loop.png (CLF + Quasi-SMC, English)
%  =========================================================================
function gen_simulink_closed_loop(bench, out_png)
    fprintf('[5/10] Simulink closed-loop 2D trajectories (CLF + Quasi-SMC)...\n');
    fig = new_light_fig([60 60 1380 860]);
    for dif = 1:4
        r = bench.slx(2, dif); % CLF + Quasi-SMC
        p_d = monza_default_params(dif, 'simulink_match');
        B = p_d.track_bounds;

        subplot(2, 2, dif); hold on; grid on;
        for k = 1:7
            xk = linspace(B.x_left(k), B.x_right(k), 50);
            yk = -0.54 * xk.^2 + p_d.h_tracks(k);
            if k == 7
                plot(xk, yk, 'Color', [0.10 0.72 0.25], 'LineWidth', 3.2);
            else
                plot(xk, yk, 'k-', 'LineWidth', 1.6);
            end
        end
        plot(r.x, r.y, 'r-', 'LineWidth', 1.5);
        plot(r.x(end), r.y(end), 'bo', 'MarkerSize', 7, 'MarkerFaceColor', 'b');
        xlim([-0.23 0.23]); ylim([-0.20 0.14]);
        xlabel('x_{ref} [m]'); ylabel('y_{ref} [m]');
        title(sprintf('Simulink (sim\\_fixed) Diff. %d: %s | T = %.2f s | max|u| = %.1f^\\circ', ...
            dif, r.status, r.T_tot, rad2deg(r.max_u)));
    end
    sgtitle('Closed-Loop Simulink Trajectories — CLF + Quasi-SMC (TFM\_SIMULACI\_N1\_fixed.slx)', 'FontWeight', 'bold');
    save_and_close(fig, out_png);
end

%% =========================================================================
%  FIGURE 6 — rl_training_curves.png (NEW: 1908 episodes, curriculum bands)
%  =========================================================================
function gen_rl_training_curves(th_path, out_png)
    fprintf('[6/10] RL SAC curriculum training curves (NEW)...\n');
    s = load(th_path, 'history');
    hist = s.history;

    ep_all  = [];
    avg_all = [];
    bounds  = zeros(numel(hist), 2);
    cur = 0;
    total_s = 0.0;
    for i = 1:numel(hist)
        er = hist(i).episode_reward(:);
        ar = hist(i).average_reward(:);
        bounds(i, :) = [cur + 1, cur + numel(er)];
        ep_all  = [ep_all;  er]; %#ok<AGROW>
        avg_all = [avg_all; ar]; %#ok<AGROW>
        cur = cur + numel(er);
        total_s = total_s + hist(i).elapsed_s;
    end
    ep_idx = (1:cur)';

    labels = { ...
        'S1: D1 (500 ep)', ...
        'S2', ...
        'S3: D1–3 + DR (653 ep)', ...
        'S3r', ...
        'S4: D1–4 0 ms (187 ep)', ...
        'S4 Opt.2: 0/33 ms (300 + 157 ep)'};
    band_ranges = [ ...
        bounds(1, 1), bounds(1, 2); ...
        bounds(2, 1), bounds(2, 2); ...
        bounds(3, 1), bounds(3, 2); ...
        bounds(4, 1), bounds(4, 2); ...
        bounds(5, 1), bounds(5, 2); ...
        bounds(6, 1), bounds(7, 2)];
    band_colors = [ ...
        0.92 0.95 1.00; ...
        0.94 0.99 0.94; ...
        1.00 0.96 0.90; ...
        0.98 0.93 0.98; ...
        0.93 0.97 0.97; ...
        1.00 0.92 0.92];

    fig = new_light_fig([80 80 1320 520]);
    ax = axes(fig); hold(ax, 'on'); grid(ax, 'on');
    y_lo = -95; y_hi = 395;

    for b = 1:size(band_ranges, 1)
        x0 = band_ranges(b, 1) - 0.5;
        x1 = band_ranges(b, 2) + 0.5;
        patch(ax, [x0 x1 x1 x0], [y_lo y_lo y_hi y_hi], band_colors(b, :), ...
            'EdgeColor', 'none', 'HandleVisibility', 'off');
        if b > 1
            xline(ax, x0, '--', 'Color', [0.45 0.45 0.45], 'LineWidth', 1.0, 'HandleVisibility', 'off');
        end
    end
    % Also mark polish start inside Opt.2 (between Run 6 and Run 7)
    xline(ax, bounds(7, 1) - 0.5, ':', 'Color', [0.65 0.30 0.30], 'LineWidth', 1.1, 'HandleVisibility', 'off');

    % Raw episode rewards (semi-transparent)
    plot(ax, ep_idx, ep_all, '.', 'Color', [0.35 0.52 0.78], 'MarkerSize', 4.0);
    % Trailing 50-episode moving average across the full curriculum
    ma50 = movmean(ep_all, [49 0]);
    plot(ax, ep_idx, ma50, '-', 'Color', [0.85 0.33 0.10], 'LineWidth', 2.2);
    % Reported per-stage average_reward (dashed dark blue)
    plot(ax, ep_idx, avg_all, '--', 'Color', [0.05 0.25 0.55], 'LineWidth', 1.3);
    % Stop threshold reference (290-295 for S3-S4)
    yline(ax, 290, 'Color', [0.10 0.60 0.25], 'LineStyle', '-.', 'LineWidth', 1.4);

    for b = 1:size(band_ranges, 1)
        xc = 0.5 * (band_ranges(b, 1) + band_ranges(b, 2));
        yt = 376;
        if b == 2 || b == 4
            yt = 352; % stagger narrow bands to prevent label overlap
        end
        text(ax, xc, yt, labels{b}, 'HorizontalAlignment', 'center', ...
            'VerticalAlignment', 'middle', 'FontSize', 8.5, 'FontWeight', 'bold', ...
            'Color', [0.20 0.20 0.20]);
    end
    text(ax, bounds(7, 1) + 4, 344, 'polish', 'FontSize', 7.5, ...
        'Color', [0.55 0.15 0.15], 'HorizontalAlignment', 'left');

    xlim(ax, [1, cur]);
    ylim(ax, [y_lo, y_hi]);
    xlabel(ax, 'Cumulative training episode');
    ylabel(ax, 'Episode return (Reward v2)');
    title(ax, sprintf('SAC Curriculum Learning Curves (%d Total Episodes, %.1f min on CPU)', cur, total_s / 60), ...
        'FontWeight', 'bold');
    legend(ax, {'Episode reward', '50-ep moving avg (continuous)', 'Stage moving avg (reset per run)', ...
        'Stage 4 stop threshold (290)'}, 'Location', 'southeast');

    save_and_close(fig, out_png);
    fprintf('       Total episodes = %d, elapsed = %.1f min\n', cur, total_s / 60);
end

%% =========================================================================
%  FIGURE 7 — nominal_all_diffs.png (RL SAC nominal, English, white bg)
%  =========================================================================
function gen_nominal_all_diffs(bench, out_png)
    fprintf('[7/10] RL SAC nominal rollouts (Diff. 1..4)...\n');
    u_max = pi / 4;
    dt_u  = 0.33;
    fig = new_light_fig([80 80 1350 820]);

    for d = 1:4
        r = bench.nom(3, d);
        subplot(2, 4, d);
        yyaxis left;
        plot(r.t_sub, r.x_sub, '-', 'Color', [0.12 0.38 0.78], 'LineWidth', 1.6);
        ylabel('x_{ref} [m]'); ylim([-0.22 0.22]);
        yyaxis right;
        stairs(r.t_sub, r.p_sub, '--', 'Color', [0.85 0.30 0.12], 'LineWidth', 1.3);
        ylim([0.5 7.5]); yticks(1:7); ylabel('Track');
        grid on; xlabel('t [s]');
        title(sprintf('Diff. %d: %s (%.2f s)', d, upper(r.reason), r.T_tot));

        subplot(2, 4, 4 + d);
        t_u = (0:numel(r.u_hist)-1) * dt_u;
        stairs(t_u, rad2deg(r.u_hist), 'k-', 'LineWidth', 1.5); hold on;
        yline( rad2deg(u_max), 'r:', 'LineWidth', 1.1);
        yline(-rad2deg(u_max), 'r:', 'LineWidth', 1.1);
        ylim([-50 50]); grid on; xlabel('t [s]'); ylabel('u_k [deg]');
        title(sprintf('max = %.1f^\\circ, RMS = %.1f^\\circ', rad2deg(r.max_u), rad2deg(r.rms_u)));
    end
    sgtitle('Exported SAC Policy (monza\_sac\_weights.mat) — Nominal Rollouts Across Diff. 1–4', 'FontWeight', 'bold');
    save_and_close(fig, out_png);
end

%% =========================================================================
%  FIGURE 8 — benchmark_nominal_compare.png (English, CLF)
%  =========================================================================
function gen_benchmark_nominal_compare(bench, out_png)
    fprintf('[8/10] Benchmark nominal 0 ms comparison...\n');
    fig = new_light_fig([80 80 1280 780]);

    T_mat = zeros(4, 3); Umax = zeros(4, 3); Urms = zeros(4, 3);
    TV_mat = zeros(4, 3); succ_m = false(4, 3);
    for d = 1:4
        for c = 1:3
            r = bench.nom(c, d);
            T_mat(d, c)  = r.T_tot;
            Umax(d, c)   = rad2deg(r.max_u);
            Urms(d, c)   = rad2deg(r.rms_u);
            TV_mat(d, c) = r.tv_rate;
            succ_m(d, c) = r.success;
        end
    end

    names_en = {'Pure CLF (K_{rob} = 0)', 'CLF + Quasi-SMC', 'RL SAC (128\times128)'};
    cols = [0.55 0.58 0.65; 0.16 0.48 0.78; 0.85 0.37 0.14];
    panels = {T_mat,  'Completion Time T_{tot} [s]'; ...
              Umax,   'Peak Tilt max|u| [deg]'; ...
              Urms,   'RMS Effort RMS(u) [deg]'; ...
              TV_mat, 'Control Variation Rate TV_{rate} [rad/s]'};

    for p_i = 1:4
        subplot(2, 2, p_i);
        b = bar(1:4, panels{p_i, 1}, 'grouped');
        for c = 1:3
            b(c).FaceColor = cols(c, :);
        end
        grid on; xticks(1:4);
        xticklabels({'Diff. 1', 'Diff. 2', 'Diff. 3', 'Diff. 4'});
        title(panels{p_i, 2});
        if p_i == 1
            for d = 1:4
                for c = 1:3
                    if ~succ_m(d, c)
                        text(b(c).XEndPoints(d), T_mat(d, c) + 0.45, 'FAIL', ...
                            'HorizontalAlignment', 'center', 'FontSize', 7.5, ...
                            'Color', [0.75 0.10 0.10], 'FontWeight', 'bold');
                    end
                end
            end
            ylim([0, max(T_mat(:)) * 1.18]);
            legend(names_en, 'Location', 'northwest');
        end
    end
    sgtitle('Nominal Benchmark (0 ms) — Pure CLF vs. CLF + Quasi-SMC vs. RL SAC', 'FontWeight', 'bold');
    save_and_close(fig, out_png);
end

%% =========================================================================
%  FIGURE 9 — benchmark_ood_compare.png (256-level smooth cmap, kappa, CLF)
%  =========================================================================
function gen_benchmark_ood_compare(bench, out_png)
    fprintf('[9/10] Benchmark OOD & physics_exact heatmap (smooth 256-level cmap)...\n');
    n_sc = size(bench.ood_specs, 1);
    y_lbls = { ...
        'c_v -30%', ...
        'c_v +30%', ...
        'V_0 -20%', ...
        'V_0 +20%', ...
        'Noise 2 mm (10 seeds)', ...
        'Delay 33 ms (act.)', ...
        'Delay 66 ms (act.)', ...
        'EL RK4 (\kappa = 1.0)', ...
        'EL RK4 (\kappa = 1.5)'};
    names_en = {'Pure CLF (K_{rob} = 0)', 'CLF + Quasi-SMC', 'RL SAC (128\times128)'};

    % Smooth 256-level colormap: red -> orange -> yellow -> light green -> green
    anchors_x = [0.00, 0.33, 0.60, 0.85, 1.00];
    anchors_c = [ ...
        0.88 0.30 0.30; ...
        0.95 0.58 0.25; ...
        0.96 0.84 0.35; ...
        0.58 0.82 0.45; ...
        0.24 0.72 0.38];
    xq = linspace(0, 1, 256)';
    cmap = interp1(anchors_x, anchors_c, xq, 'linear');

    fig = new_light_fig([60 70 1440 650]);
    for c = 1:3
        subplot(1, 3, c);
        mat_r = bench.ood_rate(:, :, c);
        mat_t = bench.ood_time(:, :, c);
        imagesc(mat_r * 100, [0 100]);
        colormap(gca, cmap);
        xticks(1:4); xticklabels({'D1', 'D2', 'D3', 'D4'});
        yticks(1:n_sc);
        if c == 1
            yticklabels(y_lbls);
        else
            yticklabels({});
        end

        n_full    = sum(mat_r == 1.0, 'all');
        mean_rate = 100 * mean(mat_r, 'all');
        title(sprintf('%s\nFull-pass: %d/36 | Mean: %.1f%%', names_en{c}, n_full, mean_rate));

        for i = 1:n_sc
            for j = 1:4
                if mat_r(i, j) > 0
                    txt = sprintf('%.0f%%\n(%.2f s)', 100 * mat_r(i, j), mat_t(i, j));
                else
                    txt = 'FAIL';
                end
                text(j, i, txt, 'HorizontalAlignment', 'center', ...
                    'VerticalAlignment', 'middle', 'FontSize', 8, 'FontWeight', 'bold', 'Color', 'k');
            end
        end
    end
    cb = colorbar('Position', [0.925 0.13 0.015 0.72]);
    cb.Label.String = 'Success Rate [%]';
    sgtitle('Zero-Shot OOD & Exact-Physics Robustness (No Retuning / No Retraining)', 'FontWeight', 'bold');
    save_and_close(fig, out_png);
end

%% =========================================================================
%  FIGURE 10 — benchmark_simulink_compare.png (English, CLF + Quasi-SMC)
%  =========================================================================
function gen_benchmark_simulink_compare(bench, out_png)
    fprintf('[10/10] Benchmark Simulink closed-loop comparison...\n');
    fig = new_light_fig([60 70 1420 760]);

    col_q = [0.16 0.48 0.78];
    col_r = [0.85 0.37 0.14];

    for d = 1:4
        rq = bench.slx(2, d);
        rr = bench.slx(3, d);

        subplot(2, 4, d);
        plot(rq.t, rq.x, '-', 'Color', col_q, 'LineWidth', 1.6); hold on;
        plot(rr.t, rr.x, '--', 'Color', col_r, 'LineWidth', 1.6);
        grid on; xlabel('t [s]'); ylabel('x_{ref} [m]');
        ylim([-0.23 0.23]);
        title(sprintf('D%d: CLF+QSMC %.2f s vs. RL %.2f s', d, rq.T_tot, rr.T_tot));
        if d == 1
            legend({'CLF + Quasi-SMC', 'RL SAC'}, 'Location', 'northeast');
        end

        subplot(2, 4, 4 + d);
        stairs(rq.t_u, rad2deg(rq.u_zoh), '-', 'Color', col_q, 'LineWidth', 1.5); hold on;
        stairs(rr.t_u, rad2deg(rr.u_zoh), '--', 'Color', col_r, 'LineWidth', 1.5);
        yline( 45, 'r:'); yline(-45, 'r:');
        grid on; xlabel('t [s]'); ylabel('u_k [deg]');
        ylim([-48 48]);
        title(sprintf('RMS: %.1f^\\circ vs. %.1f^\\circ', rad2deg(rq.rms_u), rad2deg(rr.rms_u)));
    end
    sgtitle('Closed-Loop Simulink (shared/sim\_fixed, Unit Delay 0.033 s) — CLF + Quasi-SMC vs. RL SAC', 'FontWeight', 'bold');
    save_and_close(fig, out_png);
end
