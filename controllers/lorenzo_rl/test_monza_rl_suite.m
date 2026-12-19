function results = test_monza_rl_suite()
% TEST_MONZA_RL_SUITE Suite completa di validazione Fase 4 per il SAC di Lorenzo.
%
% Valuta i pesi congelati (models/monza_sac_weights.mat) senza alcun
% riaddestramento rispetto alle metriche condivise di INTERFACES.md:
%   1) Nominale su monza_env_step ('simulink_match', fix_piso67_bugs = true)
%      per tutte le difficolta' Diff. 1..4 (Success, T_tot, max|u|, RMS, jitter).
%   2) Generalizzazione strutturale su 'physics_exact' (Eulero-Lagrange + RK4):
%      - alpha = 1.0 (punto materiale scorrevole)
%      - alpha = 1.5 (disco pieno che rotola senza strisciare)
%   3) Stress test OOD (senza retraining, tutti fuori dal range DR di training):
%      - c_v -30% / +30%  (DR era +/-15%)
%      - V_0 -20% / +20%  (DR era +/-10%)
%      - Rumore gaussiano 2 mm su Pose Referencial (DR era 1 mm, 10 seed/diff)
%      - Ritardo 1 campione = 33 ms in attuazione/retroazione (mai visto in DR)
%   4) Sim-to-Sim Transfer Gap contro official_sim/TFM_SIMULACI_N1.slx
%      (modalita' forense fix_piso67_bugs = false per confronto 1:1 campione-campione).
%
% Output salvati in controllers/lorenzo_rl/results/:
%   - phase4_suite_results.mat
%   - nominal_all_diffs.png
%   - ood_robustness_summary.png

    this_dir  = fileparts(mfilename('fullpath'));
    repo_root = fileparts(fileparts(this_dir));
    addpath(fullfile(repo_root, 'shared'), this_dir);

    res_dir = fullfile(this_dir, 'results');
    if ~exist(res_dir, 'dir'), mkdir(res_dir); end

    w_path = fullfile(this_dir, 'models', 'monza_sac_weights.mat');
    s = load(w_path, 'weights');
    weights = s.weights;
    cfg = weights.cfg;

    fprintf('=========================================================================\n');
    fprintf(' SUITE DI VALIDAZIONE FASE 4 — CONTROLLORE RL SAC (LORENZO)\n');
    fprintf(' Pesi: %s\n', w_path);
    fprintf('=========================================================================\n\n');

    %% -------------------------------------------------------------------------
    %  TEST 1: NOMINALE (simulink_match, fix_piso67_bugs = true, Diff. 1..4)
    %  -------------------------------------------------------------------------
    fprintf('--- [TEST 1] NOMINALE (monza_env_step: simulink_match, fix_piso67_bugs=true) ---\n');
    nom = struct([]);
    for dif = 1:4
        p = make_eval_params(dif, 'simulink_match', cfg);
        r = rollout_policy(p, weights, cfg, 42 + dif);
        nom = [nom, r]; %#ok<AGROW>
        fprintf('  Diff. %d | success=%d (%-7s) | max_piso=%d | T_tot=%5.2fs | max|u|=%.3f (%.1f deg) | RMS=%.3f | jitter=%6.2f | TV_rate=%.2f rad/s\n', ...
            dif, r.success, r.reason, r.max_piso, r.T_tot, r.max_u, rad2deg(r.max_u), r.rms_u, r.jitter, r.tv_rate);
    end
    fprintf('\n');

    %% -------------------------------------------------------------------------
    %  TEST 2: MODELLO FISICO COMPLETO (physics_exact: alpha=1.0 e alpha=1.5)
    %  -------------------------------------------------------------------------
    fprintf('--- [TEST 2] DISALLINEAMENTO STRUTTURALE (physics_exact: Eulero-Lagrange + RK4) ---\n');
    phys_10 = struct([]);
    phys_15 = struct([]);
    for dif = 1:4
        p10 = make_eval_params(dif, 'physics_exact', cfg);
        p10.roll_inertia_factor = 1.0;
        r10 = rollout_policy(p10, weights, cfg, 142 + dif);
        phys_10 = [phys_10, r10]; %#ok<AGROW>

        p15 = make_eval_params(dif, 'physics_exact', cfg);
        p15.roll_inertia_factor = 1.5;
        r15 = rollout_policy(p15, weights, cfg, 242 + dif);
        phys_15 = [phys_15, r15]; %#ok<AGROW>

        fprintf('  Diff. %d | alpha=1.0: success=%d (%-7s, piso=%d, T=%5.2fs) | alpha=1.5: success=%d (%-7s, piso=%d, T=%5.2fs)\n', ...
            dif, r10.success, r10.reason, r10.max_piso, r10.T_tot, ...
                 r15.success, r15.reason, r15.max_piso, r15.T_tot);
    end
    fprintf('\n');

    %% -------------------------------------------------------------------------
    %  TEST 3: STRESS TEST OOD (senza retraining, fuori dal range DR)
    %  -------------------------------------------------------------------------
    fprintf('--- [TEST 3] ROBUSTEZZA OOD (senza retraining, fuori dal range DR) ---\n');
    ood_specs = {
        'cv_m30',   'c_v -30%',       struct('c_v_scale', 0.70),  1;
        'cv_p30',   'c_v +30%',       struct('c_v_scale', 1.30),  1;
        'v0_m20',   'V_0 -20%',       struct('v0_scale',  0.80),  1;
        'v0_p20',   'V_0 +20%',       struct('v0_scale',  1.20),  1;
        'noise2mm', 'Noise 2 mm',     struct('noise_std', 0.002), 10;
        'delay1',   'Delay 33 ms',    struct('delay_steps', 1),   1;
        'delay2',   'Delay 66 ms',    struct('delay_steps', 2),   1;
    };

    n_scen = size(ood_specs, 1);
    ood_rate   = zeros(n_scen, 4); % tasso di successo [0..1]
    ood_time   = nan(n_scen, 4);   % tempo medio sui successi [s]
    ood_detail = struct();

    for sc = 1:n_scen
        key     = ood_specs{sc, 1};
        label   = ood_specs{sc, 2};
        ov      = ood_specs{sc, 3};
        n_seeds = ood_specs{sc, 4};

        fprintf('  %-12s |', label);
        for dif = 1:4
            succ_vec = false(1, n_seeds);
            t_vec    = nan(1, n_seeds);
            piso_vec = zeros(1, n_seeds);
            for sd = 1:n_seeds
                p = make_eval_params(dif, 'simulink_match', cfg);
                fnames = fieldnames(ov);
                for fi = 1:numel(fnames)
                    p.(fnames{fi}) = ov.(fnames{fi});
                end
                % Seed condivisi con Pietro per Noise 2 mm: rng(1000*dif + sd, 'twister')
                if strcmp(key, 'noise2mm')
                    run_seed = 1000 * dif + sd;
                else
                    run_seed = 1000 * sc + 100 * dif + sd;
                end
                r = rollout_policy(p, weights, cfg, run_seed);
                succ_vec(sd) = r.success;
                piso_vec(sd) = r.max_piso;
                if r.success
                    t_vec(sd) = r.T_tot;
                end
            end
            rate = mean(succ_vec);
            ood_rate(sc, dif) = rate;
            if any(succ_vec)
                ood_time(sc, dif) = mean(t_vec(succ_vec));
            end
            ood_detail.(key)(dif).success_rate = rate;
            ood_detail.(key)(dif).mean_T_succ  = ood_time(sc, dif);
            ood_detail.(key)(dif).min_piso     = min(piso_vec);

            if n_seeds == 1
                if rate == 1
                    fprintf(' D%d: OK (%4.2fs) |', dif, ood_time(sc, dif));
                else
                    fprintf(' D%d: FAIL (p%d) |', dif, piso_vec(1));
                end
            else
                fprintf(' D%d: %3.0f%% (%4.2fs)|', dif, 100 * rate, ood_time(sc, dif));
            end
        end
        fprintf('\n');
    end
    fprintf('\n');

    %% -------------------------------------------------------------------------
    %  TEST 4: SIM-TO-SIM TRANSFER GAP (monza_env_step forense vs TFM_SIMULACI_N1)
    %  -------------------------------------------------------------------------
    fprintf('--- [TEST 4] SIM-TO-SIM TRANSFER GAP (vs official_sim/TFM_SIMULACI_N1.slx) ---\n');
    fprintf('  Nota (INTERFACES.md): in TFM_SIMULACI_N1.slx (read-only) i bug di solver.m (R2025b)\n');
    fprintf('  e case 7 restano attivi; confrontiamo 1:1 con fix_piso67_bugs = false.\n');
    sim2sim = struct([]);
    for dif = 1:4
        p_for = make_eval_params(dif, 'simulink_match', cfg);
        p_for.fix_piso67_bugs = false;
        r_for = rollout_policy(p_for, weights, cfg, 500 + dif);

        % Ricostruisce profilo temporale u(t) a 3 Hz da inviare a sim_official_monza
        n_u = numel(r_for.u_hist);
        t_u = (0:n_u-1)' * cfg.sac.sample_time;
        u_vec = r_for.u_hist(:);
        t_stop = max(0.33, r_for.T_tot + 0.033);

        off = sim_official_monza(dif, t_u, u_vec, t_stop);

        % Allinea campioni comuni
        n_cmp = min(numel(r_for.t_sub), numel(off.t));
        err_x   = max(abs(r_for.x_sub(1:n_cmp) - off.pose_ref(1:n_cmp, 1)));
        err_y   = max(abs(r_for.y_sub(1:n_cmp) - off.pose_ref(1:n_cmp, 2)));
        err_dxt = max(abs(r_for.dxt_sub(1:n_cmp) - off.vel_ref(1:n_cmp, 1)));

        sim2sim(dif).dificultad  = dif;
        sim2sim(dif).n_samples   = n_cmp;
        sim2sim(dif).t_end_fast  = r_for.T_tot;
        sim2sim(dif).t_end_off   = off.t(end);
        sim2sim(dif).max_err_x   = err_x;
        sim2sim(dif).max_err_y   = err_y;
        sim2sim(dif).max_err_dxt = err_dxt;

        fprintf('  Diff. %d | campioni=%3d | T_fast=%.2fs vs T_off=%.2fs | max|ex|=%.2e m | max|ey|=%.2e m | max|edxt|=%.2e m/s\n', ...
            dif, n_cmp, r_for.T_tot, off.t(end), err_x, err_y, err_dxt);
    end
    fprintf('\n');

    %% -------------------------------------------------------------------------
    %  SALVATAGGIO DATI E FIGURE PER LA MEMORIA
    %  -------------------------------------------------------------------------
    plot_nominal_all_diffs(nom, cfg, fullfile(res_dir, 'nominal_all_diffs.png'));
    plot_ood_summary(ood_specs, ood_rate, ood_time, phys_10, phys_15, ...
        fullfile(res_dir, 'ood_robustness_summary.png'));

    results.nominal  = nom;
    results.phys_10  = phys_10;
    results.phys_15  = phys_15;
    results.ood_specs = ood_specs;
    results.ood_rate  = ood_rate;
    results.ood_time  = ood_time;
    results.ood_detail = ood_detail;
    results.sim2sim  = sim2sim;

    out_mat = fullfile(res_dir, 'phase4_suite_results.mat');
    save(out_mat, 'results');
    fprintf('Risultati salvati in: %s\n', out_mat);
end

%% =========================================================================
%  HELPER: PARAMETRI VALUTAZIONE & ROLLOUT DETERMINISTICO
%  =========================================================================
function p = make_eval_params(dif, mode, cfg)
    p = monza_default_params(dif, mode);
    p.u_max = cfg.u_max;
    if isfield(cfg.env, 'eval_max_time')
        p.max_time = cfg.env.eval_max_time;
    else
        p.max_time = 20.0;
    end
end

function r = rollout_policy(params, weights, cfg, seed)
    rng(seed, 'twister');
    dif = params.dificultad;
    if isfield(cfg.env, 'eval_max_steps')
        max_steps = cfg.env.eval_max_steps;
    else
        max_steps = 61;
    end

    [st, obs_raw] = monza_reset(params);
    p_ref_init = obs_raw.pose_ref;
    if params.noise_std > 0
        p_ref_init = p_ref_init + params.noise_std * randn(1, 2);
    end
    est = monza_state_estimator(p_ref_init, obs_raw.vel_ref, dif, []);

    u_prev  = 0.0;
    u_hist  = [];
    t_sub   = [];
    x_sub   = [];
    y_sub   = [];
    dxt_sub = [];
    p_sub   = [];

    obs_curr_pose = p_ref_init;
    obs_curr_vel  = obs_raw.vel_ref;

    for k = 1:max_steps
        u_k = monza_rl_controller(obs_curr_pose, obs_curr_vel, dif, est, u_prev, weights);
        u_hist(end+1) = u_k; %#ok<AGROW>

        [st, obs_raw, info] = monza_env_step(st, u_k, params);

        if ~isempty(info.substeps_trace) && ~isempty(info.substeps_trace.t)
            tr = info.substeps_trace;
            for j = 2:numel(tr.t)
                pr = tr.pose_ref(j, :);
                if params.noise_std > 0
                    pr = pr + params.noise_std * randn(1, 2);
                end
                est = monza_state_estimator(pr, tr.vel_ref(j, :), dif, est);
            end
            t_sub   = [t_sub;   tr.t(:)]; %#ok<AGROW>
            x_sub   = [x_sub;   tr.pose_ref(:, 1)]; %#ok<AGROW>
            y_sub   = [y_sub;   tr.pose_ref(:, 2)]; %#ok<AGROW>
            dxt_sub = [dxt_sub; tr.vel_ref(:, 1)]; %#ok<AGROW>
            p_sub   = [p_sub;   tr.piso(:)]; %#ok<AGROW>
        end
        est = monza_state_estimator(obs_raw.pose_ref, obs_raw.vel_ref, dif, est);
        obs_curr_pose = obs_raw.pose_ref;
        obs_curr_vel  = obs_raw.vel_ref;
        u_prev = u_k;

        if info.terminated
            break;
        end
    end

    r.dificultad = dif;
    r.success    = info.success;
    r.reason     = info.reason;
    r.max_piso   = max([p_sub; st.piso]);
    r.T_tot      = info.sim_time;
    r.max_u      = max(abs(u_hist));
    r.rms_u      = sqrt(mean(u_hist.^2));
    if numel(u_hist) > 1
        tv_sum    = sum(abs(diff(u_hist)));
        r.jitter  = tv_sum / params.Ts;                    % Metrica 3 INTERFACES.md [rad/s]
        r.tv_rate = tv_sum / max(info.sim_time, params.Ts); % Variazione media al secondo [rad/s]
    else
        r.jitter  = 0.0;
        r.tv_rate = 0.0;
    end
    r.u_hist  = u_hist;
    r.t_sub   = t_sub;
    r.x_sub   = x_sub;
    r.y_sub   = y_sub;
    r.dxt_sub = dxt_sub;
    r.p_sub   = p_sub;
end

%% =========================================================================
%  FIGURE DIAGNOSTICHE PER LA MEMORIA
%  =========================================================================
function plot_nominal_all_diffs(nom, cfg, out_png)
    fig = figure('Visible', 'off', 'Position', [80 80 1350 860]);
    for d = 1:4
        r = nom(d);
        % Riga superiore: traiettoria x(t) e piano
        subplot(2, 4, d);
        yyaxis left;
        plot(r.t_sub, r.x_sub, 'b-', 'LineWidth', 1.5);
        ylabel('x_{ref} [m]'); ylim([-0.22 0.22]);
        yyaxis right;
        stairs(r.t_sub, r.p_sub, 'r--', 'LineWidth', 1.3);
        ylim([0.5 7.5]); ylabel('Piano');
        grid on; xlabel('t [s]');
        title(sprintf('Diff. %d: %s (%.2fs)', d, r.reason, r.T_tot));

        % Riga inferiore: comando u_k [deg] a 3 Hz
        subplot(2, 4, 4 + d);
        t_u = (0:numel(r.u_hist)-1) * cfg.sac.sample_time;
        stairs(t_u, rad2deg(r.u_hist), 'k-', 'LineWidth', 1.5); hold on;
        yline(rad2deg(cfg.u_max),  'r:');
        yline(-rad2deg(cfg.u_max), 'r:');
        ylim([-50 50]); grid on; xlabel('t [s]'); ylabel('u_k [deg]');
        title(sprintf('max=%.1f^\\circ, RMS=%.1f^\\circ', rad2deg(r.max_u), rad2deg(r.rms_u)));
    end
    sgtitle('Policy SAC Esportata — Prestazioni Nominali su Difficolta'' 1..4 (simulink\_match)');
    saveas(fig, out_png);
    close(fig);
    fprintf('Figura nominale salvata in: %s\n', out_png);
end

function plot_ood_summary(ood_specs, ood_rate, ood_time, phys_10, phys_15, out_png)
    labels = [ood_specs(:, 2); {'EL RK4 (\alpha=1.0)'; 'EL RK4 (\alpha=1.5)'}];
    mat_rate = [ood_rate; double([phys_10.success]); double([phys_15.success])];
    mat_time = [ood_time; [phys_10.T_tot]; [phys_15.T_tot]];
    mat_time(mat_rate == 0) = NaN;

    fig = figure('Visible', 'off', 'Position', [100 100 900 540]);
    imagesc(mat_rate * 100, [0 100]);
    colormap([0.88 0.30 0.30; 0.95 0.78 0.30; 0.25 0.72 0.38]);
    cb = colorbar; cb.Label.String = 'Success Rate [%]';
    xticks(1:4); xticklabels({'Diff. 1', 'Diff. 2', 'Diff. 3', 'Diff. 4'});
    yticks(1:numel(labels)); yticklabels(labels);
    title('Robustezza OOD & Modello Fisico Esatto (zero retraining)');
    xlabel('Livello di Difficolta''');

    for i = 1:size(mat_rate, 1)
        for j = 1:4
            if mat_rate(i, j) > 0
                txt = sprintf('%.0f%%\n(%.2fs)', mat_rate(i, j) * 100, mat_time(i, j));
            else
                txt = 'FAIL';
            end
            text(j, i, txt, 'HorizontalAlignment', 'center', ...
                'VerticalAlignment', 'middle', 'FontWeight', 'bold', 'Color', 'k', 'FontSize', 9);
        end
    end
    saveas(fig, out_png);
    close(fig);
    fprintf('Figura OOD salvata in: %s\n', out_png);
end
