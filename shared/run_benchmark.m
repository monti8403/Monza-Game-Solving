function bench = run_benchmark()
% RUN_BENCHMARK Benchmark congiunto di Fase 4 per i controllori Monza.
%
% Confronta in modo 100% equo (stesse metriche di INTERFACES.md, stessi seed
% di rumore, stessa pianta shared/sim_fixed/TFM_SIMULACI_N1_fixed.slx e
% stesso Unit Delay causale da 0.033 s in Simulink) i 3 controllori:
%   1) FCL puro (K_rob = 0.0)           — baseline model-based di Pietro
%   2) FCL + Quasi-SMC (K_rob = 0.55)   — controllore robusto di Pietro
%   3) RL SAC [128, 128]                — controllore model-agnostic di Lorenzo
%
% Sezioni eseguite:
%   - Blocco 1: Nominale 0 ms su shared/monza_env_step.m (Diff. 1..4)
%   - Blocco 2: Matrice OOD & physics_exact (9 scenari x 4 diff = 36 celle,
%               con 10 seed condivisi 1000*dif + s per Noise 2 mm)
%   - Blocco 3: Simulink anello chiuso su shared/sim_fixed/TFM_SIMULACI_N1_fixed.slx
%
% Salva in shared/results/:
%   - benchmark_results.mat
%   - benchmark_summary.md
%   - benchmark_nominal_compare.png
%   - benchmark_ood_compare.png
%   - benchmark_simulink_compare.png

    shared_dir = fileparts(mfilename('fullpath'));
    repo_root  = fileparts(shared_dir);
    off_dir    = fullfile(repo_root, 'official_sim');
    simfix_dir = fullfile(shared_dir, 'sim_fixed');
    pietro_dir = fullfile(repo_root, 'controllers', 'pietro_fcl');
    lorenz_dir = fullfile(repo_root, 'controllers', 'lorenzo_rl');
    res_dir    = fullfile(shared_dir, 'results');
    if ~exist(res_dir, 'dir'), mkdir(res_dir); end

    addpath(off_dir, shared_dir, simfix_dir, pietro_dir, lorenz_dir);

    cfg_fcl  = pietro_controller_params(0.0);
    cfg_qsmc = pietro_controller_params();
    w_s      = load(fullfile(lorenz_dir, 'models', 'monza_sac_weights.mat'), 'weights');
    rl_w     = w_s.weights;

    ctrl_specs = {
        'fcl',  'FCL puro (K=0)',   @(pr, vr, dif, est, cst) pietro_step_wrap(pr, vr, dif, est, cst, cfg_fcl);
        'qsmc', 'FCL + Quasi-SMC',  @(pr, vr, dif, est, cst) pietro_step_wrap(pr, vr, dif, est, cst, cfg_qsmc);
        'rl',   'RL SAC (128x128)', @(pr, vr, dif, est, cst) rl_step_wrap(pr, vr, dif, est, cst, rl_w);
    };
    n_ctrl = size(ctrl_specs, 1);

    fprintf('=====================================================================================\n');
    fprintf(' BENCHMARK CONGIUNTO FASE 4 — FCL PURO vs FCL+QUASI-SMC vs RL SAC\n');
    fprintf('=====================================================================================\n\n');

    %% =========================================================================
    %  BLOCCO 1 — NOMINALE 0 ms (monza_env_step: simulink_match, fix_piso67_bugs=true)
    %  =========================================================================
    fprintf('--- [BLOCCO 1] PRESTAZIONI NOMINALI 0 ms (shared/monza_env_step.m, Diff. 1..4) ---\n');
    fprintf('  Diff | Controllore       | Esito    | P_max | T_tot  | max|u| [deg] | RMS [deg] | Jitter | TV_rate\n');
    fprintf('  %s\n', repmat('-', 1, 98));

    nom = repmat(struct(), n_ctrl, 4);
    for dif = 1:4
        p = monza_default_params(dif, 'simulink_match');
        p.u_max    = pi / 4;
        p.max_time = 20.0;
        for c = 1:n_ctrl
            r = rollout_controller(p, ctrl_specs{c, 3}, 42 + dif);
            if c == 1 && dif == 1
                nom = repmat(r, n_ctrl, 4);
            end
            nom(c, dif) = r;
            tag = upper(r.reason);
            if ~r.success, tag = sprintf('%s@P%d', tag, r.end_piso); end
            fprintf('   D%d  | %-17s | %-8s |   %d   | %5.2fs |    %5.1f     |   %5.1f   | %6.1f | %5.2f\n', ...
                dif, ctrl_specs{c, 2}, tag, r.max_piso, r.T_tot, ...
                rad2deg(r.max_u), rad2deg(r.rms_u), r.jitter, r.tv_rate);
        end
    end
    fprintf('\n');

    %% =========================================================================
    %  BLOCCO 2 — MATRICE UNIFICATA OOD & PHYSICS_EXACT (9 scenari x 4 diff)
    %  =========================================================================
    fprintf('--- [BLOCCO 2] ROBUSTEZZA OOD & DISALLINEAMENTO STRUTTURALE (zero ritaratura) ---\n');
    ood_specs = {
        'cv_m30',   'c_v -30%',             'simulink_match', struct('c_v_scale', 0.70),           1;
        'cv_p30',   'c_v +30%',             'simulink_match', struct('c_v_scale', 1.30),           1;
        'v0_m20',   'V_0 -20%',             'simulink_match', struct('v0_scale',  0.80),           1;
        'v0_p20',   'V_0 +20%',             'simulink_match', struct('v0_scale',  1.20),           1;
        'noise2mm', 'Noise 2 mm (10 seed)', 'simulink_match', struct('noise_std', 0.002),          10;
        'delay1',   'Delay 33 ms (att.)',   'simulink_match', struct('delay_steps', 1),            1;
        'delay2',   'Delay 66 ms (att.)',   'simulink_match', struct('delay_steps', 2),            1;
        'el_10',    'EL RK4 (alpha=1.0)',   'physics_exact',  struct('roll_inertia_factor', 1.0),  1;
        'el_15',    'EL RK4 (alpha=1.5)',   'physics_exact',  struct('roll_inertia_factor', 1.5),  1;
    };
    n_sc = size(ood_specs, 1);

    ood_rate = zeros(n_sc, 4, n_ctrl);
    ood_time = nan(n_sc, 4, n_ctrl);

    for sc = 1:n_sc
        key     = ood_specs{sc, 1};
        label   = ood_specs{sc, 2};
        mode_sc = ood_specs{sc, 3};
        ov      = ood_specs{sc, 4};
        n_seeds = ood_specs{sc, 5};

        fprintf('  Scenario: %-22s\n', label);
        for c = 1:n_ctrl
            fprintf('    %-17s |', ctrl_specs{c, 2});
            for dif = 1:4
                succ_vec = false(1, n_seeds);
                t_vec    = nan(1, n_seeds);
                p_vec    = zeros(1, n_seeds);
                for sd = 1:n_seeds
                    p = monza_default_params(dif, mode_sc);
                    p.u_max    = pi / 4;
                    p.max_time = 20.0;
                    fn = fieldnames(ov);
                    for fi = 1:numel(fn)
                        p.(fn{fi}) = ov.(fn{fi});
                    end
                    if strcmp(key, 'noise2mm')
                        seed_run = 1000 * dif + sd;
                    else
                        seed_run = 100 * sc + 10 * dif + sd;
                    end
                    r = rollout_controller(p, ctrl_specs{c, 3}, seed_run);
                    succ_vec(sd) = r.success;
                    p_vec(sd)    = r.end_piso;
                    if r.success
                        t_vec(sd) = r.T_tot;
                    end
                end
                rate = mean(succ_vec);
                ood_rate(sc, dif, c) = rate;
                if any(succ_vec)
                    ood_time(sc, dif, c) = mean(t_vec(succ_vec));
                end
                if n_seeds == 1
                    if rate == 1
                        fprintf(' D%d: OK (%4.2fs) |', dif, ood_time(sc, dif, c));
                    else
                        fprintf(' D%d: FAIL(p%d) |', dif, p_vec(1));
                    end
                else
                    fprintf(' D%d: %3.0f%%(%4.2fs)|', dif, 100 * rate, ood_time(sc, dif, c));
                end
            end
            fprintf('\n');
        end
    end
    fprintf('\n');

    %% =========================================================================
    %  BLOCCO 3 — SIMULINK ANELLO CHIUSO (shared/sim_fixed, Unit Delay 0.033 s)
    %  =========================================================================
    fprintf('--- [BLOCCO 3] SIMULINK ANELLO CHIUSO (shared/sim_fixed/TFM_SIMULACI_N1_fixed.slx) ---\n');
    fprintf('  Diff | Controllore       | Esito   | T_tot  | x_end   | max|u| [deg] | RMS [deg] | Jitter | TV_rate\n');
    fprintf('  %s\n', repmat('-', 1, 98));

    prev_cfg  = Simulink.fileGenControl('getConfig');
    cache_dir = fullfile(tempdir, 'monza_shared_benchmark_cache');
    if ~exist(cache_dir, 'dir'), mkdir(cache_dir); end
    Simulink.fileGenControl('set', ...
        'CacheFolder', cache_dir, ...
        'CodeGenFolder', cache_dir, ...
        'createDir', true);
    w_state = warning('off', 'all');

    mdl_fcl = 'Monza_fcl_simulink';
    mdl_rl  = 'Monza_rl_simulink_fixed';
    cleanup_slx = onCleanup(@() restore_simulink(prev_cfg, w_state, {mdl_fcl, mdl_rl})); %#ok<NASGU>

    load_system(fullfile(pietro_dir, [mdl_fcl '.slx']));
    load_system(fullfile(lorenz_dir, [mdl_rl  '.slx']));

    slx = repmat(struct(), n_ctrl, 4);
    for dif = 1:4
        r_f0 = run_pietro_slx(mdl_fcl, dif, 0.0, 0.033);
        r_fq = run_pietro_slx(mdl_fcl, dif, cfg_qsmc.K_rob, 0.033);
        r_rl = run_lorenzo_slx(mdl_rl, dif, 0.033);

        if dif == 1
            slx = repmat(r_f0, n_ctrl, 4);
        end
        slx(1, dif) = r_f0;
        slx(2, dif) = r_fq;
        slx(3, dif) = r_rl;

        for c = 1:n_ctrl
            rs = slx(c, dif);
            fprintf('   D%d  | %-17s | %-7s | %5.2fs | %+.4f |    %5.1f     |   %5.1f   | %6.1f | %5.2f\n', ...
                dif, ctrl_specs{c, 2}, rs.status, rs.T_tot, rs.x_end, ...
                rad2deg(rs.max_u), rad2deg(rs.rms_u), rs.jitter, rs.tv_rate);
        end
    end
    fprintf('\n');

    %% =========================================================================
    %  SALVATAGGIO RISULTATI, TABELLA MARKDOWN E 3 FIGURE COMPARATIVE
    %  =========================================================================
    bench.ctrl_names = ctrl_specs(:, 2);
    bench.nom        = nom;
    bench.ood_specs  = ood_specs;
    bench.ood_rate   = ood_rate;
    bench.ood_time   = ood_time;
    bench.slx        = slx;

    save(fullfile(res_dir, 'benchmark_results.mat'), 'bench');
    write_markdown_summary(fullfile(res_dir, 'benchmark_summary.md'), bench);

    plot_nominal_compare(bench, fullfile(res_dir, 'benchmark_nominal_compare.png'));
    plot_ood_compare(bench, fullfile(res_dir, 'benchmark_ood_compare.png'));
    plot_simulink_compare(bench, fullfile(res_dir, 'benchmark_simulink_compare.png'));

    fprintf('Benchmark completato! Output salvati in: %s\n', res_dir);
end

%% =========================================================================
%  WRAPPER CONTROLLORI & ROLLOUT UNIFICATO
%  =========================================================================
function [u_k, ctrl_state] = pietro_step_wrap(pr, vr, dif, est, ctrl_state, cfg)
    [u_k, ctrl_state, ~] = pietro_controller_step(pr, vr, dif, est, ctrl_state, cfg);
end

function [u_k, ctrl_state] = rl_step_wrap(pr, vr, dif, est, ctrl_state, weights)
    if isempty(ctrl_state)
        ctrl_state = struct('u_prev', 0.0);
    end
    u_k = monza_rl_controller(pr, vr, dif, est, ctrl_state.u_prev, weights);
    ctrl_state.u_prev = u_k;
end

function r = rollout_controller(params, step_fn, seed)
    rng(seed, 'twister');
    dif = params.dificultad;
    [st, obs_raw] = monza_reset(params);

    p_init = obs_raw.pose_ref;
    if params.noise_std > 0
        p_init = p_init + params.noise_std * randn(1, 2);
    end
    est = monza_state_estimator(p_init, obs_raw.vel_ref, dif, []);

    obs_pose   = p_init;
    obs_vel    = obs_raw.vel_ref;
    ctrl_state = [];
    max_steps  = ceil(params.max_time / params.dt_ctrl) + 2;

    u_hist = [];
    t_sub  = [];
    x_sub  = [];
    p_sub  = [];

    for k = 1:max_steps
        [u_k, ctrl_state] = step_fn(obs_pose, obs_vel, dif, est, ctrl_state);
        u_hist(end+1) = u_k; %#ok<AGROW>

        [st, obs_raw, info_] = monza_env_step(st, u_k, params);
        tr = info_.substeps_trace;

        if ~isempty(tr) && ~isempty(tr.t)
            for j = 2:numel(tr.t)
                pr_j = tr.pose_ref(j, :);
                if params.noise_std > 0
                    pr_j = pr_j + params.noise_std * randn(1, 2);
                end
                est = monza_state_estimator(pr_j, tr.vel_ref(j, :), dif, est);
            end
            t_sub = [t_sub; tr.t(:)]; %#ok<AGROW>
            x_sub = [x_sub; tr.pose_ref(:, 1)]; %#ok<AGROW>
            p_sub = [p_sub; tr.piso(:)]; %#ok<AGROW>
        end
        est      = monza_state_estimator(obs_raw.pose_ref, obs_raw.vel_ref, dif, est);
        obs_pose = obs_raw.pose_ref;
        obs_vel  = obs_raw.vel_ref;

        if info_.terminated
            break;
        end
    end

    r.dificultad = dif;
    r.success    = info_.success;
    r.reason     = info_.reason;
    r.max_piso   = max([p_sub; st.piso]);
    r.end_piso   = st.piso;
    r.T_tot      = info_.sim_time;
    r.max_u      = max(abs(u_hist));
    r.rms_u      = sqrt(mean(u_hist.^2));
    if numel(u_hist) > 1
        tv        = sum(abs(diff(u_hist)));
        r.jitter  = tv / params.Ts;
        r.tv_rate = tv / max(params.dt_ctrl, info_.sim_time);
    else
        r.jitter  = 0.0;
        r.tv_rate = 0.0;
    end
    r.u_hist = u_hist(:);
    r.t_sub  = t_sub;
    r.x_sub  = x_sub;
    r.p_sub  = p_sub;
end

%% =========================================================================
%  HELPER SIMULINK ANELLO CHIUSO (shared/sim_fixed)
%  =========================================================================
function r = run_pietro_slx(model_name, dif, K_rob_val, Ts)
    simIn = Simulink.SimulationInput(model_name);
    simIn = simIn.setVariable('Ts', Ts);
    simIn = simIn.setVariable('dif', double(dif));
    simIn = simIn.setVariable('K_rob', double(K_rob_val));
    simIn = simIn.setModelParameter('StopTime', '20');

    out  = sim(simIn);
    yout = out.yout;
    sig_ref = yout.getElement(2).Values;
    sig_u   = yout.getElement(4).Values;
    sig_p   = yout.getElement(5).Values;

    t_s = sig_ref.Time(:);
    pr  = squeeze(sig_ref.Data); if size(pr, 2) ~= 2, pr = pr.'; end
    u_s = squeeze(sig_u.Data);   u_s = u_s(:);
    p_s = squeeze(sig_p.Data);   p_s = p_s(:);

    r = build_slx_record(dif, t_s, pr, u_s, p_s, Ts);
end

function r = run_lorenzo_slx(model_name, dif, Ts)
    simIn = Simulink.SimulationInput(model_name);
    simIn = simIn.setVariable('Ts', Ts);
    simIn = simIn.setVariable('RL_DIFICULTAD', double(dif));
    simIn = simIn.setVariable('RL_NOISE_STD',  0.0);
    simIn = simIn.setVariable('RL_DELAY_ON',   0.0);
    simIn = simIn.setModelParameter('StopTime', '20');
    clear monza_rl_simulink_step;

    out = sim(simIn);
    t_s = out.tout(:);
    pr  = out.sim_pose_ref; if size(pr, 2) ~= 2, pr = pr.'; end
    u_s = out.sim_u(:);

    % Ricava il piano raggiunto geometricamente da [x, y]
    h_tracks = [0.1143, 0.0686, 0.0229, -0.0229, -0.0686, -0.1143, -0.1600];
    p_s = ones(size(t_s));
    for j = 1:numel(t_s)
        [~, p_s(j)] = min(abs(pr(j, 2) - (-0.54 * pr(j, 1)^2 + h_tracks)));
    end

    r = build_slx_record(dif, t_s, pr, u_s, p_s, Ts);
end

function r = build_slx_record(dif, t_s, pr, u_s, p_s, Ts)
    u_zoh = u_s(1:10:end);
    t_u   = (0:numel(u_zoh)-1)' * (10 * Ts);
    t_end = t_s(end);
    x_end = pr(end, 1);
    y_end = pr(end, 2);

    in_p7 = (y_end <= -0.155) && (x_end >= -0.12744 - 0.002) && (x_end <= -0.02554 + 0.002);
    if in_p7 && (t_end < 19.9)
        succ   = true;
        status = 'GOAL';
    elseif t_end >= 19.9
        succ   = false;
        status = 'TIMEOUT';
    else
        succ   = false;
        status = sprintf('CRASH@P%d', round(max(p_s)));
    end

    r.dificultad = dif;
    r.success    = succ;
    r.status     = status;
    r.T_tot      = t_end;
    r.x_end      = x_end;
    r.y_end      = y_end;
    r.max_u      = max(abs(u_zoh));
    r.rms_u      = sqrt(mean(u_zoh.^2));
    if numel(u_zoh) > 1
        tv        = sum(abs(diff(u_zoh)));
        r.jitter  = tv / Ts;
        r.tv_rate = tv / max(10 * Ts, t_end);
    else
        r.jitter  = 0.0;
        r.tv_rate = 0.0;
    end
    r.t     = t_s;
    r.x     = pr(:, 1);
    r.y     = pr(:, 2);
    r.t_u   = t_u;
    r.u_zoh = u_zoh;
end

function restore_simulink(prev_cfg, w_state, mdls)
    for i = 1:numel(mdls)
        if bdIsLoaded(mdls{i})
            close_system(mdls{i}, 0);
        end
    end
    warning(w_state);
    Simulink.fileGenControl('set', ...
        'CacheFolder', prev_cfg.CacheFolder, ...
        'CodeGenFolder', prev_cfg.CodeGenFolder);
end

%% =========================================================================
%  REPORT MARKDOWN & FIGURE COMPARATIVE PER LA MEMORIA
%  =========================================================================
function write_markdown_summary(out_md, bench)
    fid = fopen(out_md, 'w');
    cleanup_f = onCleanup(@() fclose(fid)); %#ok<NASGU>

    fprintf(fid, '# Benchmark Congiunto Fase 4 — FCL puro vs FCL+Quasi-SMC vs RL SAC\n\n');

    fprintf(fid, '## 1. Prestazioni Nominali `0 ms` (`shared/monza_env_step.m`, `fix_piso67_bugs = true`)\n\n');
    fprintf(fid, '| Diff. | Controllore | Esito | Max Piano | $T_{\\text{tot}}$ [s] | $\\max\\|u\\|$ [deg] | $\\text{RMS}(u)$ [deg] | Jitter [rad/s] | $\\text{TV}_{\\text{rate}}$ [rad/s] |\n');
    fprintf(fid, '| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |\n');
    for dif = 1:4
        for c = 1:3
            r = bench.nom(c, dif);
            tag = upper(r.reason);
            if ~r.success, tag = sprintf('%s@P%d', tag, r.end_piso); end
            fprintf(fid, '| D%d | %s | %s | %d | %.2f | %.1f | %.1f | %.2f | %.2f |\n', ...
                dif, bench.ctrl_names{c}, tag, r.max_piso, r.T_tot, ...
                rad2deg(r.max_u), rad2deg(r.rms_u), r.jitter, r.tv_rate);
        end
    end

    fprintf(fid, '\n## 2. Simulink Anello Chiuso (`shared/sim_fixed/TFM_SIMULACI_N1_fixed.slx`, `Unit Delay 0.033 s`)\n\n');
    fprintf(fid, '| Diff. | Controllore | Esito | $T_{\\text{tot}}$ [s] | $x_{\\text{end}}$ [m] | $\\max\\|u\\|$ [deg] | $\\text{RMS}(u)$ [deg] | Jitter [rad/s] | $\\text{TV}_{\\text{rate}}$ [rad/s] |\n');
    fprintf(fid, '| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |\n');
    for dif = 1:4
        for c = 1:3
            rs = bench.slx(c, dif);
            fprintf(fid, '| D%d | %s | %s | %.2f | %+.4f | %.1f | %.1f | %.2f | %.2f |\n', ...
                dif, bench.ctrl_names{c}, rs.status, rs.T_tot, rs.x_end, ...
                rad2deg(rs.max_u), rad2deg(rs.rms_u), rs.jitter, rs.tv_rate);
        end
    end

    fprintf(fid, '\n## 3. Matrice OOD & `physics_exact` (zero ritaratura / zero retraining)\n\n');
    fprintf(fid, '| Scenario | %s | %s | %s |\n', bench.ctrl_names{1}, bench.ctrl_names{2}, bench.ctrl_names{3});
    fprintf(fid, '| :--- | :---: | :---: | :---: |\n');
    n_sc = size(bench.ood_specs, 1);
    for sc = 1:n_sc
        fprintf(fid, '| %s |', bench.ood_specs{sc, 2});
        for c = 1:3
            rates = bench.ood_rate(sc, :, c);
            if bench.ood_specs{sc, 5} > 1
                fprintf(fid, ' %.1f%% (%d/40) |', 100 * mean(rates), round(sum(rates) * 10));
            else
                fprintf(fid, ' %d/4 |', sum(rates >= 1.0));
            end
        end
        fprintf(fid, '\n');
    end

    fprintf(fid, '| **Totale celle 100%% (su 36)** | **%d/36 (%.1f%%)** | **%d/36 (%.1f%%)** | **%d/36 (%.1f%%)** |\n', ...
        sum(bench.ood_rate(:,:,1) == 1.0, 'all'), 100 * mean(bench.ood_rate(:,:,1), 'all'), ...
        sum(bench.ood_rate(:,:,2) == 1.0, 'all'), 100 * mean(bench.ood_rate(:,:,2), 'all'), ...
        sum(bench.ood_rate(:,:,3) == 1.0, 'all'), 100 * mean(bench.ood_rate(:,:,3), 'all'));
end

function plot_nominal_compare(bench, out_png)
    fig = figure('Visible', 'off', 'Color', 'w', 'Position', [80 80 1280 780]);
    try fig.Theme = 'light'; catch, end

    T_mat   = zeros(4, 3);
    Umax    = zeros(4, 3);
    Urms    = zeros(4, 3);
    TV_mat  = zeros(4, 3);
    succ_m  = false(4, 3);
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

    cols = [0.55 0.58 0.65; 0.16 0.48 0.78; 0.85 0.37 0.14];
    panels = {T_mat, 'Tempo completamento T_{tot} [s]'; ...
              Umax,  'Sforzo di picco max|u| [deg]'; ...
              Urms,  'Sforzo RMS(u) [deg]'; ...
              TV_mat,'Variazione comando TV_{rate} [rad/s]'};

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
                        text(b(c).XEndPoints(d), T_mat(d, c) + 0.4, 'FAIL', ...
                            'HorizontalAlignment', 'center', 'FontSize', 7.5, ...
                            'Color', [0.75 0.1 0.1], 'FontWeight', 'bold');
                    end
                end
            end
            ylim([0, max(T_mat(:)) * 1.15]);
            legend(bench.ctrl_names, 'Location', 'northwest');
        end
    end
    sgtitle('Benchmark Nominale 0 ms — FCL puro vs FCL+Quasi-SMC vs RL SAC');
    exportgraphics(fig, out_png, 'Resolution', 150, 'BackgroundColor', 'white');
    close(fig);
end

function plot_ood_compare(bench, out_png)
    n_sc = size(bench.ood_specs, 1);
    y_lbls = bench.ood_specs(:, 2);

    fig = figure('Visible', 'off', 'Color', 'w', 'Position', [60 70 1420 620]);
    try fig.Theme = 'light'; catch, end
    cmap = [0.88 0.30 0.30; 0.95 0.78 0.30; 0.25 0.72 0.38];

    for c = 1:3
        subplot(1, 3, c);
        mat_r = bench.ood_rate(:, :, c);
        mat_t = bench.ood_time(:, :, c);
        imagesc(mat_r * 100, [0 100]);
        colormap(cmap);
        xticks(1:4); xticklabels({'D1', 'D2', 'D3', 'D4'});
        yticks(1:n_sc);
        if c == 1
            yticklabels(y_lbls);
        else
            yticklabels({});
        end

        n_full = sum(mat_r == 1.0, 'all');
        title(sprintf('%s (%d/36 | %.1f%%)', bench.ctrl_names{c}, n_full, 100 * mean(mat_r, 'all')));

        for i = 1:n_sc
            for j = 1:4
                if mat_r(i, j) > 0
                    txt = sprintf('%.0f%%\n(%.2fs)', 100 * mat_r(i, j), mat_t(i, j));
                else
                    txt = 'FAIL';
                end
                text(j, i, txt, 'HorizontalAlignment', 'center', ...
                    'VerticalAlignment', 'middle', 'FontSize', 8, 'FontWeight', 'bold', 'Color', 'k');
            end
        end
    end
    sgtitle('Confronto Robustezza OOD & Fisica Esatta (zero ritaratura / zero retraining)');
    exportgraphics(fig, out_png, 'Resolution', 150, 'BackgroundColor', 'white');
    close(fig);
end

function plot_simulink_compare(bench, out_png)
    fig = figure('Visible', 'off', 'Color', 'w', 'Position', [60 70 1420 760]);
    try fig.Theme = 'light'; catch, end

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
        title(sprintf('D%d: QSMC %.2fs vs RL %.2fs', d, rq.T_tot, rr.T_tot));
        if d == 1
            legend({'FCL+Quasi-SMC', 'RL SAC'}, 'Location', 'northeast');
        end

        subplot(2, 4, 4 + d);
        stairs(rq.t_u, rad2deg(rq.u_zoh), '-', 'Color', col_q, 'LineWidth', 1.5); hold on;
        stairs(rr.t_u, rad2deg(rr.u_zoh), '--', 'Color', col_r, 'LineWidth', 1.5);
        yline( 45, 'r:'); yline(-45, 'r:');
        grid on; xlabel('t [s]'); ylabel('u_k [deg]');
        ylim([-48 48]);
        title(sprintf('RMS: %.1f^\\circ vs %.1f^\\circ', rad2deg(rq.rms_u), rad2deg(rr.rms_u)));
    end
    sgtitle('Simulink Anello Chiuso (shared/sim\_fixed, Unit Delay 0.033 s) — FCL+Quasi-SMC vs RL SAC');
    exportgraphics(fig, out_png, 'Resolution', 150, 'BackgroundColor', 'white');
    close(fig);
end
