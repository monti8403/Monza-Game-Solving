function cmp = build_monza_rl_simulink_fixed()
% BUILD_MONZA_RL_SIMULINK_FIXED Crea Monza_rl_simulink_fixed.slx puntando alla
% pianta condivisa shared/sim_fixed/TFM_SIMULACI_N1_fixed.slx e verifica Prima vs Dopo.
%
% Rispetto a official_sim/ (mantenuta 100% READ-ONLY):
%   - Usa shared/sim_fixed/TFM_SIMULACI_N1_fixed.slx (creata e verificata 1:1
%     da shared/sim_fixed/build_and_verify_sim_fixed.m).
%   - Crea controllers/lorenzo_rl/Monza_rl_simulink_fixed.slx (identico a
%     Monza_rl_simulink.slx, stesso Unit Delay causale 0.033 s concordato con Pietro,
%     ma puntato a shared/sim_fixed/TFM_SIMULACI_N1_fixed.slx).
%   - Esegue il confronto chiuso Prima (official_sim) vs Dopo (sim_fixed) su Diff. 1..4.

    this_dir   = fileparts(mfilename('fullpath'));
    repo_root  = fileparts(fileparts(this_dir));
    off_dir    = fullfile(repo_root, 'official_sim');
    shared_dir = fullfile(repo_root, 'shared');
    fix_dir    = fullfile(shared_dir, 'sim_fixed');
    res_dir    = fullfile(this_dir, 'results');
    if ~exist(res_dir, 'dir'), mkdir(res_dir); end

    addpath(off_dir, shared_dir, fix_dir, this_dir);

    % Reindirizza cache/codegen in tempdir per non sporcare la repo con slprj/
    old_cfg = Simulink.fileGenControl('getConfig');
    tmp_cache = fullfile(tempdir, 'monza_rl_slx_fixed_cache');
    if ~exist(tmp_cache, 'dir'), mkdir(tmp_cache); end
    Simulink.fileGenControl('set', 'CacheFolder', tmp_cache, ...
        'CodeGenFolder', tmp_cache, 'createDir', true);

    plant_mdl = 'TFM_SIMULACI_N1_fixed';
    top_orig  = 'Monza_rl_simulink';
    top_fix   = 'Monza_rl_simulink_fixed';
    cleanup_h = onCleanup(@() restore_env(old_cfg, {top_fix, top_orig, plant_mdl})); %#ok<NASGU>

    %% -------------------------------------------------------------------------
    %  1) VERIFICA PRESENZA PIANTA CONDIVISA shared/sim_fixed/TFM_SIMULACI_N1_fixed.slx
    %  -------------------------------------------------------------------------
    dst_plant = fullfile(fix_dir, [plant_mdl '.slx']);
    assert(isfile(dst_plant), ...
        'Pianta condivisa non trovata: %s (eseguire build_and_verify_sim_fixed).', dst_plant);
    fprintf('Uso pianta condivisa: %s\n', dst_plant);

    %% -------------------------------------------------------------------------
    %  2) COSTRUZIONE Monza_rl_simulink_fixed.slx (stesso schema, punta a shared/sim_fixed)
    %  -------------------------------------------------------------------------
    src_top = fullfile(this_dir, [top_orig '.slx']);
    dst_top = fullfile(this_dir, [top_fix  '.slx']);
    if bdIsLoaded(top_fix), close_system(top_fix, 0); end
    copyfile(src_top, dst_top, 'f');
    load_system(dst_top);

    set_param([top_fix '/TFM SIMULACIÓN1'], 'ModelNameDialog', [plant_mdl '.slx']);

    init_cmd = sprintf([ ...
        'd_rl = fileparts(which(''Monza_rl_simulink_fixed'')); ' ...
        'd_root = fileparts(fileparts(d_rl)); ' ...
        'addpath(fullfile(d_root,''official_sim''), fullfile(d_root,''shared''), fullfile(d_root,''shared'',''sim_fixed''), d_rl); ' ...
        'Ts = 0.033; ' ...
        'if ~exist(''RL_NOISE_STD'',''var''), RL_NOISE_STD = 0.0; end; ' ...
        'if ~exist(''RL_DELAY_ON'',''var''),  RL_DELAY_ON  = 0.0; end; ' ...
        'if ~exist(''RL_DIFICULTAD'',''var''), RL_DIFICULTAD = 1; end;']);
    set_param(top_fix, 'PreLoadFcn', init_cmd, 'InitFcn', init_cmd);

    save_system(top_fix, dst_top);
    delete_r_backups(this_dir, [top_fix '.slx.r*']);
    fprintf('Modello chiuso corretto salvato in: %s\n\n', dst_top);

    %% -------------------------------------------------------------------------
    %  3) CONFRONTO PRIMA (official_sim) VS DOPO (sim_fixed) SU DIFF. 1..4
    %  -------------------------------------------------------------------------
    old_warn = warning('off', 'all');
    cleanup_w = onCleanup(@() warning(old_warn)); %#ok<NASGU>

    load_system(src_top);

    fprintf('======================================================================================\n');
    fprintf(' CONFRONTO SIMULINK ANELLO CHIUSO (Unit Delay 0.033s): PRIMA vs DOPO (Diff. 1..4)\n');
    fprintf('======================================================================================\n');

    cmp = struct([]);
    for dif = 1:4
        % PRIMA: Monza_rl_simulink (official_sim non modificata)
        out_before = run_slx_closed_loop(top_orig, dif, 0.0, 0.0);
        res_before = classify_slx_outcome(out_before, dif);

        % DOPO: Monza_rl_simulink_fixed (solo 3 bug corretti + roots())
        out_after  = run_slx_closed_loop(top_fix,  dif, 0.0, 0.0);
        res_after  = classify_slx_outcome(out_after,  dif);

        % DOPO con OOD Simulink (rumore 2 mm + ritardo 33 ms extra)
        rng(700 + dif, 'twister');
        out_after_ood = run_slx_closed_loop(top_fix, dif, 0.002, 1.0);
        res_after_ood = classify_slx_outcome(out_after_ood, dif);

        cmp(dif).dificultad = dif;
        cmp(dif).before     = res_before;
        cmp(dif).after      = res_after;
        cmp(dif).after_ood  = res_after_ood;

        fprintf('Diff. %d | PRIMA (official): %-10s T=%4.2fs (x=%+.3f, y=%+.3f) | DOPO (fixed): %-10s T=%4.2fs (x=%+.3f, y=%+.3f, max|u|=%.1f deg) | DOPO OOD: %-10s T=%4.2fs\n', ...
            dif, res_before.label, res_before.T_end, res_before.x_end, res_before.y_end, ...
                 res_after.label,  res_after.T_end,  res_after.x_end,  res_after.y_end, rad2deg(res_after.max_u), ...
                 res_after_ood.label, res_after_ood.T_end);
    end
    fprintf('\n');

    save(fullfile(res_dir, 'simulink_before_vs_after.mat'), 'cmp');
    fprintf('Risultati confronto salvati in: %s\n', fullfile(res_dir, 'simulink_before_vs_after.mat'));
end

function out = run_slx_closed_loop(mdl, dif, noise_std, delay_on)
    simIn = Simulink.SimulationInput(mdl);
    simIn = simIn.setVariable('Ts',            0.033);
    simIn = simIn.setVariable('RL_DIFICULTAD', dif);
    simIn = simIn.setVariable('RL_NOISE_STD',  noise_std);
    simIn = simIn.setVariable('RL_DELAY_ON',   delay_on);
    clear monza_rl_simulink_step;
    out = sim(simIn);
end

function r = classify_slx_outcome(out, dif)
    pr  = out.sim_pose_ref;
    vr  = out.sim_vel_ref;
    u   = out.sim_u;
    t   = out.tout;

    x_end = pr(end, 1);
    y_end = pr(end, 2);
    % Verifica se la moneta ha terminato sul Piano 7 dentro la finestra [-0.12744, -0.02554]
    y_p7  = -0.54 * x_end^2 - 0.1600;
    on_p7 = abs(y_end - y_p7) < 0.015;
    in_w7 = (x_end >= -0.12744 - 0.005) && (x_end <= -0.02554 + 0.005);

    % Stima numero campioni su Piano 7 prima dello stop
    y_all_p7 = -0.54 * pr(:,1).^2 - 0.1600;
    n_p7 = sum(abs(pr(:,2) - y_all_p7) < 0.012);

    if on_p7 && in_w7 && n_p7 >= 10
        r.label   = 'GOAL (p7)';
        r.success = true;
    elseif on_p7 && in_w7
        r.label   = 'STOP@p7';
        r.success = false;
    elseif on_p7
        r.label   = 'EDGE@p7';
        r.success = false;
    else
        % Stima piano finale dalla quota y
        h_tracks = [0.1143, 0.0686, 0.0229, -0.0229, -0.0686, -0.1143, -0.1600];
        [~, p_est] = min(abs(y_end - (-0.54 * x_end^2 + h_tracks)));
        r.label   = sprintf('CRASH(p%d)', p_est);
        r.success = false;
    end

    r.dificultad = dif;
    r.T_end      = t(end);
    r.x_end      = x_end;
    r.y_end      = y_end;
    r.v_end      = vr(end, 1);
    r.n_p7       = n_p7;
    r.max_u      = max(abs(u));
    r.rms_u      = sqrt(mean(u.^2));
    % Per segnale ZOH a 30 Hz, sum(|diff(u)|) e' identica a quella a 3 Hz
    r.jitter     = sum(abs(diff(u))) / 0.033;
    r.tv_rate    = sum(abs(diff(u))) / max(t(end), 0.033);
end

function delete_r_backups(folder, pattern)
    f = dir(fullfile(folder, pattern));
    for i = 1:numel(f)
        delete(fullfile(folder, f(i).name));
    end
end

function restore_env(old_cfg, mdls)
    for i = 1:numel(mdls)
        if bdIsLoaded(mdls{i})
            close_system(mdls{i}, 0);
        end
    end
    Simulink.fileGenControl('setConfig', 'config', old_cfg);
end
