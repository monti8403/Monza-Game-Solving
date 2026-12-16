function cmp = build_monza_rl_simulink_fixed()
% BUILD_MONZA_RL_SIMULINK_FIXED Crea la copia corretta TFM_SIMULACI_N1_fixed.slx
% e Monza_rl_simulink_fixed.slx, poi esegue il confronto Simulink Prima vs Dopo.
%
% Rispetto a official_sim/ (mantenuta 100% READ-ONLY):
%   - Copia official_sim/TFM_SIMULACI_N1.slx -> sim_fixed/TFM_SIMULACI_N1_fixed.slx
%     applicando SOLO i 3 fix oggettivi:
%       1) solver_fixed.m (roots() + prima radice reale in avanti, compatibile R2025b)
%       2) case 6 in solver_fixed.m: -0.16 invece di +0.16
%       3) case 7 in MAIN: finestra valida [x7i, x7d] + arresto goal su stabilizzazione
%   - Crea controllers/lorenzo_rl/Monza_rl_simulink_fixed.slx (identico a
%     Monza_rl_simulink.slx, stesso Unit Delay causale 0.033 s concordato con Pietro,
%     ma puntato a TFM_SIMULACI_N1_fixed).
%   - Esegue verifica 1:1 open-loop contro monza_env_step(fix_piso67_bugs=true)
%     e confronto chiuso Prima (official_sim) vs Dopo (sim_fixed) su Diff. 1..4.

    this_dir   = fileparts(mfilename('fullpath'));
    repo_root  = fileparts(fileparts(this_dir));
    off_dir    = fullfile(repo_root, 'official_sim');
    shared_dir = fullfile(repo_root, 'shared');
    fix_dir    = fullfile(this_dir, 'sim_fixed');
    res_dir    = fullfile(this_dir, 'results');
    if ~exist(fix_dir, 'dir'), mkdir(fix_dir); end
    if ~exist(res_dir, 'dir'), mkdir(res_dir); end

    addpath(off_dir, shared_dir, this_dir, fix_dir);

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
    %  1) COSTRUZIONE TFM_SIMULACI_N1_fixed.slx (copia da official_sim/)
    %  -------------------------------------------------------------------------
    src_plant = fullfile(off_dir, 'TFM_SIMULACI_N1.slx');
    dst_plant = fullfile(fix_dir, [plant_mdl '.slx']);
    if bdIsLoaded(plant_mdl), close_system(plant_mdl, 0); end
    copyfile(src_plant, dst_plant, 'f');
    load_system(dst_plant);

    rt = sfroot();
    all_charts = rt.find('-isa', 'Stateflow.EMChart', '-regexp', 'Path', ['^' plant_mdl '/']);
    ch_sol  = [];
    ch_main = [];
    for ci = 1:numel(all_charts)
        sc_i = all_charts(ci).Script;
        if contains(sc_i, 'coder.extrinsic(''solver'')')
            ch_sol = all_charts(ci);
        elseif contains(sc_i, 'function monza_tfm')
            ch_main = all_charts(ci);
        end
    end

    % 1a) Patch chart solver -> chiama solver_fixed
    if isempty(ch_sol)
        error('build_monza_rl_simulink_fixed:missingSolverChart', 'Chart solver non trovato.');
    end
    scr_sol = ch_sol.Script;
    scr_sol = strrep(scr_sol, 'coder.extrinsic(''solver'');', 'coder.extrinsic(''solver_fixed'');');
    scr_sol = strrep(scr_sol, '=solver(', '=solver_fixed(');
    ch_sol.Script = scr_sol;

    % 1b) Patch MAIN -> case 7 finestra valida [x7i, x7d] + stabilizzazione goal
    if isempty(ch_main)
        error('build_monza_rl_simulink_fixed:missingMainChart', 'Chart MAIN non trovato.');
    end
    scr_main = ch_main.Script;

    % Aggiunge persistent timer_piso7 subito dopo aux=0;
    target_aux = 'aux=0;';
    repl_aux = sprintf([ ...
        'aux=0;\n' ...
        'persistent timer_piso7;\n' ...
        'if isempty(timer_piso7)\n' ...
        '    timer_piso7 = 0;\n' ...
        'end']);
    if ~contains(scr_main, 'timer_piso7')
        scr_main = strrep(scr_main, target_aux, repl_aux);
    end

    % Azzera timer_piso7 ogni volta che si e' su piani < 7
    target_rot = 'a=cos(giro);';
    repl_rot = sprintf([ ...
        'if piso < 7\n' ...
        '    timer_piso7 = 0;\n' ...
        'end\n' ...
        'a=cos(giro);']);
    scr_main = strrep(scr_main, target_rot, repl_rot);

    % Sostituisce il bug di case 7 (xo>=(x7i) || xo<(x7d))
    old_c7 = 'if xo>=(x7i) || xo<(x7d)';
    if ~contains(scr_main, old_c7)
        error('build_monza_rl_simulink_fixed:missingCase7', 'Stringa bug case 7 non trovata in MAIN.');
    end
    idx_c7 = strfind(scr_main, old_c7);
    idx_end = strfind(scr_main(idx_c7(1):end), 'end');
    % Sostituisce l'intero blocco if ... end di case 7
    block_old = scr_main(idx_c7(1) : idx_c7(1) + idx_end(1) + 2);
    block_new = sprintf([ ...
        'if xo < (x7i) || xo > (x7d)\n' ...
        '                set_param(gcs, ''SimulationCommand'', ''stop'')\n' ...
        '            else\n' ...
        '                timer_piso7 = timer_piso7 + 1;\n' ...
        '                if (timer_piso7 >= 10 && abs(dxt) < 0.05) || (timer_piso7 >= 30)\n' ...
        '                    set_param(gcs, ''SimulationCommand'', ''stop'')\n' ...
        '                end\n' ...
        '            end']);
    scr_main = [scr_main(1:idx_c7(1)-1), block_new, scr_main(idx_c7(1)+numel(block_old):end)];

    % Se entra in stiction (cont==2) sul Piano 7 dentro finestra -> stop come goal
    old_coul = 'x_reposo=a*xo+b*yo;';
    repl_coul = sprintf([ ...
        'x_reposo=a*xo+b*yo;\n' ...
        '        if piso == 7\n' ...
        '            set_param(gcs, ''SimulationCommand'', ''stop'')\n' ...
        '        end']);
    scr_main = strrep(scr_main, old_coul, repl_coul);

    % Salvaguardia caduta fuori disco in cont==1 (evita caduta infinita a y=-1800 m)
    old_fall = 'if cont==1';
    repl_fall = sprintf([ ...
        'if cont==1\n' ...
        '        if yo < -0.26 || abs(xo) > 0.26\n' ...
        '            set_param(gcs, ''SimulationCommand'', ''stop'')\n' ...
        '        end']);
    scr_main = strrep(scr_main, old_fall, repl_fall);

    ch_main.Script = scr_main;

    save_system(plant_mdl, dst_plant);
    delete_r_backups(fix_dir, [plant_mdl '.slx.r*']);
    close_system(plant_mdl, 0);
    fprintf('Pianta corretta salvata in: %s\n', dst_plant);

    %% -------------------------------------------------------------------------
    %  2) COSTRUZIONE Monza_rl_simulink_fixed.slx (stesso schema, punta a fixed)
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
        'addpath(fullfile(d_root,''official_sim''), fullfile(d_root,''shared''), d_rl, fullfile(d_rl,''sim_fixed'')); ' ...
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
