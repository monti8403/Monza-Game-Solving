function ver = build_and_verify_sim_fixed()
% BUILD_AND_VERIFY_SIM_FIXED Costruisce e valida shared/sim_fixed/TFM_SIMULACI_N1_fixed.slx.
%
% Copia official_sim/TFM_SIMULACI_N1.slx (lasciando official_sim/ 100% READ-ONLY)
% in shared/sim_fixed/TFM_SIMULACI_N1_fixed.slx applicando SOLO i 3 fix oggettivi
% concordati tra Lorenzo e Pietro (dopo via libera del Prof. Sergio Dominguez):
%   1) solver_fixed.m: roots() + prima radice reale in avanti (compatibile R2025b)
%   2) solver_fixed.m (case 6): quota Piano 7 corretta da +0.16 a -0.16 m
%   3) MAIN (case 7): finestra valida [x7i, x7d] + arresto su stabilizzazione
%      (10 campioni a |dxt| < 0.05 o 30 campioni, oppure stiction su Piano 7),
%      piu' guardia anti-caduta infinita fuori disco (yo < -0.26 || |xo| > 0.26).
%
% Esegue infine la verifica 1:1 campione-campione contro shared/monza_env_step.m
% ('simulink_match', fix_piso67_bugs = true) su tutte le difficolta' Diff. 1..4
% (inclusa una discesa completa 1 -> 7 fino al goal su Diff. 1).

    fix_dir    = fileparts(mfilename('fullpath'));
    shared_dir = fileparts(fix_dir);
    repo_root  = fileparts(shared_dir);
    off_dir    = fullfile(repo_root, 'official_sim');
    addpath(off_dir, shared_dir, fix_dir);

    old_cfg   = Simulink.fileGenControl('getConfig');
    tmp_cache = fullfile(tempdir, 'monza_shared_sim_fixed_cache');
    if ~exist(tmp_cache, 'dir'), mkdir(tmp_cache); end
    Simulink.fileGenControl('set', 'CacheFolder', tmp_cache, ...
        'CodeGenFolder', tmp_cache, 'createDir', true);

    plant_mdl = 'TFM_SIMULACI_N1_fixed';
    cleanup_h = onCleanup(@() restore_env(old_cfg, plant_mdl)); %#ok<NASGU>

    %% 1) Copia e patch chirurgica di TFM_SIMULACI_N1.slx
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
    assert(~isempty(ch_sol),  'Chart solver non trovato in TFM_SIMULACI_N1.');
    assert(~isempty(ch_main), 'Chart MAIN non trovato in TFM_SIMULACI_N1.');

    % 1a) Sostituisci chiamata solver -> solver_fixed
    scr_sol = ch_sol.Script;
    scr_sol = strrep(scr_sol, 'coder.extrinsic(''solver'');', 'coder.extrinsic(''solver_fixed'');');
    scr_sol = strrep(scr_sol, '=solver(', '=solver_fixed(');
    ch_sol.Script = scr_sol;

    % 1b) Correggi case 7 + stiction su Piano 7 + guardia fuori disco in MAIN
    scr_main = ch_main.Script;
    if ~contains(scr_main, 'timer_piso7')
        scr_main = strrep(scr_main, 'aux=0;', sprintf([ ...
            'aux=0;\n' ...
            'persistent timer_piso7;\n' ...
            'if isempty(timer_piso7)\n' ...
            '    timer_piso7 = 0;\n' ...
            'end']));
    end
    scr_main = strrep(scr_main, 'a=cos(giro);', sprintf([ ...
        'if piso < 7\n' ...
        '    timer_piso7 = 0;\n' ...
        'end\n' ...
        'a=cos(giro);']));

    old_c7 = 'if xo>=(x7i) || xo<(x7d)';
    idx_c7 = strfind(scr_main, old_c7);
    assert(~isempty(idx_c7), 'Condizione case 7 non trovata in MAIN.');
    idx_end = strfind(scr_main(idx_c7(1):end), 'end');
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

    scr_main = strrep(scr_main, 'x_reposo=a*xo+b*yo;', sprintf([ ...
        'x_reposo=a*xo+b*yo;\n' ...
        '        if piso == 7\n' ...
        '            set_param(gcs, ''SimulationCommand'', ''stop'')\n' ...
        '        end']));

    scr_main = strrep(scr_main, 'if cont==1', sprintf([ ...
        'if cont==1\n' ...
        '        if yo < -0.26 || abs(xo) > 0.26\n' ...
        '            set_param(gcs, ''SimulationCommand'', ''stop'')\n' ...
        '        end']));

    ch_main.Script = scr_main;

    save_system(plant_mdl, dst_plant);
    bak = dir(fullfile(fix_dir, [plant_mdl '.slx.r*']));
    for i = 1:numel(bak)
        delete(fullfile(fix_dir, bak(i).name));
    end
    fprintf('Creato: %s\n\n', dst_plant);

    %% 2) Verifica 1:1 campione-campione contro shared/monza_env_step.m (Diff. 1..4)
    old_w = warning('off', 'all');
    cleanup_w = onCleanup(@() warning(old_w)); %#ok<NASGU>

    fprintf('=========================================================================\n');
    fprintf(' VERIFICA 1:1: shared/sim_fixed/TFM_SIMULACI_N1_fixed vs monza_env_step\n');
    fprintf('=========================================================================\n');

    ver = struct([]);
    for dif = 1:4
        % Genera sequenza di test deterministica con il controllore dimostrativo di
        % validate_sim.m (Test 5) per attraversare i piani (su Diff. 1 arriva a goal!)
        p = monza_default_params(dif, 'simulink_match');
        p.fix_piso67_bugs = true;
        p.max_time = 25.0;

        [st, obs_raw] = monza_reset(p);
        est = monza_state_estimator(obs_raw.pose_ref, obs_raw.vel_ref, dif, []);

        u_hist = [];
        x_fast = [];
        y_fast = [];
        max_p  = 1;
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
            [st, obs_raw, info_] = monza_env_step(st, u_k, p);
            for j = 1:numel(info_.substeps_trace.t)
                est = monza_state_estimator(info_.substeps_trace.pose_ref(j,:), info_.substeps_trace.vel_ref(j,:), dif, est);
            end
            est = monza_state_estimator(obs_raw.pose_ref, obs_raw.vel_ref, dif, est);
            x_fast = [x_fast; info_.substeps_trace.pose_ref(:,1)]; %#ok<AGROW>
            y_fast = [y_fast; info_.substeps_trace.pose_ref(:,2)]; %#ok<AGROW>
            max_p  = max(max_p, max(info_.substeps_trace.piso));
            if info_.terminated, break; end
        end

        % Esegui la stessa sequenza u_hist su TFM_SIMULACI_N1_fixed.slx
        t_in = (0:numel(u_hist)-1)' * 0.33;
        ds = Simulink.SimulationData.Dataset;
        ds = ds.addElement(timeseries(dif * ones(size(t_in)), t_in), 'DIFICULTAD');
        ds = ds.addElement(timeseries(u_hist(:), t_in), 'U');

        simIn = Simulink.SimulationInput(plant_mdl);
        simIn = simIn.setVariable('Ts', 0.033);
        simIn = simIn.setExternalInput(ds);
        simIn = simIn.setModelParameter( ...
            'StartTime', '0', ...
            'StopTime', num2str(info_.sim_time + 0.033, '%.6f'), ...
            'SolverType', 'Fixed-step', ...
            'Solver', 'FixedStepDiscrete', ...
            'FixedStep', '0.033', ...
            'SaveTime', 'on', ...
            'SaveOutput', 'on', ...
            'SaveFormat', 'Dataset', ...
            'ReturnWorkspaceOutputs', 'on');

        out = sim(simIn);
        pr  = squeeze(out.yout.getElement(2).Values.Data);
        if size(pr, 2) ~= 2, pr = pr.'; end

        n_cmp = min(numel(x_fast), size(pr, 1));
        ex = max(abs(x_fast(1:n_cmp) - pr(1:n_cmp, 1)));
        ey = max(abs(y_fast(1:n_cmp) - pr(1:n_cmp, 2)));

        ver(dif).dificultad = dif;
        ver(dif).max_piso   = max_p;
        ver(dif).reason     = info_.reason;
        ver(dif).n_fast     = numel(x_fast);
        ver(dif).n_slx      = size(pr, 1);
        ver(dif).max_err_x  = ex;
        ver(dif).max_err_y  = ey;

        fprintf('  Diff. %d | max_piso=%d (%-7s) | campioni fast=%3d vs slx=%3d | max|ex|=%.2e m | max|ey|=%.2e m\n', ...
            dif, max_p, info_.reason, numel(x_fast), size(pr, 1), ex, ey);
    end
    fprintf('\nVerifica completata!\n');
end

function restore_env(old_cfg, mdl)
    if bdIsLoaded(mdl)
        close_system(mdl, 0);
    end
    Simulink.fileGenControl('setConfig', 'config', old_cfg);
end
