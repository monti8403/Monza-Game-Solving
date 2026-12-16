function verify_res = build_monza_rl_simulink()
% BUILD_MONZA_RL_SIMULINK Crea e verifica controllers/lorenzo_rl/Monza_rl_simulink.slx.
%
% Copia official_sim/Monza_simulacion.slx (senza MAI modificare official_sim/)
% in controllers/lorenzo_rl/Monza_rl_simulink.slx e chiude l'anello di controllo
% collegando le uscite ufficiali (Pose Referencial, Vel Referencial, DIFICULTAD)
% al controllore SAC esportato (monza_rl_simulink_step.m -> porta U).
%
% Include anche:
%   - Switch opzionale per ritardo 1 campione (33 ms, RL_DELAY_ON = 0/1)
%   - Parametro rumore OOD su Pose Referencial (RL_NOISE_STD = 0 default)
%   - Scope live (u [rad], piso stimato) e To Workspace per analisi/animazione
%   - Verifica automatica in anello chiuso su Diff. 1..4 (nominale + OOD Simulink)

    this_dir   = fileparts(mfilename('fullpath'));
    repo_root  = fileparts(fileparts(this_dir));
    off_dir    = fullfile(repo_root, 'official_sim');
    shared_dir = fullfile(repo_root, 'shared');
    addpath(off_dir, shared_dir, this_dir);

    src_slx = fullfile(off_dir,  'Monza_simulacion.slx');
    dst_slx = fullfile(this_dir, 'Monza_rl_simulink.slx');
    mdl     = 'Monza_rl_simulink';

    % Reindirizza cache/codegen in tempdir per non sporcare la repo con slprj/
    old_cfg = Simulink.fileGenControl('getConfig');
    tmp_cache = fullfile(tempdir, 'monza_rl_slx_cache');
    if ~exist(tmp_cache, 'dir'), mkdir(tmp_cache); end
    Simulink.fileGenControl('set', 'CacheFolder', tmp_cache, ...
        'CodeGenFolder', tmp_cache, 'createDir', true);
    cleanup_cfg = onCleanup(@() restore_env(old_cfg, mdl)); %#ok<NASGU>

    if bdIsLoaded(mdl)
        close_system(mdl, 0);
    end
    copyfile(src_slx, dst_slx, 'f');
    load_system(dst_slx);

    % Configurazione solver discreto compatibile con il ModelReference TFM_SIMULACI_N1.slx
    % (TFM_SIMULACI_N1 usa Variable-step discreto con tutti i blocchi a Ts = 0.033 s).
    set_param(mdl, ...
        'SolverType', 'Variable-step', ...
        'Solver',     'VariableStepDiscrete', ...
        'StopTime',   '20.0');

    % Callback automatiche cosi' aprendo il modello in Simulink GUI e premendo Play
    % tutti i path e i parametri di default sono subito pronti nel Base Workspace.
    init_cmd = sprintf([ ...
        'd_rl = fileparts(which(''Monza_rl_simulink'')); ' ...
        'd_root = fileparts(fileparts(d_rl)); ' ...
        'addpath(fullfile(d_root,''official_sim''), fullfile(d_root,''shared''), d_rl); ' ...
        'Ts = 0.033; ' ...
        'if ~exist(''RL_NOISE_STD'',''var''), RL_NOISE_STD = 0.0; end; ' ...
        'if ~exist(''RL_DELAY_ON'',''var''),  RL_DELAY_ON  = 0.0; end; ' ...
        'if ~exist(''RL_DIFICULTAD'',''var''), RL_DIFICULTAD = 1; end;']);
    set_param(mdl, 'PreLoadFcn', init_cmd, 'InitFcn', init_cmd);

    % Parametrizza il blocco Constant3 (DIFICULTAD) con variabile RL_DIFICULTAD
    set_param([mdl '/Constant3'], 'Value', 'RL_DIFICULTAD');

    % --- Aggiungi blocchi di controllo RL SAC in anello chiuso ---
    blk_ctrl = [mdl '/RL_SAC_Controller'];
    add_block('simulink/User-Defined Functions/MATLAB Function', blk_ctrl, ...
        'Position', [520, 420, 720, 540]);

    % Imposta codice del blocco MATLAB Function (chiama il wrapper stateful a 30 Hz)
    rt = sfroot();
    chart = rt.find('-isa', 'Stateflow.EMChart', 'Path', blk_ctrl);
    chart.Script = sprintf([ ...
        'function [u_cmd, piso_est] = rl_sac_step(pose_ref, vel_ref, dificultad, sim_time, noise_std)\n' ...
        '%% Controllore RL SAC congelato (anti-cheating: usa solo uscite ufficiali).\n' ...
        'coder.extrinsic(''monza_rl_simulink_step'');\n' ...
        'u_cmd = 0.0;\n' ...
        'piso_est = 1.0;\n' ...
        '[u_cmd, piso_est] = monza_rl_simulink_step(pose_ref, vel_ref, dificultad, sim_time, noise_std);\n' ...
        'end\n']);

    % Ritardi causali di 1 campione (Ts = 0.033 s) sulla retroazione per rompere
    % il loop algebrico del ModelReference TFM_SIMULACI_N1 (inizializzati allo stato t=0)
    add_block('simulink/Discrete/Unit Delay', [mdl '/CausalDelay_Pose'], ...
        'SampleTime', '0.033', 'InitialCondition', '[-0.11, 0.106]', ...
        'Position', [420, 415, 455, 445]);
    add_block('simulink/Discrete/Unit Delay', [mdl '/CausalDelay_Vel'], ...
        'SampleTime', '0.033', 'InitialCondition', '[0, 0]', ...
        'Position', [420, 450, 455, 480]);

    % Digital Clock a 0.033 s (100% discreto, compatibile con VariableStepDiscrete) e rumore OOD
    add_block('simulink/Sources/Digital Clock', [mdl '/SimClock'], ...
        'SampleTime', '0.033', ...
        'Position', [420, 485, 455, 515]);
    add_block('simulink/Sources/Constant', [mdl '/OOD_NoiseStd'], ...
        'Value', 'RL_NOISE_STD', 'SampleTime', '0.033', ...
        'Position', [410, 530, 460, 555]);

    % Switch opzionale per ritardo di 1 campione (33 ms, Metrica 5 INTERFACES.md)
    add_block('simulink/Discrete/Unit Delay', [mdl '/Delay_33ms'], ...
        'SampleTime', '0.033', 'InitialCondition', '0', ...
        'Position', [750, 460, 785, 495]);
    add_block('simulink/Sources/Constant', [mdl '/OOD_DelayOn'], ...
        'Value', 'RL_DELAY_ON', 'SampleTime', '0.033', ...
        'Position', [740, 415, 790, 440]);
    add_block('simulink/Signal Routing/Switch', [mdl '/DelaySwitch'], ...
        'Criteria', 'u2 > Threshold', 'Threshold', '0.5', ...
        'Position', [820, 430, 855, 490]);

    % Scope e To Workspace per visualizzazione live e logging
    add_block('simulink/Sinks/Scope', [mdl '/Scope_Control_Piso'], ...
        'NumInputPorts', '2', 'Position', [960, 465, 1005, 535]);
    add_block('simulink/Sinks/To Workspace', [mdl '/Log_u'], ...
        'VariableName', 'sim_u', 'SaveFormat', 'Array', 'SampleTime', '0.033', ...
        'Position', [960, 560, 1025, 585]);
    add_block('simulink/Sinks/To Workspace', [mdl '/Log_pose_ref'], ...
        'VariableName', 'sim_pose_ref', 'SaveFormat', 'Array', 'SampleTime', '0.033', ...
        'Position', [1220, 320, 1300, 345]);
    add_block('simulink/Sinks/To Workspace', [mdl '/Log_pose_iner'], ...
        'VariableName', 'sim_pose_iner', 'SaveFormat', 'Array', 'SampleTime', '0.033', ...
        'Position', [1220, 155, 1300, 180]);
    add_block('simulink/Sinks/To Workspace', [mdl '/Log_vel_ref'], ...
        'VariableName', 'sim_vel_ref', 'SaveFormat', 'Array', 'SampleTime', '0.033', ...
        'Position', [1220, 375, 1300, 400]);

    % --- Cablaggio linee (porta 1 = DIFICULTAD, porta 2 = U; out 1/2/3 = Iner/Ref/Vel) ---
    plant = 'TFM SIMULACIÓN1';
    add_line(mdl, [plant '/2'],          'CausalDelay_Pose/1',    'autorouting', 'on');
    add_line(mdl, [plant '/3'],          'CausalDelay_Vel/1',     'autorouting', 'on');
    add_line(mdl, 'CausalDelay_Pose/1',  'RL_SAC_Controller/1',   'autorouting', 'on');
    add_line(mdl, 'CausalDelay_Vel/1',   'RL_SAC_Controller/2',   'autorouting', 'on');
    add_line(mdl, 'Constant3/1',         'RL_SAC_Controller/3',   'autorouting', 'on');
    add_line(mdl, 'SimClock/1',          'RL_SAC_Controller/4',   'autorouting', 'on');
    add_line(mdl, 'OOD_NoiseStd/1',      'RL_SAC_Controller/5',   'autorouting', 'on');

    % Switch ritardo 33 ms: se RL_DELAY_ON > 0.5 passa da Unit Delay, altrimenti diretto
    add_line(mdl, 'RL_SAC_Controller/1', 'Delay_33ms/1',  'autorouting', 'on');
    add_line(mdl, 'Delay_33ms/1',        'DelaySwitch/1', 'autorouting', 'on');
    add_line(mdl, 'OOD_DelayOn/1',       'DelaySwitch/2', 'autorouting', 'on');
    add_line(mdl, 'RL_SAC_Controller/1', 'DelaySwitch/3', 'autorouting', 'on');
    add_line(mdl, 'DelaySwitch/1',       [plant '/2'],    'autorouting', 'on');

    % Scope e To Workspace
    add_line(mdl, 'DelaySwitch/1',       'Scope_Control_Piso/1', 'autorouting', 'on');
    add_line(mdl, 'RL_SAC_Controller/2', 'Scope_Control_Piso/2', 'autorouting', 'on');
    add_line(mdl, 'DelaySwitch/1',       'Log_u/1',              'autorouting', 'on');
    add_line(mdl, [plant '/1'],          'Log_pose_iner/1',      'autorouting', 'on');
    add_line(mdl, [plant '/2'],          'Log_pose_ref/1',       'autorouting', 'on');
    add_line(mdl, [plant '/3'],          'Log_vel_ref/1',        'autorouting', 'on');

    save_system(mdl, dst_slx);
    % Rimuovi eventuale backup .r2017b creato da Simulink al salvataggio in R2025b
    bak_files = dir(fullfile(this_dir, 'Monza_rl_simulink.slx.r*'));
    for bf = 1:numel(bak_files)
        delete(fullfile(this_dir, bak_files(bf).name));
    end
    fprintf('Modello Simulink salvato in: %s\n\n', dst_slx);

    %% --- Verifica automatica in anello chiuso (Nominale + OOD Simulink) ---
    fprintf('=========================================================================\n');
    fprintf(' VERIFICA IN ANELLO CHIUSO: Monza_rl_simulink.slx (Diff. 1..4)\n');
    fprintf('=========================================================================\n');
    old_warn = warning('off', 'all');
    cleanup_w = onCleanup(@() warning(old_warn)); %#ok<NASGU>

    verify_res = struct([]);
    for dif = 1:4
        % 1) Run pulito in anello chiuso dentro Simulink
        simIn = Simulink.SimulationInput(mdl);
        simIn = simIn.setVariable('Ts',            0.033);
        simIn = simIn.setVariable('RL_DIFICULTAD', dif);
        simIn = simIn.setVariable('RL_NOISE_STD',  0.0);
        simIn = simIn.setVariable('RL_DELAY_ON',   0.0);
        clear monza_rl_simulink_step;
        out = sim(simIn);

        t_slx = out.tout;
        pr    = out.sim_pose_ref;
        u_slx = out.sim_u;

        % Confronto 1:1 con monza_env_step (forense fix_piso67_bugs = false)
        p_for = monza_default_params(dif, 'simulink_match');
        p_for.u_max = pi / 4;
        p_for.max_time = 20.0;
        p_for.fix_piso67_bugs = false;
        w = load(fullfile(this_dir, 'models', 'monza_sac_weights.mat'), 'weights');
        [st, o] = monza_reset(p_for);
        est = monza_state_estimator(o.pose_ref, o.vel_ref, dif, []);
        up = 0.0;
        x_fast = [];
        for k = 1:61
            uk = monza_rl_controller(o.pose_ref, o.vel_ref, dif, est, up, w.weights);
            [st, o, inf] = monza_env_step(st, uk, p_for);
            for j = 1:numel(inf.substeps_trace.t)
                est = monza_state_estimator(inf.substeps_trace.pose_ref(j,:), inf.substeps_trace.vel_ref(j,:), dif, est);
            end
            est = monza_state_estimator(o.pose_ref, o.vel_ref, dif, est);
            x_fast = [x_fast; inf.substeps_trace.pose_ref(:,1)]; %#ok<AGROW>
            up = uk;
            if inf.terminated, break; end
        end

        n_cmp = min(numel(x_fast), size(pr, 1));
        err_x_cl = max(abs(x_fast(1:n_cmp) - pr(1:n_cmp, 1)));

        % 2) Run OOD Simulink (rumore 2 mm + ritardo 33 ms in retroazione, Metrica 5)
        rng(700 + dif, 'twister');
        simIn_ood = Simulink.SimulationInput(mdl);
        simIn_ood = simIn_ood.setVariable('Ts',            0.033);
        simIn_ood = simIn_ood.setVariable('RL_DIFICULTAD', dif);
        simIn_ood = simIn_ood.setVariable('RL_NOISE_STD',  0.002);
        simIn_ood = simIn_ood.setVariable('RL_DELAY_ON',   1.0);
        clear monza_rl_simulink_step;
        out_ood = sim(simIn_ood);

        verify_res(dif).dificultad     = dif;
        verify_res(dif).t_end_slx      = t_slx(end);
        verify_res(dif).n_samples      = numel(t_slx);
        verify_res(dif).max_u_slx      = max(abs(u_slx));
        verify_res(dif).closed_loop_ex = err_x_cl;
        verify_res(dif).y_min_slx      = min(pr(:, 2));
        verify_res(dif).t_end_ood_slx  = out_ood.tout(end);
        verify_res(dif).y_min_ood_slx  = min(out_ood.sim_pose_ref(:, 2));

        fprintf('  Diff. %d | Anello chiuso SLX: T=%.2fs, y_min=%.3fm, max|u|=%.3f | Gap vs fast=%.2e m | OOD(2mm+33ms): T=%.2fs, y_min=%.3fm\n', ...
            dif, t_slx(end), min(pr(:,2)), max(abs(u_slx)), err_x_cl, ...
            out_ood.tout(end), min(out_ood.sim_pose_ref(:,2)));
    end
    fprintf('\n');
    close_system(mdl, 0);
end

function restore_env(old_cfg, mdl)
    if bdIsLoaded(mdl)
        close_system(mdl, 0);
    end
    Simulink.fileGenControl('setConfig', 'config', old_cfg);
end
