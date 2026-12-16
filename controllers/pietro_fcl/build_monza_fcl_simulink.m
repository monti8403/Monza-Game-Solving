function model_path = build_monza_fcl_simulink(use_fixed_plant)
% BUILD_MONZA_FCL_SIMULINK Crea programmaticamente il modello Simulink chiuso di Pietro.
%
%   model_path = build_monza_fcl_simulink()        % default: true  -> TFM_SIMULACI_N1_fixed.slx
%   model_path = build_monza_fcl_simulink(true)    % Monza_fcl_simulink.slx (pianta sim_fixed R2025b)
%   model_path = build_monza_fcl_simulink(false)   % Monza_fcl_simulink_official.slx (pianta originale)
%
% Architettura del modello Simulink (allinea il confronto 1:1 con lorenzo_rl):
%   - Reference alla pianta condivisa (TFM_SIMULACI_N1_fixed.slx di default oppure
%     official_sim/TFM_SIMULACI_N1.slx per il confronto prima/dopo richiesto dal Prof. Dominguez).
%   - Unit Delay causale da 1 campione (Ts = 0.033 s) in retroazione su Pose Referencial
%     (IC = [-0.11, 0.106]) e Vel Referencial (IC = [0, 0]) per rompere il loop algebrico.
%   - Blocco MATLAB Function (FCL_QuasiSMC_Controller) eseguito a Ts = 0.033 s:
%       * stimatore anti-cheating a 30 Hz a monte dello ZOH interno;
%       * FSM + FCL/Artstein + Quasi-SMC con flag esplicito K_rob e saturazione esatta w_sat(x).
%   - official_sim/ resta rigorosamente READ-ONLY.

    if nargin < 1 || isempty(use_fixed_plant)
        use_fixed_plant = true;
    end

    this_dir     = fileparts(mfilename('fullpath'));
    repo_root    = fileparts(fileparts(this_dir));
    official_dir = fullfile(repo_root, 'official_sim');
    simfix_dir   = fullfile(repo_root, 'shared', 'sim_fixed');

    addpath(official_dir, simfix_dir);

    % Sposta cache Simulink in cartella temporanea per non sporcare il repo
    prev_cfg  = Simulink.fileGenControl('getConfig');
    cache_dir = fullfile(tempdir, 'monza_simulink_cache');
    Simulink.fileGenControl('set', ...
        'CacheFolder', cache_dir, ...
        'CodeGenFolder', cache_dir, ...
        'createDir', true);
    cleanup_cfg = onCleanup(@() Simulink.fileGenControl('set', ...
        'CacheFolder', prev_cfg.CacheFolder, ...
        'CodeGenFolder', prev_cfg.CodeGenFolder)); %#ok<NASGU>

    if use_fixed_plant
        model_name = 'Monza_fcl_simulink';
        plant_ref  = 'TFM_SIMULACI_N1_fixed';
    else
        model_name = 'Monza_fcl_simulink_official';
        plant_ref  = 'TFM_SIMULACI_N1';
    end
    model_path = fullfile(this_dir, [model_name '.slx']);

    if bdIsLoaded(model_name)
        close_system(model_name, 0);
    end
    if exist(model_path, 'file')
        delete(model_path);
    end

    % Nota Simulink: TFM_SIMULACI_N1(_fixed).slx usa VariableStepDiscrete;
    % il modello padre usa lo stesso SolverType (tutti i blocchi sono discreti a Ts = 0.033 s).
    new_system(model_name);
    set_param(model_name, ...
        'SolverType', 'Variable-step', ...
        'Solver', 'VariableStepDiscrete', ...
        'MaxStep', 'Ts', ...
        'StartTime', '0', ...
        'StopTime', '20', ...
        'SaveTime', 'on', ...
        'SaveOutput', 'on', ...
        'SaveFormat', 'Dataset', ...
        'ReturnWorkspaceOutputs', 'on');

    % 1) Constant DIFICULTAD
    add_block('simulink/Sources/Constant', [model_name '/DIFICULTAD'], ...
        'Value', 'dif', ...
        'SampleTime', 'Ts', ...
        'OutDataTypeStr', 'double', ...
        'Position', [40, 120, 100, 150]);

    % 2) Constant K_rob (flag ablation esplicito: 0 = FCL puro, 0.55 = Quasi-SMC)
    add_block('simulink/Sources/Constant', [model_name '/K_rob'], ...
        'Value', 'K_rob', ...
        'SampleTime', 'Ts', ...
        'OutDataTypeStr', 'double', ...
        'Position', [40, 360, 100, 390]);

    % 3) ModelReference alla pianta Simulink selezionata
    add_block('simulink/Ports & Subsystems/Model', [model_name '/Monza_Official_Plant'], ...
        'ModelName', plant_ref, ...
        'Position', [430, 100, 650, 260]);

    % 4) Unit Delay causali (0.033 s) in retroazione per rompere il loop algebrico
    add_block('simulink/Discrete/Unit Delay', [model_name '/Delay_PoseRef'], ...
        'SampleTime', 'Ts', ...
        'InitialCondition', '[-0.11, 0.106]', ...
        'Position', [480, 315, 530, 355]);

    add_block('simulink/Discrete/Unit Delay', [model_name '/Delay_VelRef'], ...
        'SampleTime', 'Ts', ...
        'InitialCondition', '[0, 0]', ...
        'Position', [480, 385, 530, 425]);

    % 5) MATLAB Function block: Stimatore (30 Hz) + FSM + FCL/Artstein + Quasi-SMC
    ctrl_blk = [model_name '/FCL_QuasiSMC_Controller'];
    add_block('simulink/User-Defined Functions/MATLAB Function', ctrl_blk, ...
        'Position', [180, 280, 360, 440]);

    rt = sfroot;
    chart = rt.find('-isa', 'Stateflow.EMChart', 'Path', ctrl_blk);
    chart.Script = build_embedded_controller_code();

    % 6) Outports per registrazione pulita su simOut.yout
    add_block('simulink/Sinks/Out1', [model_name '/Pose_Inercial'], ...
        'Port', '1', 'Position', [740, 115, 780, 135]);
    add_block('simulink/Sinks/Out1', [model_name '/Pose_Referencial'], ...
        'Port', '2', 'Position', [740, 170, 780, 190]);
    add_block('simulink/Sinks/Out1', [model_name '/Vel_Referencial'], ...
        'Port', '3', 'Position', [740, 225, 780, 245]);
    add_block('simulink/Sinks/Out1', [model_name '/U_cmd'], ...
        'Port', '4', 'Position', [740, 280, 780, 300]);
    add_block('simulink/Sinks/Out1', [model_name '/Est_Piso'], ...
        'Port', '5', 'Position', [740, 340, 780, 360]);

    % 7) Collegamenti
    % DIFICULTAD -> Plant(1) e Controller(3)
    add_line(model_name, 'DIFICULTAD/1', 'Monza_Official_Plant/1', 'autorouting', 'on');
    add_line(model_name, 'DIFICULTAD/1', 'FCL_QuasiSMC_Controller/3', 'autorouting', 'on');
    % K_rob -> Controller(4)
    add_line(model_name, 'K_rob/1', 'FCL_QuasiSMC_Controller/4', 'autorouting', 'on');

    % Plant outputs -> Outports & Unit Delays
    add_line(model_name, 'Monza_Official_Plant/1', 'Pose_Inercial/1', 'autorouting', 'on');
    add_line(model_name, 'Monza_Official_Plant/2', 'Pose_Referencial/1', 'autorouting', 'on');
    add_line(model_name, 'Monza_Official_Plant/3', 'Vel_Referencial/1', 'autorouting', 'on');

    add_line(model_name, 'Monza_Official_Plant/2', 'Delay_PoseRef/1', 'autorouting', 'on');
    add_line(model_name, 'Monza_Official_Plant/3', 'Delay_VelRef/1', 'autorouting', 'on');

    % Unit Delays -> Controller(1, 2)
    add_line(model_name, 'Delay_PoseRef/1', 'FCL_QuasiSMC_Controller/1', 'autorouting', 'on');
    add_line(model_name, 'Delay_VelRef/1',  'FCL_QuasiSMC_Controller/2', 'autorouting', 'on');

    % Controller outputs -> Plant(2) (U) e Outports diagnostica
    add_line(model_name, 'FCL_QuasiSMC_Controller/1', 'Monza_Official_Plant/2', 'autorouting', 'on');
    add_line(model_name, 'FCL_QuasiSMC_Controller/1', 'U_cmd/1', 'autorouting', 'on');
    add_line(model_name, 'FCL_QuasiSMC_Controller/2', 'Est_Piso/1', 'autorouting', 'on');

    save_system(model_name, model_path);
    close_system(model_name, 0);
    fprintf('Modello Simulink creato con successo: %s\n', model_path);
end

function code = build_embedded_controller_code()
% Codice MATLAB Coder compatibile per il blocco MATLAB Function in Simulink.
% Replica 1:1 shared/monza_state_estimator.m + monza_fsm_planner.m + fcl_qsmc_law.m.
    lines = {
        'function [u, piso_out] = fcn(pose_ref, vel_ref, dificultad, K_rob)'
        '%#codegen'
        '% Controllore anti-cheating a 2 livelli (Pietro):'
        '%   1) Stimatore di stato a 30 Hz (identico a shared/monza_state_estimator.m)'
        '%   2) FSM + Reference Governor + FCL/Artstein + Quasi-SMC discreto'
        ''
        'persistent prev_piso prev_in_caduta cand_piso cand_count'
        'if isempty(prev_piso)'
        '    prev_piso      = 1.0;'
        '    prev_in_caduta = false;'
        '    cand_piso      = 1.0;'
        '    cand_count     = 0.0;'
        'end'
        ''
        'x   = double(pose_ref(1));'
        'y   = double(pose_ref(2));'
        'dxt = double(vel_ref(1));'
        'dyt = double(vel_ref(2));'
        'dif = max(1, min(4, round(double(dificultad))));'
        ''
        '% --- 1) STIMATORE DI STATO ANTI-CHEATING (a 0.033 s) ---'
        'h_tracks = [0.1143, 0.0686, 0.0229, -0.0229, -0.0686, -0.1143, -0.1600];'
        'if dif == 1'
        '    x_right = [ 0.00000,  0.20646,  0.00000,  0.20639,  0.00000,  0.16726, -0.02554];'
        '    x_left  = [-0.11000,  0.00000, -0.21142,  0.00000, -0.19203,  0.00000, -0.12744];'
        'elseif dif == 2'
        '    x_right = [ 0.06211,  0.20646,  0.04969,  0.20639,  0.04406,  0.16726, -0.02554];'
        '    x_left  = [-0.11000, -0.04758, -0.21142, -0.04847, -0.19203, -0.05409, -0.12744];'
        'elseif dif == 3'
        '    x_right = [ 0.12394,  0.20646,  0.09924,  0.20639,  0.08803,  0.16726, -0.02554];'
        '    x_left  = [-0.10000, -0.09503, -0.21142, -0.09680, -0.19203, -0.10800, -0.12744];'
        'else'
        '    x_right = [ 0.12394,  0.20646,  0.14851,  0.20639,  0.13180,  0.16726, -0.02554];'
        '    x_left  = [-0.10000, -0.14224, -0.21142, -0.14488, -0.19203, -0.10800, -0.12744];'
        'end'
        ''
        'y_parab = -0.54 * x^2 + h_tracks;'
        'res = abs(y - y_parab);'
        'p0 = int32(prev_piso);'
        'min_res = res(p0);'
        'best_piso = double(p0);'
        'for idx = p0:int32(7)'
        '    if res(idx) < min_res'
        '        min_res = res(idx);'
        '        best_piso = double(idx);'
        '    end'
        'end'
        ''
        'vel_res = abs(dyt - (-1.08 * x * dxt));'
        'if prev_in_caduta'
        '    in_caduta = (min_res > 0.008) || (vel_res > 0.15 && abs(dxt) > 0.02);'
        'else'
        '    in_caduta = (min_res > 0.012) || (vel_res > 0.25 && abs(dxt) > 0.02);'
        'end'
        ''
        'piso = prev_piso;'
        'if ~in_caduta && (best_piso > prev_piso)'
        '    if best_piso == cand_piso'
        '        cand_count = cand_count + 1.0;'
        '    else'
        '        cand_piso  = best_piso;'
        '        cand_count = 1.0;'
        '    end'
        '    if cand_count >= 2.0'
        '        piso       = best_piso;'
        '        cand_count = 0.0;'
        '    end'
        'else'
        '    cand_piso  = prev_piso;'
        '    cand_count = 0.0;'
        'end'
        ''
        'prev_piso      = piso;'
        'prev_in_caduta = in_caduta;'
        'piso_out       = piso;'
        ''
        'pi_int = int32(piso);'
        'if pi_int == 1 || pi_int == 3 || pi_int == 5'
        '    dir_target =  1.0;'
        '    dist_exit  = x_right(pi_int) - x;'
        '    dist_wall  = x - x_left(pi_int);'
        'elseif pi_int == 2 || pi_int == 4 || pi_int == 6'
        '    dir_target = -1.0;'
        '    dist_exit  = x - x_left(pi_int);'
        '    dist_wall  = x_right(pi_int) - x;'
        'else'
        '    dir_target = 0.0;'
        '    dist_exit  = -0.07649 - x;'
        '    dist_wall  = min(x - x_left(7), x_right(7) - x);'
        'end'
        ''
        '% --- 2) LIVELLO ALTO: FSM + PIANIFICATORE ---'
        'v_cruise_mat = [ ...'
        '    0.28, 0.28, 0.28, 0.28, 0.26, 0.26; ...'
        '    0.26, 0.26, 0.26, 0.26, 0.24, 0.22; ...'
        '    0.24, 0.24, 0.22, 0.22, 0.18, 0.15; ...'
        '    0.24, 0.22, 0.22, 0.20, 0.16, 0.15];'
        'v_exit_mat = [ ...'
        '    0.20, 0.20, 0.20, 0.20, 0.18, 0.25; ...'
        '    0.16, 0.16, 0.16, 0.16, 0.14, 0.11; ...'
        '    0.14, 0.14, 0.12, 0.12, 0.10, 0.065; ...'
        '    0.14, 0.12, 0.12, 0.10, 0.08, 0.065];'
        'u_catch_mat = [ ...'
        '    0.12, -0.12,  0.12, -0.12,  0.12, -0.13; ...'
        '    0.15, -0.15,  0.15, -0.15,  0.16, -0.14; ...'
        '    0.16, -0.16,  0.18, -0.18,  0.20, -0.14; ...'
        '    0.16, -0.18,  0.18, -0.20,  0.22, -0.14];'
        ''
        'u_max      = pi / 4.0;'
        'x_center7  = -0.07649;'
        'x7_left    = -0.12744;'
        'x7_right   = -0.02554;'
        'd_approach = 0.09;'
        'd_wall_safe = 0.065;'
        'v_wall_rev  = 0.50;'
        ''
        'landing_pending = (~in_caduta) && (cand_count > 0.0) && (cand_piso > piso);'
        'use_override = false;'
        'u_override   = 0.0;'
        'mode_pos     = false;'
        'x_ref        = 0.0;'
        'v_ref        = 0.0;'
        ''
        'if (piso == 7.0) || (landing_pending && cand_piso == 7.0)'
        '    mode_pos = true;'
        '    x_pred = x + 0.22 * dxt;'
        '    if x_pred < (x7_left + 0.020) && dxt < -0.03'
        '        x_ref = x_center7 + 0.035;'
        '    elseif x_pred > (x7_right - 0.020) && dxt > 0.03'
        '        x_ref = x_center7 - 0.035;'
        '    else'
        '        x_ref = x_center7;'
        '    end'
        'elseif in_caduta'
        '    use_override = true;'
        '    p_idx = max(1, min(6, int32(piso)));'
        '    u_override = u_catch_mat(dif, p_idx);'
        'elseif landing_pending'
        '    p_next = max(1, min(6, int32(cand_piso)));'
        '    if p_next == 1 || p_next == 3 || p_next == 5'
        '        dir_next = 1.0;'
        '    else'
        '        dir_next = -1.0;'
        '    end'
        '    if (dxt * dir_next) < -0.05'
        '        v_ref = v_wall_rev * dir_next;'
        '    else'
        '        v_ref = v_cruise_mat(dif, p_next) * dir_next;'
        '    end'
        'else'
        '    p_idx = max(1, min(6, int32(piso)));'
        '    v_toward = dxt * dir_target;'
        '    if (p_idx == 1) && (abs(dxt) < 0.01) && (x < -0.105)'
        '        v_ref = v_cruise_mat(dif, 1);'
        '    elseif (dist_wall < d_wall_safe) && (v_toward < -0.04)'
        '        v_ref = v_wall_rev * dir_target;'
        '    elseif (p_idx == 6) && (dif >= 2) && (dist_exit <= 0.035) && (v_toward >= 0.055)'
        '        use_override = true;'
        '        u_override = u_catch_mat(dif, 6);'
        '    else'
        '        v_cr = v_cruise_mat(dif, p_idx);'
        '        v_ex = v_exit_mat(dif, p_idx);'
        '        if dist_exit <= d_approach'
        '            alpha = max(0.0, min(1.0, dist_exit / d_approach));'
        '            v_mag = v_ex + (v_cr - v_ex) * alpha;'
        '        else'
        '            v_mag = v_cr;'
        '        end'
        '        v_ref = v_mag * dir_target;'
        '    end'
        'end'
        ''
        '% --- 3) LIVELLO BASSO: FCL / ARTSTEIN + QUASI-SMC ---'
        'if use_override'
        '    u = max(-u_max, min(u_max, u_override));'
        '    return;'
        'end'
        ''
        'g      = 9.8;'
        'gamma  = 0.0223 / 0.007;'
        'lambda = 2.4;'
        'k_s    = 1.6;'
        'k_v    = 2.6;'
        'Phi    = 0.25;'
        'Phi_v  = 0.20;'
        ''
        'x_eff = max(-0.215, min(0.215, x + 0.165 * dxt));'
        'phi   = atan(-1.08 * x_eff);'
        ''
        'if mode_pos'
        '    e       = x - x_ref;'
        '    de      = dxt - v_ref;'
        '    s       = de + lambda * e;'
        '    a_fcl   = -lambda * de - k_s * s;'
        '    Phi_eff = Phi;'
        'else'
        '    s       = dxt - v_ref;'
        '    a_fcl   = -k_v * s;'
        '    Phi_eff = Phi_v;'
        'end'
        ''
        'if K_rob > 0.0'
        '    psi   = max(-1.0, min(1.0, s / Phi_eff));'
        '    a_rob = -K_rob * psi;'
        'else'
        '    a_rob = 0.0;'
        'end'
        ''
        'a_des = a_fcl + a_rob;'
        'w_nom = -(a_des + gamma * dxt) / g;'
        'w_min = sin(phi - u_max);'
        'w_max = sin(phi + u_max);'
        'w_sat = max(w_min, min(w_max, w_nom));'
        'u     = max(-u_max, min(u_max, asin(w_sat) - phi));'
        'end'
    };
    code = strjoin(lines, newline);
end
