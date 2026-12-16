function [u_cmd, piso_est] = monza_rl_simulink_step(pose_ref, vel_ref, dificultad, sim_time, noise_std)
% MONZA_RL_SIMULINK_STEP Wrapper stateful a 30 Hz per il blocco Simulink RL SAC.
%
%   [u_cmd, piso_est] = monza_rl_simulink_step(pose_ref, vel_ref, dificultad, sim_time, noise_std)
%
% Richiamata dal blocco MATLAB Function dentro Monza_rl_simulink.slx a ogni
% passo Ts = 0.033 s:
%   1) Resetta lo stato interno automaticamente a inizio simulazione (sim_time < 1e-6).
%   2) Aggiorna shared/monza_state_estimator.m a 30 Hz usando solo uscite ufficiali
%      (100% anti-cheating, nessun accesso ai DataStore interni).
%   3) Calcola il nuovo comando u_cmd tramite monza_rl_controller.m (pesi congelati
%      models/monza_sac_weights.mat) ogni 10 campioni (0.33 s, allineato allo ZOH
%      interno di TFM_SIMULACI_N1.slx).
%   4) Supporta noise_std > 0 per il test OOD su Simulink (INTERFACES.md, Metrica 5).

    persistent weights est u_prev u_hold step_cnt

    % Carica i pesi congelati una sola volta (zero dipendenza dal RL Toolbox)
    if isempty(weights)
        this_dir  = fileparts(mfilename('fullpath'));
        repo_root = fileparts(fileparts(this_dir));
        shared_dir = fullfile(repo_root, 'shared');
        if isempty(strfind(path, shared_dir)) %#ok<STREMP>
            addpath(shared_dir);
        end
        s = load(fullfile(this_dir, 'models', 'monza_sac_weights.mat'), 'weights');
        weights = s.weights;
    end

    if nargin < 5 || isempty(noise_std)
        noise_std = 0.0;
    end

    pr = double(pose_ref(:)');
    vr = double(vel_ref(:)');
    dif = round(double(dificultad(1)));

    % Eventuale rumore gaussiano OOD su Pose Referencial
    if noise_std > 0
        pr = pr + noise_std * randn(1, 2);
    end

    % Reset automatico all'inizio di ogni nuova simulazione Simulink
    if isempty(step_cnt) || sim_time < 1e-6
        est      = monza_state_estimator(pr, vr, dif, []);
        u_prev   = 0.0;
        u_hold   = monza_rl_controller(pr, vr, dif, est, u_prev, weights);
        u_prev   = u_hold;
        step_cnt = 1;
    else
        est = monza_state_estimator(pr, vr, dif, est);
        if mod(step_cnt, 10) == 0
            u_hold = monza_rl_controller(pr, vr, dif, est, u_prev, weights);
            u_prev = u_hold;
        end
        step_cnt = step_cnt + 1;
    end

    u_cmd    = double(u_hold);
    piso_est = double(est.piso);
end
