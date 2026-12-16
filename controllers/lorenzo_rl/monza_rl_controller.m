function u = monza_rl_controller(pose_ref, vel_ref, dificultad, est, u_prev, weights)
% MONZA_RL_CONTROLLER Legge di controllo neurale leggera (solo pesi Actor SAC).
%
%   u = monza_rl_controller(pose_ref, vel_ref, dificultad, est, u_prev)
%   u = monza_rl_controller(pose_ref, vel_ref, dificultad, est, u_prev, weights)
%
% Rispetta l'interfaccia comune di INTERFACES.md:
%   - Legge esclusivamente uscite ufficiali + stimatore condiviso + u_prev.
%   - Esegue il forward pass deterministico dell'Actor SAC (solo media tanh(mu))
%     in algebra lineare pura: nessuna dipendenza da RL Toolbox a runtime.

    persistent cached_weights

    if nargin < 5 || isempty(u_prev)
        u_prev = 0.0;
    end
    if nargin < 6 || isempty(weights)
        if isempty(cached_weights)
            this_dir = fileparts(mfilename('fullpath'));
            w_path = fullfile(this_dir, 'models', 'monza_sac_weights.mat');
            if ~exist(w_path, 'file')
                error('monza_rl_controller:missingWeights', ...
                      'File pesi non trovato: %s. Esegui prima train_monza_sac.', w_path);
            end
            s = load(w_path, 'weights');
            cached_weights = s.weights;
        end
        weights = cached_weights;
    end

    % 1) Vettore di osservazione normalizzato [10 x 1] (identico al training)
    obs = monza_rl_build_obs(pose_ref, vel_ref, est, u_prev, dificultad, weights.cfg);

    % 2) Forward pass MLP 128 -> 128 -> 1 (ReLU + tanh squashing SAC)
    h1 = max(0.0, weights.W1 * obs + weights.b1);
    h2 = max(0.0, weights.W2 * h1  + weights.b2);
    mu = weights.W_mu * h2 + weights.b_mu;

    a_det = tanh(mu);
    u = max(-weights.u_max, min(weights.u_max, weights.u_max * a_det));
end
