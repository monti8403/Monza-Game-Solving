function [u, ctrl_state, dbg] = pietro_controller_step(pose_ref, vel_ref, dificultad, est, ctrl_state, cfg)
% PIETRO_CONTROLLER_STEP Interfaccia comune del controllore a 2 livelli di Pietro.
%
%   [u, ctrl_state, dbg] = pietro_controller_step(pose_ref, vel_ref, dificultad, est, ctrl_state, cfg)
%
% Contratto condiviso (INTERFACES.md Sezione 3.C):
%   - Chiamabile ogni Ts_u = 0.33 s (o collegabile alla porta U di Monza_simulacion.slx
%     con stimatore aggiornato a Ts = 0.033 s a monte dello ZOH).
%   - Ingressi: pose_ref [1x2], vel_ref [1x2], dificultad in {1..4}, est da
%     shared/monza_state_estimator.m, memoria interna ctrl_state, parametri cfg.
%   - Uscita: u [rad] garantito entro [-u_max, +u_max] con u_max = pi/4.
%   - Ablation flag: cfg.K_rob = 0 (FCL puro) vs cfg.K_rob > 0 (FCL + Quasi-SMC).

    if nargin < 6 || isempty(cfg)
        cfg = pietro_controller_params();
    end
    if nargin < 5 || isempty(ctrl_state)
        ctrl_state = struct('fsm_state', 'WAIT_LAUNCH', 'u_prev', 0.0);
    end

    % Livello Alto: FSM + Pianificatore
    [ref, fsm_state, u_override] = monza_fsm_planner( ...
        pose_ref, vel_ref, dificultad, est, ctrl_state.fsm_state, cfg);

    % Livello Basso: FCL / Artstein + Quasi-SMC (o u_catch diretto in caduta)
    if ~isnan(u_override)
        u = max(-cfg.u_max, min(cfg.u_max, u_override));
        law_dbg = struct('e', 0, 'de', 0, 's', 0, 'V_lyap', 0, ...
            'phi', atan(2*cfg.a_parab*pose_ref(1)), 'psi', 0, ...
            'a_fcl', 0, 'a_rob', 0, 'a_des', 0, ...
            'w_min', 0, 'w_max', 0, 'w_nom', 0, 'w_sat', 0, 'sat_active', false);
    else
        [u, law_dbg] = fcl_qsmc_law(pose_ref(1), vel_ref(1), ref, cfg);
    end

    % Aggiorna memoria interna del controllore
    ctrl_state.fsm_state = fsm_state;
    ctrl_state.u_prev    = u;

    % Diagnostica combinata
    dbg           = law_dbg;
    dbg.fsm_state = fsm_state;
    dbg.ref       = ref;
    dbg.u_cmd     = u;
end
