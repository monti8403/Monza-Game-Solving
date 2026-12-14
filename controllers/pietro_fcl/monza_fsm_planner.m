function [ref, fsm_state, u_override] = monza_fsm_planner(pose_ref, vel_ref, dificultad, est, prev_fsm, cfg)
% MONZA_FSM_PLANNER Livello Alto: Macchina a Stati Finiti (FSM) + Pianificatore.
%
%   [ref, fsm_state, u_override] = monza_fsm_planner(pose_ref, vel_ref, dificultad, est, prev_fsm, cfg)
%
% Regola Anti-Cheating (INTERFACES.md):
%   Usa ESCLUSIVAMENTE le uscite ufficiali (pose_ref, vel_ref), dificultad e la
%   stima est prodotta da shared/monza_state_estimator.m (mai i DataStore interni).
%
% Stati FSM:
%   'WAIT_LAUNCH'      : stacco iniziale da cont == 100 su Piano 1
%   'WALL_PROTECT'     : frenata decisa se atterrato vicino al muro chiuso con v verso il muro
%   'CRUISE_TRACK'     : avanzamento controllato a v_cruise verso l'uscita del piano
%   'APPROACH_EXIT'    : rampa verso v_exit(piso, dificultad) prima del bordo di caduta
%   'FREE_FALL_CATCH'  : caduta libera (est.in_caduta == true) -> u_catch dedicato
%   'LANDING_DEBOUNCE' : gestisce il 1o campione dopo l'atterraggio in cui in_caduta
%                        torna false mentre est.piso attende n_confirm = 2 campioni
%                        (evita l'inversione spuria di dir_target su est.piso vecchio)
%   'GOAL_STABILIZE'   : stato dedicato su Piano 7 con Reference Governor per frenata
%                        di sicurezza dentro la finestra [-0.12744, -0.02554] m
%
% Output:
%   ref        : struct riferimento per fcl_qsmc_law ('mode', 'x_ref', 'v_ref', 'a_ref')
%   fsm_state  : stringa nome dello stato attivo
%   u_override : NaN se attivo il Livello Basso FCL+Quasi-SMC, altrimenti comando diretto [rad]

    if nargin < 6 || isempty(cfg)
        cfg = pietro_controller_params();
    end
    if nargin < 5 || isempty(prev_fsm)
        prev_fsm = 'WAIT_LAUNCH'; %#ok<NASGU>
    end

    x   = pose_ref(1);
    dxt = vel_ref(1);
    dif = max(1, min(4, round(dificultad)));

    ref = struct('mode', 'vel', 'x_ref', 0.0, 'v_ref', 0.0, 'a_ref', 0.0);
    u_override = NaN;

    % Rilevazione caso limite debounce di monza_state_estimator.m:
    % Al 1o campione di atterraggio in_caduta e' gia' false ma piso resta al piano
    % precedente finche' cand_count < n_confirm (2).
    landing_pending = (~est.in_caduta) && (est.cand_count > 0) && (est.cand_piso > est.piso);

    % 1) STATO DEDICATO PIANO 7 (traguardo): stabilizzazione con Reference Governor dolce
    if (est.piso == 7) || (landing_pending && est.cand_piso == 7)
        fsm_state = 'GOAL_STABILIZE';
        ref.mode  = 'pos';
        ref.v_ref = 0.0;
        ref.a_ref = 0.0;

        % Reference Governor dentro la finestra [-0.12744, -0.02554]:
        % resta al 100% dentro la legge FCL+Quasi-SMC (niente bang-bang), ma sposta
        % leggermente x_ref verso l'interno se x_pred si avvicina a un bordo.
        x_pred = x + 0.22 * dxt;
        if x_pred < (cfg.x7_left + 0.020) && dxt < -0.03
            ref.x_ref = cfg.x_center7 + 0.035; % -0.0415 m (richiamo deciso a destra dentro FCL+QSMC)
        elseif x_pred > (cfg.x7_right - 0.020) && dxt > 0.03
            ref.x_ref = cfg.x_center7 - 0.035; % -0.1115 m (richiamo deciso a sinistra dentro FCL+QSMC)
        else
            ref.x_ref = cfg.x_center7;
        end
        return;
    end

    % 2) CADUTA LIBERA: prepara angolo di ricezione u_catch per il binario inferiore
    if est.in_caduta
        fsm_state  = 'FREE_FALL_CATCH';
        p_idx      = max(1, min(6, est.piso));
        u_override = cfg.u_catch_mat(dif, p_idx);
        return;
    end

    % 3) DEBOUNCE ATTERRAGGIO (1 campione): usa subito la direzione del piano candidato
    if landing_pending
        fsm_state = 'LANDING_DEBOUNCE';
        p_next    = max(1, min(6, est.cand_piso));
        dir_next  = floor_direction(p_next);
        % Se la moneta sta ancora andando verso il muro chiuso del nuovo piano, frena forte
        if (dxt * dir_next) < -0.05
            v_cmd = cfg.v_wall_rev;
        else
            v_cmd = cfg.v_cruise_mat(dif, p_next);
        end
        ref.mode  = 'vel';
        ref.v_ref = v_cmd * dir_next;
        return;
    end

    % 4) ATTESA STACCO INIZIALE (Piano 1 da fermo a x ~ -0.11 m)
    p = max(1, min(6, est.piso));
    if (p == 1) && (abs(dxt) < 0.01) && (x < -0.105)
        fsm_state = 'WAIT_LAUNCH';
        ref.mode  = 'vel';
        ref.v_ref = cfg.v_cruise_mat(dif, 1);
        return;
    end

    % 5) PROTEZIONE MURO CHIUSO (dopo atterraggio su piani 2..6):
    % Se la moneta e' vicina al muro chiuso e si muove ancora verso di esso, frena subito!
    v_toward_exit = dxt * est.dir_target;
    if (est.dist_wall < cfg.d_wall_safe) && (v_toward_exit < -0.04)
        fsm_state = 'WALL_PROTECT';
        ref.mode  = 'vel';
        ref.v_ref = cfg.v_wall_rev * est.dir_target;
        return;
    end

    % 6) PRE-CATCH PREDITTIVO ZOH (0.33 s):
    % La caduta dura ~0.10 s (< Ts_u = 0.33 s), quindi la moneta puo' uscire e atterrare
    % nello stesso passo ZOH. Se e' sul bordo di uscita (dist_exit <= 3.5 cm) con quantita'
    % di moto sufficiente a cadere, pre-inclina il disco in frenata per il Piano 7!
    if (p == 6 && dif >= 2 && est.dist_exit <= 0.035 && v_toward_exit >= 0.055)
        fsm_state  = 'PRE_EXIT_CATCH';
        u_override = cfg.u_catch_mat(dif, 6); % usa direttamente u_catch calibrato (-0.14..-0.16 rad)
        return;
    end

    % 7) MOTO SU BINARIO 1..6: Crociera o Approccio controllato all'uscita
    v_cr = cfg.v_cruise_mat(dif, p);
    v_ex = cfg.v_exit_mat(dif, p);

    if est.dist_exit <= cfg.d_approach
        fsm_state = 'APPROACH_EXIT';
        alpha = max(0.0, min(1.0, est.dist_exit / cfg.d_approach));
        v_mag = v_ex + (v_cr - v_ex) * alpha;
    else
        fsm_state = 'CRUISE_TRACK';
        v_mag = v_cr;
    end

    ref.mode  = 'vel';
    ref.v_ref = v_mag * est.dir_target;
end

function d = floor_direction(piso)
    if any(piso == [1, 3, 5])
        d = +1.0;
    elseif any(piso == [2, 4, 6])
        d = -1.0;
    else
        d = 0.0;
    end
end
