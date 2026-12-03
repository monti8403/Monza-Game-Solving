function est = monza_state_estimator(pose_ref, vel_ref, dificultad, prev_est)
% MONZA_STATE_ESTIMATOR Stima piano, caduta e distanze usando SOLO uscite ufficiali.
%
%   est = monza_state_estimator(pose_ref, vel_ref, dificultad, prev_est)
%
% Regola Anti-Cheating (INTERFACES.md):
%   Legge esclusivamente pose_ref = [x, y], vel_ref = [dxt, dyt], dificultad
%   e la stima precedente prev_est (nessun accesso ai DataStore interni).
%
% Output (struct est):
%   est.piso       : piano stimato in {1..7} (monotono non decrescente)
%   est.in_caduta  : true se la moneta e' in caduta libera tra due binari
%   est.dist_exit  : distanza con segno dall'estremo di uscita del piano (>0 prima di uscire)
%   est.dist_wall  : distanza con segno dal lato chiuso/crash (>0 dentro il binario)
%   est.dir_target : +1 piani dispari (1,3,5), -1 piani pari (2,4,6), 0 piano 7
%   est.min_res    : residuo verticale minimo dalle 7 parabole [m]
%   est.cand_piso  : memoria interna debounce cambio piano
%   est.cand_count : contatore campioni consecutivi sul piano candidato

    % Geometria condivisa dei 7 binari: y_i(x) = -0.54*x^2 + h_i
    h_tracks = [0.1143, 0.0686, 0.0229, -0.0229, -0.0686, -0.1143, -0.1600];
    [x_left, x_right] = track_x_limits(dificultad);

    x = pose_ref(1);
    y = pose_ref(2);
    % vel_ref disponibile per eventuali controlli futuri di coerenza cinematica
    dxt = vel_ref(1);
    dyt = vel_ref(2);

    % Soglie fisiche (i binari sono spaziati di Delta_h = 0.0457 m):
    %   - eps_enter : soglia per dichiarare caduta libera
    %   - eps_exit  : soglia piu' stretta (isteresi) per confermare l'atterraggio
    eps_enter = 0.012;   % 1.2 cm (robusta al rumore OOD fino a ~3 mm)
    eps_exit  = 0.008;   % 0.8 cm
    n_confirm = 2;       % campioni consecutivi richiesti per confermare un cambio piano

    % 1) Residui verticali rispetto alle 7 parabole nel frame del disco
    y_parab = -0.54 * x^2 + h_tracks;
    res = abs(y - y_parab);

    % Stato precedente (inizializzazione automatica al primo campione)
    if nargin < 4 || isempty(prev_est)
        prev_piso       = 1;
        prev_in_caduta  = false;
        cand_piso       = 1;
        cand_count      = 0;
    else
        prev_piso       = prev_est.piso;
        prev_in_caduta  = prev_est.in_caduta;
        cand_piso       = prev_est.cand_piso;
        cand_count      = prev_est.cand_count;
    end

    % 2) Ricerca del miglior piano ammissibile (la moneta puo' solo scendere: piso >= prev_piso)
    valid_res = res(prev_piso:7);
    [min_res, rel_idx] = min(valid_res);
    best_piso = prev_piso + rel_idx - 1;

    % Verifica cinematica ausiliaria: sul binario vale dyt = -1.08 * x * dxt
    vel_res = abs(dyt - (-1.08 * x * dxt));

    % 3) Rilevazione caduta libera con isteresi sul residuo minimo ammissibile
    if prev_in_caduta
        % Resta in caduta finche' non atterra vicino a una parabola inferiore
        in_caduta = (min_res > eps_exit) || (vel_res > 0.15 && abs(dxt) > 0.02);
    else
        % Entra in caduta se si allontana da tutte le parabole ammissibili
        in_caduta = (min_res > eps_enter) || (vel_res > 0.25 && abs(dxt) > 0.02);
    end

    % 4) Aggiornamento piano con filtro anti-falso positivo (debounce)
    piso = prev_piso;
    if ~in_caduta && (best_piso > prev_piso)
        if best_piso == cand_piso
            cand_count = cand_count + 1;
        else
            cand_piso  = best_piso;
            cand_count = 1;
        end
        if cand_count >= n_confirm
            piso       = best_piso;
            cand_count = 0;
        end
    else
        cand_piso  = prev_piso;
        cand_count = 0;
    end

    % 5) Distanze geometriche con segno rispetto al piano stimato
    if any(piso == [1, 3, 5])
        % Piani dispari: moto verso destra (+x), uscita su x_right, muro su x_left
        dir_target = +1;
        dist_exit  = x_right(piso) - x;
        dist_wall  = x - x_left(piso);
    elseif any(piso == [2, 4, 6])
        % Piani pari: moto verso sinistra (-x), uscita su x_left, muro su x_right
        dir_target = -1;
        dist_exit  = x - x_left(piso);
        dist_wall  = x_right(piso) - x;
    else
        % Piano 7 (traguardo): centro finestra tra x7i e x7d
        dir_target = 0;
        x_center7  = 0.5 * (x_left(7) + x_right(7));
        dist_exit  = x_center7 - x;
        dist_wall  = min(x - x_left(7), x_right(7) - x);
    end

    % Output struct (campi fissi per compatibilita' con Simulink MATLAB Function)
    est.piso       = piso;
    est.in_caduta  = in_caduta;
    est.dist_exit  = dist_exit;
    est.dist_wall  = dist_wall;
    est.dir_target = dir_target;
    est.min_res    = min_res;
    est.cand_piso  = cand_piso;
    est.cand_count = cand_count;
end

function [x_left, x_right] = track_x_limits(dificultad)
% Estremi x nel frame del disco per i 4 livelli di difficolta' (da MAIN)
    switch dificultad
        case 1
            x_right = [ 0.00000,  0.20646,  0.00000,  0.20639,  0.00000,  0.16726, -0.02554];
            x_left  = [-0.11000,  0.00000, -0.21142,  0.00000, -0.19203,  0.00000, -0.12744];
        case 2
            x_right = [ 0.06211,  0.20646,  0.04969,  0.20639,  0.04406,  0.16726, -0.02554];
            x_left  = [-0.11000, -0.04758, -0.21142, -0.04847, -0.19203, -0.05409, -0.12744];
        case 3
            x_right = [ 0.12394,  0.20646,  0.09924,  0.20639,  0.08803,  0.16726, -0.02554];
            x_left  = [-0.10000, -0.09503, -0.21142, -0.09680, -0.19203, -0.10800, -0.12744];
        otherwise % case 4
            x_right = [ 0.12394,  0.20646,  0.14851,  0.20639,  0.13180,  0.16726, -0.02554];
            x_left  = [-0.10000, -0.14224, -0.21142, -0.14488, -0.19203, -0.10800, -0.12744];
    end
end
