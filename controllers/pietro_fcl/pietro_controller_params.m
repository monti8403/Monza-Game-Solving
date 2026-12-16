function cfg = pietro_controller_params(K_rob_override)
% PIETRO_CONTROLLER_PARAMS Parametri del controllore non lineare a 2 livelli
% (FCL / Artstein + Quasi-SMC discreto + FSM) per il gioco Monza.
%
%   cfg = pietro_controller_params()
%   cfg = pietro_controller_params(K_rob_override)
%
% Fonti e giustificazioni (INTERFACES.md & Fase 2):
%   - Ground truth TFM_SIMULACI_N1.slx:
%       d2x = -g * sin(phi(x) + u) - (c_v/M) * dxt
%       phi(x) = atan(-1.08 * x),  g = 9.8 m/s^2,  c_v/M = 3.185714 s^-1
%   - Campionamento ZOH in ingresso: Ts_u = 10 * Ts = 0.33 s (3.03 Hz)
%   - Saturazione comune concordata: u_max = pi/4 rad (+/- 45 deg)
%   - Bound esatto sul virtual input w = sin(phi(x) + u):
%       w_sat in [sin(phi(x) - u_max), sin(phi(x) + u_max)]
%     con |phi(x)|_max = 0.2245 rad => autorita' simmetrica garantita |w| <= 0.5320.
%   - Ablation flag obbligatorio:
%       K_rob = 0   => FCL / Feedback Linearization puro
%       K_rob > 0   => FCL + Quasi-SMC continuo (strato limite Phi)

    % --- 1) Parametri fisici nominali (Fase 2 / INTERFACES.md) ---
    cfg.g       = 9.8;              % Gravita' [m/s^2]
    cfg.M       = 0.007;            % Massa moneta [kg]
    cfg.c_v     = 0.0223;           % Attrito viscoso nominale [N*s/m]
    cfg.gamma   = cfg.c_v / cfg.M;  % Smorzamento c_v/M = 3.185714 s^-1
    cfg.a_parab = -0.54;            % Coeff. parabola y_i(x) = a_parab*x^2 + h_i
    cfg.Ts      = 0.033;            % Passo base Simulink [s]
    cfg.Ts_u    = 0.33;             % Passo ZOH ingresso U [s]
    cfg.u_max   = pi / 4;           % Saturazione ingresso comune [rad]

    % --- 2) Livello Basso: FCL / Artstein + Quasi-SMC discreto ---
    % Dimensionati tenendo conto del polo instabile a sella (lambda_1 = +2.03 rad/s)
    % e del limite di stabilita' discreta sotto ZOH a Ts_u = 0.33 s (f_Nyq = 1.515 Hz).
    % Dinamica nominale (K_rob = 0):
    %   s = de + lambda * e,   a_fcl = a_ref - lambda * de - k_s * s
    %   => k_p = lambda * k_s,  k_d = lambda + k_s
    cfg.lambda    = 2.4;            % Pendenza superficie s = de + lambda*e [s^-1]
    cfg.k_s       = 1.6;            % Guadagno di raggiungimento FCL su s [s^-1]
    cfg.k_v       = 2.6;            % Guadagno FCL in modalita' pura velocita' [s^-1]

    % Termine robusto continuo (Quasi-SMC) con ablation flag esplicito:
    % Dentro lo strato limite |s| < Phi, il guadagno equivalente su s e' k_s + K_rob/Phi.
    % Scelto insieme alla compensazione ZOH (zoh_lead) in modo che entrambi gli
    % autovalori discreti a 10 sottostep restino ben dentro il cerchio unitario
    % senza poli negativi dominanti ne' chattering a 1.5 Hz.
    cfg.K_rob     = 0.55;           % Ampiezza termine robusto [m/s^2] (0 = FCL puro)
    cfg.Phi       = 0.25;           % Spessore strato limite (tracking pos.) [m/s]
    cfg.Phi_v     = 0.20;           % Spessore strato limite (tracking vel.) [m/s]
    cfg.rob_shape = 'sat';          % 'sat' (default, Funz. Descrittiva) | 'tanh'

    % Compensazione ZOH al punto medio della pendenza phi(x + 0.5*Ts_u*dxt):
    % Elimina il bias di accelerazione inter-campione +0.5*1.08*g*Ts_u*dxt (~1.75*dxt)
    % dovuto al fatto che u resta congelato per 0.33 s mentre la parabola curva.
    % All'equilibrio (dxt = 0) coincide esattamente con phi(x).
    cfg.zoh_lead  = 0.5 * cfg.Ts_u; % 0.165 s (0 = nessuna compensazione ZOH)
    cfg.x_mid_max = 0.215;          % Clamp raggio disco [m] => |phi_eff| <= 0.228 rad < pi/4

    if nargin >= 1 && ~isempty(K_rob_override)
        cfg.K_rob = double(K_rob_override);
    end

    % --- 3) Livello Alto: parametri FSM + Pianificatore (Livello 1) ---
    cfg.x_center7  = 0.5 * (-0.12744 + (-0.02554)); % Centro finestra Piano 7: -0.07649 m
    cfg.x7_left    = -0.12744;      % Limite sinistro Piano 7 [m]
    cfg.x7_right   = -0.02554;      % Limite destro Piano 7 [m]
    cfg.d_approach = 0.09;          % Distanza dall'uscita per rampa v_cruise -> v_exit [m]
    cfg.d_wall_safe = 0.065;        % Soglia protezione muro chiuso dopo atterraggio [m]
    cfg.v_wall_rev  = 0.50;         % Riferimento inversione di emergenza lontano dal muro [m/s]

    % Matrici [4 difficolta' x 6 piani] per crociera, uscita controllata e ricezione in caduta.
    % Giustificazione fisica (margini geometrici da monza_default_params.m):
    %   - Diff. 1-2: margini ampi sui piani 1..5; su Diff. 1 Piano 6 esce a x = 0.000 m
    %     (2.55 cm a destra della finestra Piano 7 [-0.12744, -0.02554]) => serve v_exit ~ 0.25 m/s.
    %   - Diff. 3-4: margini decrescenti fino a 3.55 cm (Piano 5->6) e 1.94 cm (Piano 6->7)
    %     => v_exit ridotte progressivamente per garantire atterraggio robusto anche in OOD.
    cfg.v_cruise_mat = [ ...
        0.28, 0.28, 0.28, 0.28, 0.26, 0.26; ... % Diff. 1
        0.26, 0.26, 0.26, 0.26, 0.24, 0.22; ... % Diff. 2
        0.24, 0.24, 0.22, 0.22, 0.18, 0.15; ... % Diff. 3
        0.24, 0.22, 0.22, 0.20, 0.16, 0.15  ... % Diff. 4
    ];

    cfg.v_exit_mat = [ ...
        0.20, 0.20, 0.20, 0.20, 0.18, 0.25; ... % Diff. 1 (Piano 6: centro finestra 7)
        0.16, 0.16, 0.16, 0.16, 0.14, 0.11; ... % Diff. 2
        0.14, 0.14, 0.12, 0.12, 0.10, 0.065; ... % Diff. 3 (Piano 6: margine 1.94 cm!)
        0.14, 0.12, 0.12, 0.10, 0.08, 0.065  ... % Diff. 4 (Piano 6: margine 1.94 cm!)
    ];

    % Angolo di ricezione u_catch [rad] durante FREE_FALL_CATCH [4 diff x 6 piani]:
    %   - Uscita da piano dispari (1,3,5 -> moto +x): u > 0 (antiorario) frena verso sinistra.
    %   - Uscita da piano pari (2,4,6 -> moto -x): u < 0 (orario) frena verso destra.
    %   - Su Piano 6->7: l'angolo di equilibrio al centro finestra x_center7 = -0.07649 e'
    %     u_eq7 = -phi(x_center7) = -0.0824 rad. Scegliendo u_catch in [-0.16, -0.13] rad
    %     si allarga il margine sinistro del Piano 7 anche con c_v -30% e ritardo 33 ms,
    %     restando ampiamente sotto la soglia (-0.25 rad) di rilancio verso il bordo destro.
    cfg.u_catch_mat = [ ...
        +0.12, -0.12, +0.12, -0.12, +0.12, -0.13; ... % Diff. 1
        +0.15, -0.15, +0.15, -0.15, +0.16, -0.14; ... % Diff. 2
        +0.16, -0.16, +0.18, -0.18, +0.20, -0.14; ... % Diff. 3
        +0.16, -0.18, +0.18, -0.20, +0.22, -0.14  ... % Diff. 4
    ];
end
