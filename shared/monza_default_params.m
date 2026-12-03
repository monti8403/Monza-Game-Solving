function params = monza_default_params(dificultad, mode)
% MONZA_DEFAULT_PARAMS Restituisce i parametri condivisi del sistema Monza.
%
%   params = monza_default_params()
%   params = monza_default_params(dificultad, mode)
%
% Input opzionali:
%   dificultad : livello {1, 2, 3, 4} (default: 1)
%   mode       : 'simulink_match' (default) oppure 'physics_exact'
%
% Riferimento: INTERFACES.md (ground truth da official_sim/TFM_SIMULACI_N1.slx).

    if nargin < 1 || isempty(dificultad)
        dificultad = 1;
    end
    if nargin < 2 || isempty(mode)
        mode = 'simulink_match';
    end

    % --- Campionamento e controllo (ZOH a Ts*10 = 0.33 s) ---
    params.Ts       = 0.033;      % Passo interno integratore [s]
    params.substeps = 10;         % Sottostep per ogni passo di controllo (0.33 s)
    params.dt_ctrl  = params.Ts * params.substeps;

    params.dificultad = dificultad;
    params.mode       = mode;     % 'simulink_match' | 'physics_exact'

    % --- Limiti comuni di attuazione ---
    params.u_max  = pi / 4;       % Saturazione angolo disco [rad] (+/- 45 deg)
    params.du_max = Inf;          % Rate limiter per step di 0.33 s (Inf = disattivo)

    % --- Costanti fisiche nominali (TFM_SIMULACI_N1.slx) ---
    params.g   = 9.8;             % Gravita' [m/s^2]
    params.M   = 0.007;           % Massa moneta [kg]
    params.c_v = 0.0223;          % Attrito viscoso nominale [N*s/m]
    params.V_0 = 0.05;            % Velocita' iniziale stacco piano 1 [m/s]

    % Fattore inerzia rotazionale in 'physics_exact':
    %   1.0 = punto materiale scorrevole
    %   1.5 = disco pieno che rotola senza strisciare (1 + I/(M*R^2) = 3/2)
    params.roll_inertia_factor = 1.0;

    % Correzione dei 2 bug oggettivi del simulatore ufficiale su Piano 6->7:
    %   1) solver.m case 6 usa +0.16 invece di -0.16
    %   2) MAIN case 7 usa (xo >= x7i || xo < x7d), sempre vero a u ~ 0
    % true  (default): corregge entrambi i bug (consigliato per training/test)
    % false (forense): replica esattamente TFM_SIMULACI_N1.slx per validate_sim
    params.fix_piso67_bugs = true;

    % --- Parametri OOD & Domain Randomization (Fase 4 / RL) ---
    params.c_v_scale   = 1.0;     % Fattore moltiplicativo su c_v (es. 0.7..1.3)
    params.v0_scale    = 1.0;     % Fattore moltiplicativo su V_0 (es. 0.8..1.2)
    params.noise_std   = 0.0;     % Dev. std rumore gaussiano su Pose Referencial [m]
    params.delay_steps = 0;       % Ritardo in campioni da Ts (0 o 1 = 33 ms)
    params.max_time    = 25.0;    % Timeout episodio [s]

    % --- Geometria dei 7 binari parabolici: y_i(x) = a_parab * x^2 + h(i) ---
    params.a_parab = -0.54;
    params.h_tracks = [0.1143, 0.0686, 0.0229, -0.0229, -0.0686, -0.1143, -0.1600];

    % Estremi [x_i, y_i] (sinistro) e [x_d, y_d] (destro) nel frame del disco
    % estratti direttamente da MAIN di TFM_SIMULACI_N1.slx.
    % In coordinate inerziali: x_rot = x_ref*cos(u) - y_ref*sin(u)
    params.track_bounds = get_track_bounds(dificultad);
end

function B = get_track_bounds(dificultad)
% Restituisce B.x_left, B.y_left, B.x_right, B.y_right [7 x 1]
    switch dificultad
        case 1
            x_right = [ 0.00000;  0.20646;  0.00000;  0.20639;  0.00000;  0.16726; -0.02554];
            y_right = [ 0.11429;  0.04555;  0.02286; -0.04587; -0.06857; -0.08757; -0.16035];
            x_left  = [-0.11000;  0.00000; -0.21142;  0.00000; -0.19203;  0.00000; -0.12744];
            y_left  = [ 0.10920;  0.06857; -0.00198; -0.02286; -0.08846; -0.11429; -0.16871];
        case 2
            x_right = [ 0.06211;  0.20646;  0.04969;  0.20639;  0.04406;  0.16726; -0.02554];
            y_right = [ 0.11223;  0.04555;  0.02154; -0.04587; -0.06961; -0.08757; -0.16035];
            x_left  = [-0.11000; -0.04758; -0.21142; -0.04847; -0.19203; -0.05409; -0.12744];
            y_left  = [ 0.10920;  0.06799; -0.00198; -0.02411; -0.08846; -0.11585; -0.16871];
        case 3
            x_right = [ 0.12394;  0.20646;  0.09924;  0.20639;  0.08803;  0.16726; -0.02554];
            y_right = [ 0.10605;  0.04555;  0.01759; -0.04587; -0.07271; -0.08757; -0.16035];
            x_left  = [-0.10000; -0.09503; -0.21142; -0.09680; -0.19203; -0.10800; -0.12744];
            y_left  = [ 0.10920;  0.06374; -0.00198; -0.02787; -0.08846; -0.12053; -0.16871];
        case 4
            x_right = [ 0.12394;  0.20646;  0.14851;  0.20639;  0.13180;  0.16726; -0.02554];
            y_right = [ 0.10605;  0.04555;  0.01102; -0.04587; -0.07789; -0.08757; -0.16035];
            x_left  = [-0.10000; -0.14224; -0.21142; -0.14488; -0.19203; -0.10800; -0.12744];
            y_left  = [ 0.10920;  0.05771; -0.00198; -0.03412; -0.08846; -0.12053; -0.16871];
        otherwise
            error('monza_default_params:invalidDifficulty', ...
                  'dificultad deve essere 1, 2, 3 o 4.');
    end

    B.x_left  = x_left;
    B.y_left  = y_left;
    B.x_right = x_right;
    B.y_right = y_right;
end
