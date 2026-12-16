function [x_choque, y_choque, x_choque_m] = solver_fixed(a, b, v, ang_pos, x_resp, y_resp, piso, timer_choque)
% SOLVER_FIXED Versione corretta e compatibile MATLAB R2025b di official_sim/solver.m.
%
% Correzioni chirurgiche rispetto a official_sim/solver.m (stessa fisica/polinomio):
%   1) Bug R2017b -> R2025b: sostituisce syms/solve + indice fisso pto_choque(3,1)/(2,1)
%      con roots() sul medesimo polinomio di 4o grado, selezionando la prima radice
%      reale strettamente in avanti (s > 0 sui piani dispari, s < 0 sui piani pari).
%      Vantaggi: 100% deterministico in R2025b e ~100x piu' veloce in Simulink.
%   2) Bug oggettivo case 6 (riga 39 di official_sim/solver.m): quota binario 7
%      corretta da +0.16 a -0.16 m (coerente con salida() in TFM_SIMULACI_N1.slx).
%
% Riferimento: INTERFACES.md e shared/monza_env_step.m (fix_piso67_bugs = true).

    x_choque_m = zeros(4, 1);
    is_odd = (piso == 1 || piso == 3 || piso == 5);
    if is_odd
        x_choque = 10.0;
    elseif (piso == 2 || piso == 4 || piso == 6)
        x_choque = -10.0;
    else
        x_choque = 10.0;
    end
    y_choque = 0.0;

    if timer_choque < 2 || piso < 1 || piso > 6
        return;
    end

    % Quote dei binari di arrivo (piso 1->2 .. 6->7): case 6 corretto a -0.16!
    h_next_vec = [0.0686, 0.0229, -0.0229, -0.0686, -0.1143, -0.1600];
    h_next = h_next_vec(piso);

    d = x_resp;
    h = y_resp;
    g = 9.8;

    v_safe = max(abs(v), 1e-4);
    ca = cos(ang_pos);
    if abs(ca) < 1e-4
        ca = sign(ca + eps) * 1e-4;
    end
    ta = tan(ang_pos);
    K  = g / (2.0 * v_safe^2 * ca^2);

    % Espansione esatta in s = xc - d del polinomio di official_sim/solver.m:
    %   LHS(s) = -b*(s+d) + a*(ta*s - K*s^2 + h)
    %   U(s)   =  a*(s+d) + b*ta*s - K*s^2 + h
    %   RHS(s) = -0.54 * U(s)^2 + h_next
    %   poly4(s) = 0.54 * U(s)^2 + LHS(s) - h_next = 0
    u2 = -K;
    u1 = a + b * ta;
    u0 = a * d + h;

    l2 = -a * K;
    l1 = a * ta - b;
    l0 = a * h - b * d;

    c4 = 0.54 * (u2^2);
    c3 = 0.54 * (2.0 * u2 * u1);
    c2 = 0.54 * (u1^2 + 2.0 * u2 * u0) + l2;
    c1 = 0.54 * (2.0 * u1 * u0) + l1;
    c0 = 0.54 * (u0^2) + l0 - h_next;

    r = roots([c4, c3, c2, c1, c0]);
    if isempty(r)
        return;
    end

    xc_all = real(r + d);
    n_fill = min(4, numel(xc_all));
    x_choque_m(1:n_fill) = xc_all(1:n_fill);

    % Selezione fisica corretta: prima radice reale strettamente in avanti
    real_mask = abs(imag(r)) < 1e-5;
    s_real = real(r(real_mask));
    if is_odd
        cand = s_real(s_real > 1e-5);
        if ~isempty(cand)
            s_sel    = min(cand);
            x_choque = d + s_sel;
            y_choque = h + ta * s_sel - K * s_sel^2;
        end
    else
        cand = s_real(s_real < -1e-5);
        if ~isempty(cand)
            s_sel    = max(cand);
            x_choque = d + s_sel;
            y_choque = h + ta * s_sel - K * s_sel^2;
        end
    end
end
