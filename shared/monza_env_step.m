function [next_state, obs_raw, info] = monza_env_step(state, u_k, params)
% MONZA_ENV_STEP Esegue 1 passo decisionale di controllo (0.33 s = 10 sottostep).
%
%   [next_state, obs_raw, info] = monza_env_step(state, u_k, params)
%
% Contratto condiviso (INTERFACES.md):
%   - Mantiene costante l'ingresso u_k per 10 sottostep interni da Ts = 0.033 s
%     (modellando lo Zero-Order Hold a 3.03 Hz di TFM_SIMULACI_N1.slx).
%   - Controlla transizioni, urti, stiction e game-over a ogni sottostep.
%   - Supporta due modalita' via params.mode:
%       'simulink_match' : Forward Euler a Ts=0.033 s, equazione diretta in d2x,
%                          intersezione solver.m risolta con roots() (veloce).
%       'physics_exact'  : Eulero-Lagrange completo lungo l'arco ds con RK4,
%                          rotazione corretta in caduta e proiezione tangenziale
%                          esatta all'impatto.
%
% Input:
%   state  : struct generata da monza_reset(params) o dal passo precedente
%   u_k    : angolo disco comandato [rad] (positivo antiorario, negativo orario)
%   params : struct da monza_default_params(dificultad, mode)
%
% Output:
%   next_state : stato aggiornato al termine dello step da 0.33 s
%   obs_raw    : struct con pose_iner [1x2], pose_ref [1x2], vel_ref [1x2]
%   info       : struct con terminated, success, reason, sim_time, substeps_trace

    if nargin < 3 || isempty(params)
        params = monza_default_params();
    end

    % Assicura che i limiti geometrici corrispondano a params.dificultad
    if ~isfield(params, 'track_bounds')
        def = monza_default_params(params.dificultad, params.mode);
        params.track_bounds = def.track_bounds;
    end

    st = state;

    % Se l'episodio e' gia' terminato, restituisce lo stato congelato
    if st.terminated
        next_state = st;
        obs_raw = make_obs(st, params);
        info.terminated = st.terminated;
        info.success    = st.success;
        info.reason     = st.reason;
        info.sim_time   = st.sim_time;
        info.substeps_trace = [];
        return;
    end

    % 1) Saturazione e rate limiter opzionale
    u_cmd = max(-params.u_max, min(params.u_max, double(u_k)));
    if isfinite(params.du_max)
        du = max(-params.du_max, min(params.du_max, u_cmd - st.u_prev));
        u_cmd = st.u_prev + du;
    end
    st.u_prev = u_cmd;

    % Parametri fisici effettivi (inclusa eventuale Domain Randomization / OOD)
    Ts    = params.Ts;
    n_sub = params.substeps;
    g     = params.g;
    M     = params.M;
    c_v   = params.c_v * params.c_v_scale;
    V_0   = params.V_0 * params.v0_scale;
    is_exact = strcmpi(params.mode, 'physics_exact');

    % Prealloca traccia dei sottostep (utile per validate_sim e debug)
    trace_t    = zeros(n_sub, 1);
    trace_iner = zeros(n_sub, 2);
    trace_ref  = zeros(n_sub, 2);
    trace_vel  = zeros(n_sub, 2);
    trace_cont = zeros(n_sub, 1);
    trace_piso = zeros(n_sub, 1);
    n_exec = 0;

    % 2) Ciclo sui 10 sottostep interni (Ts = 0.033 s ciascuno)
    for j = 1:n_sub
        % In TFM_SIMULACI_N1.slx gli Outport leggono i DataStore a inizio passo
        % (prima di MAIN e Switch Case): registriamo la traccia nello stesso ordine.
        n_exec = j;
        trace_t(j)      = st.sim_time;
        trace_iner(j,:) = [st.xo, st.yo];
        trace_ref(j,:)  = [st.x,  st.y];
        trace_vel(j,:)  = [st.dxt, st.dyt];
        trace_cont(j)   = st.cont;
        trace_piso(j)   = st.piso;

        % Gestione eventuale ritardo di delay_steps campioni da Ts (test OOD)
        if params.delay_steps > 0
            st.u_delay_buf = [st.u_delay_buf(2:end), u_cmd];
            giro = st.u_delay_buf(1);
        else
            giro = u_cmd;
        end

        % Esegui un singolo passo discreto a Ts = 0.033 s
        st = step_single_Ts(st, giro, Ts, g, M, c_v, V_0, params, is_exact);

        % Avanzamento tempo (il primo sottostep corrisponde a t = 0)
        st.step_count = st.step_count + 1;
        st.sim_time   = st.step_count * Ts;

        if st.terminated
            break;
        end

        if st.sim_time >= params.max_time - 1e-9
            st.terminated = true;
            st.success    = false;
            st.reason     = 'timeout';
            break;
        end
    end

    next_state = st;
    obs_raw = make_obs(st, params);

    info.terminated = st.terminated;
    info.success    = st.success;
    info.reason     = st.reason;
    info.sim_time   = st.sim_time;
    info.u_applied  = u_cmd;

    sub.t         = trace_t(1:n_exec);
    sub.pose_iner = trace_iner(1:n_exec, :);
    sub.pose_ref  = trace_ref(1:n_exec, :);
    sub.vel_ref   = trace_vel(1:n_exec, :);
    sub.cont      = trace_cont(1:n_exec);
    sub.piso      = trace_piso(1:n_exec);
    info.substeps_trace = sub;
end

%% =========================================================================
%  SINGOLO SOTTOSTEP A Ts = 0.033 s
%  Replica l'ordine di esecuzione di TFM_SIMULACI_N1.slx:
%    1) Blocco MAIN (aggiorna ang_moneda, verifica uscite/urti/stiction)
%    2) Blocco Switch Case (cont = 100 | 0 | 1 | 2)
%  =========================================================================
function st = step_single_Ts(st, giro, Ts, g, M, c_v, V_0, params, is_exact)

    a = cos(giro);
    b = sin(giro);
    B = params.track_bounds;

    % Angolo tangente nel frame inerziale (formula di MAIN)
    denom_ang = a + 1.08 * b^2 * st.yo + 1.08 * a * b * st.xo;
    if abs(denom_ang) < 1e-9
        denom_ang = 1e-9;
    end
    st.ang_moneda = atan(-(-b + 1.08 * a * b * st.yo + 1.08 * a^2 * st.xo) / denom_ang);

    % Coordinate inerziali x degli estremi dei 7 binari ruotati di giro
    x_d = B.x_right * a - B.y_right * b;
    x_i = B.x_left  * a - B.y_left  * b;

    % ----------------------------------------------------------------------
    % PARTE A — Logica del blocco MAIN (transizioni macchina a stati)
    % ----------------------------------------------------------------------
    aux = 0;

    if st.cont == 0
        st.reset_caida = 0;
        st.timer_mov   = st.timer_mov + 1;

        p = st.piso;
        switch p
            case 1
                if st.xo >= x_d(1)
                    st.cont = 1;
                    aux = 1;
                    st.reset_caida = 0;
                elseif st.xo <= x_i(1)
                    if st.timer_mov > 10
                        st.cont = 100;
                        st.timer_mov = 0;
                    end
                    st.flag_ini = 1;
                    st.reset = 0;
                else
                    st.flag_ini = 0;
                end

            case {2, 4, 6}
                if st.xo <= x_i(p)
                    st.cont = 1;
                    aux = 1;
                    st.reset_caida = 0;
                elseif st.xo > x_d(p)
                    st.terminated = true;
                    st.success    = false;
                    st.reason     = 'crash';
                    return;
                end

            case {3, 5}
                if st.xo >= x_d(p)
                    st.cont = 1;
                    aux = 1;
                    st.reset_caida = 0;
                elseif st.xo < x_i(p)
                    st.terminated = true;
                    st.success    = false;
                    st.reason     = 'crash';
                    return;
                end

            case 7
                if ~is_exact && ~params.fix_piso67_bugs
                    % Modalita' forense 1:1 con il bug ufficiale di MAIN case 7
                    if st.xo >= x_i(7) || st.xo < x_d(7)
                        st.terminated = true;
                        st.success    = true;
                        st.reason     = 'goal';
                        return;
                    end
                else
                    % Finestra corretta del piano 7: [x7i, x7d]
                    if st.xo < x_i(7) || st.xo > x_d(7)
                        st.terminated = true;
                        st.success    = false;
                        st.reason     = 'crash';
                        return;
                    else
                        % Obiettivo raggiunto quando la moneta si stabilizza sul piano 7
                        st.timer_piso7 = st.timer_piso7 + 1;
                        if (st.timer_piso7 >= 10 && abs(st.dxt) < 0.05) || (st.timer_piso7 >= 30)
                            st.terminated = true;
                            st.success    = true;
                            st.reason     = 'goal';
                            return;
                        end
                    end
                end
        end

        % Salva condizioni iniziali di caduta libera
        if aux == 1
            st.vel_caida = max(sqrt(st.dxt^2 + st.dyt^2), 1e-4);
            st.ang_caida = st.ang_moneda;
            st.x_resp    = st.xo;
            st.y_resp    = st.yo;
            st.x_0_mov   = st.xo;
            st.y_0_mov   = st.yo;
            % Velocita' inerziale esatta per physics_exact
            st.vx_fall = st.dxt * a - st.dyt * b;
            st.vy_fall = st.dxt * b + st.dyt * a;
        end

        % Condizione di ingresso in attrito statico (cont == 2)
        if (st.cont == 0) && (st.dxt > -0.02) && (st.dxt < 0.02) && ...
           ((a * st.xo + b * st.yo) > (x_i(1) + 0.02)) && ...
           (st.ang_moneda < 0.01 && st.ang_moneda > -0.01)
            st.cont = 2;
            st.x_reposo = a * st.xo + b * st.yo;
            if st.piso == 7 && (is_exact || params.fix_piso67_bugs)
                st.terminated = true;
                st.success    = true;
                st.reason     = 'goal';
                return;
            end
        end

    elseif st.cont == 1
        st.reset_caida = 1;
        v_c = max(st.vel_caida, 1e-4);
        c_a = cos(st.ang_caida);
        if abs(c_a) < 1e-4, c_a = sign(c_a + eps) * 1e-4; end

        if is_exact
            % Angolo istantaneo della velocita' balistica in physics_exact
            if abs(st.vx_fall) > 1e-6
                st.ang_moneda_caida = atan(st.vy_fall / st.vx_fall);
            else
                st.ang_moneda_caida = -pi/2;
            end
        else
            st.ang_moneda_caida = atan(tan(st.ang_caida) - ...
                (g * (st.xo - st.x_resp)) / (v_c^2 * c_a^2));
        end

        % Controllo impatto sul binario inferiore
        hit_odd  = (st.xo >= st.x_choque) && any(st.piso == [1, 3, 5, 7]);
        hit_even = (st.xo <= st.x_choque) && any(st.piso == [2, 4, 6]);

        % Salvaguardia caduta fuori disco (se la moneta manca il binario)
        if st.yo < -0.26 || abs(st.xo) > 0.26
            st.terminated = true;
            st.success    = false;
            st.reason     = 'crash';
            return;
        end

        if hit_odd || hit_even
            st.cont = 0;
            st.piso = min(st.piso + 1, 7);
            st.x_0_mov = a * st.xo + b * st.yo;
            st.y_0_mov = a * st.yo - b * st.xo;

            if is_exact
                % Proiezione tangenziale anelastica esatta sul binario di arrivo
                yp = 2 * params.a_parab * st.x_0_mov; % -1.08 * x
                tx_iner = a - yp * b;
                ty_iner = b + yp * a;
                % v_t = (v_imp . t_hat) / sqrt(1 + yp^2) = (v_imp . [tx, ty]) / (1 + yp^2)
                st.dxt_0_mov = (st.vx_fall * tx_iner + st.vy_fall * ty_iner) / (1 + yp^2);
            else
                spd = sqrt(st.dxt^2 + st.dyt^2);
                if hit_odd
                    st.dxt_0_mov =  spd * cos(-st.ang_moneda_caida + giro);
                else
                    st.dxt_0_mov = -spd * cos( st.ang_moneda_caida - giro);
                end
            end

            st.timer_choque = 0;
            st.timer_mov    = 0;
            st.reset        = 0;
        end
    end

    % ----------------------------------------------------------------------
    % PARTE B — Switch Case Action Subsystem (cont = 100 | 0 | 1 | 2)
    % ----------------------------------------------------------------------
    switch st.cont
        case 100
            % Attesa iniziale sul piano 1 (Switch Case Action Subsystem)
            st.reset       = 0;
            st.reset_caida = 0;
            st.x  = -0.11;
            st.y  = params.a_parab * st.x^2 + params.h_tracks(1);
            st.xo = st.x * a - st.y * b;
            st.yo = st.x * b + st.y * a;

            if (st.flag_ini == 1) && (st.ang_moneda < 0.03)
                st.cont      = 0;
                st.x_0_mov   = -0.107;
                st.dxt_0_mov = V_0;
                st.reset     = 0;
            else
                st.cont    = 100;
                st.x_0_mov = -0.11;
                st.dxt     = 0.0;
                st.dyt     = 0.0;
            end

        case 0
            % Moto su binario (Switch Case Action Subsystem1)
            % Reset su fronte di discesa (o prima attivazione)
            falling_rst = (st.reset_prev > 0 && st.reset <= 0) || ~st.sub1_initialized;
            if falling_rst
                st.x_int   = st.x_0_mov;
                st.dxt_int = st.dxt_0_mov;
                st.sub1_initialized = true;
            end
            st.reset_prev  = st.reset;
            st.reset       = 1; % Constant in Subsystem1
            st.reset_caida = 0;

            % Uscita corrente degli integratori
            st.x   = st.x_int;
            st.dxt = st.dxt_int;
            st.y   = params.a_parab * st.x^2 + params.h_tracks(st.piso);
            st.dyt = 2 * params.a_parab * st.x * st.dxt;
            st.xo  = st.x * a - st.y * b;
            st.yo  = st.x * b + st.y * a;

            % Integrazione per il passo successivo
            if is_exact
                % Eulero-Lagrange completo lungo ds + RK4
                [st.x_int, st.dxt_int] = rk4_track_step( ...
                    st.x, st.dxt, giro, Ts, g, M, c_v, params.roll_inertia_factor);
            else
                % Forward Euler puro (TFM_SIMULACI_N1.slx)
                d2xt = (M * g * (-sin(atan(-1.08 * st.x) + giro)) - c_v * st.dxt) / M;
                st.x_int   = st.x   + Ts * st.dxt;
                st.dxt_int = st.dxt + Ts * d2xt;
            end

        case 1
            % Caduta libera balistica (Switch Case Action Subsystem2)
            falling_rst_c = (st.reset_caida_prev > 0 && st.reset_caida <= 0) || ~st.sub2_initialized;
            if falling_rst_c
                st.xo_int = st.x_0_mov;
                st.yo_int = st.y_0_mov;
                st.sub2_initialized = true;
            end
            st.reset_caida_prev = st.reset_caida;
            st.reset            = 0;
            st.reset_caida      = 1; % Constant2 in Subsystem2

            % Uscita corrente (in caduta Pose Referencial == Pose Inercial!)
            % Nota Simulink: in Subsystem2 la MATLAB Function 'caida' legge il
            % DataStore 'xo' prima che l'integratore scriva il nuovo valore.
            xo_prev_ds = st.xo;
            st.xo = st.xo_int;
            st.yo = st.yo_int;
            st.x  = st.xo;
            st.y  = st.yo;

            if is_exact
                % Moto balistico esatto: x_o(t+Ts), y_o(t+Ts)
                st.dxt = st.vx_fall;
                st.dyt = st.vy_fall;
                st.xo_int  = st.xo + Ts * st.vx_fall;
                st.yo_int  = st.yo + Ts * st.vy_fall - 0.5 * g * Ts^2;
                st.vy_fall = st.vy_fall - g * Ts;
            else
                % Equazione di caida di Subsystem2 + Forward Euler
                v_c = max(st.vel_caida, 1e-4);
                c_a = cos(st.ang_caida);
                if abs(c_a) < 1e-4, c_a = sign(c_a + eps) * 1e-4; end

                if any(st.piso == [1, 3, 5, 7])
                    dxt1 =  v_c * c_a;
                else
                    dxt1 = -v_c * c_a;
                end
                dyt1 = (tan(st.ang_caida) - g * (xo_prev_ds - st.x_resp) / (v_c^2 * c_a^2)) * dxt1;

                st.dxt = dxt1;
                st.dyt = dyt1;
                st.xo_int = st.xo + Ts * dxt1;
                st.yo_int = st.yo + Ts * dyt1;
            end

            % Risoluzione numerica punto di impatto (sostituisce syms/solve di solver.m)
            st.timer_choque = st.timer_choque + 1;
            [st.x_choque, st.y_choque] = solve_impact_fast( ...
                a, b, st, g, params, is_exact);

        case 2
            % Attrito statico di Coulomb (Switch Case Action Subsystem3)
            st.reset       = 0;
            st.reset_caida = 0;
            st.x   = st.x_reposo;
            st.y   = params.a_parab * st.x^2 + params.h_tracks(st.piso);
            st.dxt = 0.0;
            st.dyt = 0.0;
            st.xo  = st.x * a - st.y * b;
            st.yo  = st.x * b + st.y * a;

            if (st.ang_moneda < -0.02 || st.ang_moneda > 0.02)
                st.cont      = 0;
                st.x_0_mov   = st.x;
                st.dxt_0_mov = 0.0;
                st.reset     = 0;
                st.timer_mov = 0;
            end
    end
end

%% =========================================================================
%  RK4 PER EULERO-LAGRANGE COMPLETO LUNGO L'ARCO ds ('physics_exact')
%  =========================================================================
function [x_next, v_next] = rk4_track_step(x, v, u, dt, g, M, c_v, alpha)
    f = @(xx, vv) track_el_accel(xx, vv, u, g, M, c_v, alpha);

    k1x = v;                 k1v = f(x, v);
    k2x = v + 0.5*dt*k1v;    k2v = f(x + 0.5*dt*k1x, k2x);
    k3x = v + 0.5*dt*k2v;    k3v = f(x + 0.5*dt*k2x, k3x);
    k4x = v + dt*k3v;        k4v = f(x + dt*k3x, k4x);

    x_next = x + (dt / 6) * (k1x + 2*k2x + 2*k3x + k4x);
    v_next = v + (dt / 6) * (k1v + 2*k2v + 2*k3v + k4v);
end

function d2x = track_el_accel(x, dxt, u, g, M, c_v, alpha)
% Equazione di Eulero-Lagrange su y(x) = -0.54*x^2 + h_i ruotata di u:
%   d2x = -g*sin(phi(x)+u) / (alpha*sqrt(1+y'^2))
%         - (y'*y'' / (1+y'^2)) * dxt^2
%         - (c_v / (alpha*M)) * dxt
    yp   = -1.08 * x;
    ypp  = -1.08;
    metric = 1.0 + yp^2;
    phi  = atan(yp);

    d2x = -g * sin(phi + u) / (alpha * sqrt(metric)) ...
          - (yp * ypp / metric) * dxt^2 ...
          - (c_v / (alpha * M)) * dxt;
end

%% =========================================================================
%  RISOLUTORE NUMERICO PUNTO DI IMPATTO (roots() invece di syms/solve)
%  =========================================================================
function [x_ch, y_ch] = solve_impact_fast(a, b, st, g, params, is_exact)
    p = st.piso;
    is_odd = any(p == [1, 3, 5]);

    if is_odd
        x_ch = 10.0;
    else
        x_ch = -10.0;
    end
    y_ch = 0.0;

    if st.timer_choque < 2 || p >= 7
        return;
    end

    % Quota parabola del binario di atterraggio (piso + 1)
    h_next = params.h_tracks(p + 1);
    if ~is_exact && ~params.fix_piso67_bugs && (p == 6)
        % Replica fedele del bug di segno +0.16 in official_sim/solver.m
        h_next = +0.16;
    end

    d = st.x_resp;
    h = st.y_resp;

    if is_exact
        % Traiettoria balistica parametrica in s = x_c - d:
        %   y_c(s) = h + ta*s - K*s^2
        vx = st.vx_fall;
        if abs(vx) < 1e-4, vx = sign(vx + eps) * 1e-4; end
        ta = st.vy_fall / vx;
        K  = g / (2 * vx^2);

        % Rotazione inversa esatta nel frame del disco:
        %   x_ref = a*(s+d) + b*(h + ta*s - K*s^2)
        %   y_ref = -b*(s+d) + a*(h + ta*s - K*s^2)
        q_poly   = [-b*K, a + b*ta, a*d + b*h];
        lhs_poly = [-a*K, a*ta - b, a*h - b*d];
    else
        % Formula esatta di official_sim/solver.m (inclusa assenza parentesi su b)
        v_c = max(st.vel_caida, 1e-4);
        c_a = cos(st.ang_caida);
        if abs(c_a) < 1e-4, c_a = sign(c_a + eps) * 1e-4; end
        ta = tan(st.ang_caida);
        K  = g / (2 * v_c^2 * c_a^2);

        q_poly   = [-K,   a + b*ta, a*d + h];
        lhs_poly = [-a*K, a*ta - b, a*h - b*d];
    end

    % Equazione polinomiale di grado 4 in s = x_c - d:
    %   0.54 * q(s)^2 + lhs(s) - h_next = 0
    poly4 = 0.54 * conv(q_poly, q_poly) + [0, 0, lhs_poly] - [0, 0, 0, 0, h_next];

    % Rimuovi eventuali coefficienti iniziali quasi nulli per stabilita' numerica
    r = roots(poly4);
    if isempty(r)
        return;
    end

    % Selezione della radice di impatto
    if ~is_exact && ~params.fix_piso67_bugs
        % Modalita' forense 1:1 con official_sim/solver.m su MATLAB R2025b:
        % solve() restituisce le radici ordinate per valore assoluto crescente
        % e solver.m estrae rigidamente indice 3 (piani dispari) o 2 (piani pari).
        xc_all = real(r + d);
        [~, ord] = sort(abs(xc_all), 'ascend');
        xc_sorted = xc_all(ord);
        if is_odd
            x_ch = xc_sorted(min(3, numel(xc_sorted)));
        else
            x_ch = xc_sorted(min(2, numel(xc_sorted)));
        end
        s_sel = x_ch - d;
        y_ch = h + ta * s_sel - K * s_sel^2;
    else
        % Selezione fisica corretta (default simulink_match e physics_exact):
        % prima radice reale strettamente in avanti rispetto al punto di stacco.
        real_mask = abs(imag(r)) < 1e-5;
        s_real = real(r(real_mask));
        if is_odd
            cand = s_real(s_real > 1e-5);
            if ~isempty(cand)
                s_sel = min(cand);
                x_ch = d + s_sel;
                y_ch = h + ta * s_sel - K * s_sel^2;
            end
        else
            cand = s_real(s_real < -1e-5);
            if ~isempty(cand)
                s_sel = max(cand);
                x_ch = d + s_sel;
                y_ch = h + ta * s_sel - K * s_sel^2;
            end
        end
    end
end

%% =========================================================================
%  COSTRUZIONE OSSERVAZIONE UFFICIALE (con eventuale rumore OOD)
%  =========================================================================
function obs_raw = make_obs(st, params)
    pose_ref = [st.x, st.y];
    if params.noise_std > 0
        pose_ref = pose_ref + params.noise_std * randn(1, 2);
    end
    obs_raw.pose_iner = [st.xo, st.yo];
    obs_raw.pose_ref  = pose_ref;
    obs_raw.vel_ref   = [st.dxt, st.dyt];
end
