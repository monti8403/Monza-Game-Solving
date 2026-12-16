function [u, dbg] = fcl_qsmc_law(x, dxt, ref, cfg)
% FCL_QSMC_LAW Legge di controllo non lineare di Livello Basso (FCL/Artstein + Quasi-SMC).
%
%   [u, dbg] = fcl_qsmc_law(x, dxt, ref, cfg)
%
% Sintesi teorica (Sistemas No Lineales — Master UPM):
%   1) Dinamica nominale del binario (INTERFACES.md):
%        d2x = -g * sin(phi(x) + u) - gamma * dxt + d(x, dxt, t)
%      con phi(x) = atan(-1.08 * x), gamma = c_v / M.
%   2) Trasformazione esatta dell'ingresso (virtual input w):
%        w = sin(phi(x) + u)   <=>   u = asin(w) - phi(x)
%      Poiche' |phi(x)| <= 0.2245 rad e |u| <= u_max = pi/4, si ha sempre
%      |phi(x) + u| <= 1.0099 rad < pi/2 (invertibilita' globale esatta).
%   3) Funzione di Controllo Lyapunov (FCL / Artstein) su superficie s:
%        - mode = 'pos': e = x - x_ref, de = dxt - v_ref, s = de + lambda*e
%          V(s) = 0.5 * s^2  =>  dV/dt = s * (-g*w - gamma*dxt - a_ref + lambda*de + d)
%          a_fcl = a_ref - lambda * de - k_s * s
%        - mode = 'vel': s = dxt - v_ref
%          a_fcl = a_ref - k_v * s
%   4) Termine robusto continuo (Quasi-SMC, flag ablation cfg.K_rob):
%        a_rob = -K_rob * psi(s / Phi)   (K_rob = 0 => FCL puro)
%      Strato limite Phi > 0 elimina il chattering sotto ZOH 0.33 s
%      (Funzione Descrittiva: N(A) limitato a 1/Phi invece di 4M/(pi*A) -> inf).
%   5) Saturazione esatta dipendente dallo stato:
%        w_sat in [sin(phi(x) - u_max), sin(phi(x) + u_max)]
%      garantisce corrispondenza esatta con |u| <= u_max (nessun mismatch).
%
% Input:
%   x, dxt : posizione [m] e velocita' [m/s] nel frame del disco (uscite ufficiali)
%   ref    : struct con campi:
%              .mode  : 'pos' (default) oppure 'vel'
%              .x_ref : posizione desiderata [m] (usata se mode == 'pos')
%              .v_ref : velocita' desiderata [m/s] (default 0)
%              .a_ref : accelerazione feedforward [m/s^2] (default 0)
%   cfg    : struct da pietro_controller_params()
%
% Output:
%   u      : angolo del disco comandato [rad], garantito in [-u_max, +u_max]
%   dbg    : struct diagnostica (e, de, s, V_lyap, a_fcl, a_rob, w_sat, sat_active)

    if nargin < 4 || isempty(cfg)
        cfg = pietro_controller_params();
    end

    % Default campi di ref
    if ~isfield(ref, 'mode')  || isempty(ref.mode),  ref.mode  = 'pos'; end
    if ~isfield(ref, 'x_ref') || isempty(ref.x_ref), ref.x_ref = 0.0;   end
    if ~isfield(ref, 'v_ref') || isempty(ref.v_ref), ref.v_ref = 0.0;   end
    if ~isfield(ref, 'a_ref') || isempty(ref.a_ref), ref.a_ref = 0.0;   end

    % 1) Pendenza della parabola (con compensazione ZOH al punto medio se attiva)
    %    x_eff = x + zoh_lead * dxt (con zoh_lead = 0.5*Ts_u = 0.165 s)
    %    All'equilibrio (dxt = 0) x_eff = x e phi_eff = phi(x) esattamente.
    zoh_lead = 0.0;
    if isfield(cfg, 'zoh_lead'), zoh_lead = cfg.zoh_lead; end
    x_lim = 0.215;
    if isfield(cfg, 'x_mid_max'), x_lim = cfg.x_mid_max; end
    x_eff = max(-x_lim, min(x_lim, x + zoh_lead * dxt));
    phi   = atan(2.0 * cfg.a_parab * x_eff); % atan(-1.08 * x_eff)

    % 2) Errore, superficie s e accelerazione nominale FCL (Artstein)
    if strcmpi(ref.mode, 'vel')
        e       = 0.0;
        de      = dxt - ref.v_ref;
        s       = de;
        a_fcl   = ref.a_ref - cfg.k_v * s;
        Phi_eff = cfg.Phi_v;
    else
        e       = x - ref.x_ref;
        de      = dxt - ref.v_ref;
        s       = de + cfg.lambda * e;
        a_fcl   = ref.a_ref - cfg.lambda * de - cfg.k_s * s;
        Phi_eff = cfg.Phi;
    end

    % 3) Termine robusto Quasi-SMC (ablation flag esplicito: K_rob = 0 vs K_rob > 0)
    if cfg.K_rob > 0.0
        if Phi_eff <= 0.0
            % SMC ideale discontinuo (solo per test di chattering / Funz. Descrittiva)
            psi = sign(s);
        elseif strcmpi(cfg.rob_shape, 'tanh')
            psi = tanh(s / Phi_eff);
        else
            % Strato limite lineare a tratti sat(s / Phi)
            psi = max(-1.0, min(1.0, s / Phi_eff));
        end
        a_rob = -cfg.K_rob * psi;
    else
        psi   = 0.0;
        a_rob = 0.0;
    end

    % 4) Inversione dinamica esatta sul virtual input w = sin(phi(x) + u)
    a_des = a_fcl + a_rob;
    w_nom = -(a_des + cfg.gamma * dxt) / cfg.g;

    % 5) Saturazione esatta dipendente dallo stato per |u| <= u_max
    w_min = sin(phi - cfg.u_max);
    w_max = sin(phi + cfg.u_max);
    w_sat = max(w_min, min(w_max, w_nom));
    sat_active = (w_nom < w_min) || (w_nom > w_max);

    % 6) Inversione trigonometrica esatta + clamp numerico di sicurezza
    u = asin(w_sat) - phi;
    u = max(-cfg.u_max, min(cfg.u_max, u));

    % 7) Diagnostica per analisi Lyapunov, ablation e grafici
    dbg.e          = e;
    dbg.de         = de;
    dbg.s          = s;
    dbg.V_lyap     = 0.5 * s^2;
    dbg.phi        = phi;
    dbg.psi        = psi;
    dbg.a_fcl      = a_fcl;
    dbg.a_rob      = a_rob;
    dbg.a_des      = a_des;
    dbg.w_min      = w_min;
    dbg.w_max      = w_max;
    dbg.w_nom      = w_nom;
    dbg.w_sat      = w_sat;
    dbg.sat_active = sat_active;
end
