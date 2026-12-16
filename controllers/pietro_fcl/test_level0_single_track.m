%% TEST_LEVEL0_SINGLE_TRACK — Validazione Livello 0 (Singolo Binario)
% Verifica il controllore non lineare di Livello Basso (FCL/Artstein + Quasi-SMC)
% direttamente su shared/monza_env_step.m (ZOH 0.33 s, 10 sottostep Forward Euler).
%
% Test eseguiti:
%   0) Analisi stabilita' discreta (autovalori 10-sottostep su cerchio unitario)
%      per K_rob = 0, K_rob > 0 (dentro strato limite) e perturbazioni c_v +/-30%.
%   1) L0.1: Stabilizzazione dell'equilibrio instabile a sella x_ref = 0 (Piano 1, Diff. 3)
%      con confronto FCL puro (K_rob = 0), FCL+Quasi-SMC (K_rob > 0) e SMC ideale (Phi = 0).
%   2) L0.2: Inseguimento a gradini multipli di posizione su Piano 1 (Diff. 3).
%   3) L0.3: Regolazione controllata della velocita' di uscita v_ref su Piano 1 (Diff. 3).
%   4) L0.4: Ablation study OOD (K_rob = 0 vs K_rob > 0):
%      c_v -30%, c_v +30%, physics_exact (alpha=1.0 e alpha=1.5), rumore 2mm + ritardo 33ms.
%
% Nota Anti-Cheating: la legge di controllo legge SOLO obs_raw.pose_ref e obs_raw.vel_ref.

clear; clc; close all;

this_dir  = fileparts(mfilename('fullpath'));
repo_root = fileparts(fileparts(this_dir));
addpath(this_dir);
addpath(fullfile(repo_root, 'shared'));

results_dir = fullfile(this_dir, 'results');
if ~exist(results_dir, 'dir'), mkdir(results_dir); end

cfg_fcl  = pietro_controller_params(0.0);    % Ablation A: FCL / FBL puro (K_rob = 0)
cfg_qsmc = pietro_controller_params();       % Ablation B: FCL + Quasi-SMC (K_rob > 0)
cfg_smc  = cfg_qsmc;                         % Confronto SMC ideale discontinuo (Phi = 0)
cfg_smc.Phi = 0.0;

fprintf('=========================================================================\n');
fprintf(' LIVELLO 0 — TEST CONTROLLORE FCL/ARTSTEIN + QUASI-SMC SU SINGOLO BINARIO\n');
fprintf('=========================================================================\n');
fprintf(' Parametri: lambda=%.2f, k_s=%.2f, k_v=%.2f, K_rob=%.2f, Phi=%.2f (%s), u_max=pi/4\n\n', ...
    cfg_qsmc.lambda, cfg_qsmc.k_s, cfg_qsmc.k_v, cfg_qsmc.K_rob, cfg_qsmc.Phi, cfg_qsmc.rob_shape);

%% =========================================================================
%  TEST 0 — Stabilita' Discreta (Mappa a 10 Sottostep ZOH Ts_u = 0.33 s)
%  =========================================================================
fprintf('[TEST 0] Autovalori discreti della mappa ZOH a 10 sottostep (equilibrio x = 0)\n');
ev_ol = compute_zoh_poles(0, 0, 1.0, cfg_fcl);
fprintf('         Anello aperto (u = 0)         : |z| = [%.3f, %.3f]  (INSTABILE: z1 = %.3f)\n', ...
    abs(ev_ol(1)), abs(ev_ol(2)), real(ev_ol(1)));

for cv_sc = [0.7, 1.0, 1.3]
    ev_0 = compute_zoh_poles(cfg_fcl.lambda, cfg_fcl.k_s, cv_sc, cfg_fcl);
    ks_eff = cfg_qsmc.k_s + cfg_qsmc.K_rob / cfg_qsmc.Phi;
    ev_r = compute_zoh_poles(cfg_qsmc.lambda, ks_eff, cv_sc, cfg_qsmc);
    fprintf('         c_v x %.1f | FCL (K_rob=0)     : max|z| = %.3f  (z = [%.3f%+.3fi, %.3f%+.3fi])\n', ...
        cv_sc, max(abs(ev_0)), real(ev_0(1)), imag(ev_0(1)), real(ev_0(2)), imag(ev_0(2)));
    fprintf('         c_v x %.1f | Quasi-SMC (|s|<Phi): max|z| = %.3f  (z = [%.3f%+.3fi, %.3f%+.3fi])\n', ...
        cv_sc, max(abs(ev_r)), real(ev_r(1)), imag(ev_r(1)), real(ev_r(2)), imag(ev_r(2)));
end
fprintf('\n');

%% =========================================================================
%  TEST L0.1 — Stabilizzazione Equilibrio a Sella x_ref = 0 (Piano 1, Diff. 3)
%  =========================================================================
% Piano 1 su Diff. 3: x in [-0.1000, +0.12394] (include x = 0 con ampio margine)
ref_saddle = @(t) struct('mode', 'pos', 'x_ref', 0.0, 'v_ref', 0.0, 'a_ref', 0.0);
p_nom = monza_default_params(3, 'simulink_match');

res_s_fcl  = run_single_track_sim(p_nom, ref_saddle, cfg_fcl,  5.0);
res_s_qsmc = run_single_track_sim(p_nom, ref_saddle, cfg_qsmc, 5.0);
res_s_smc  = run_single_track_sim(p_nom, ref_saddle, cfg_smc,  5.0);

fprintf('[TEST L0.1] Stabilizzazione equilibrio a sella x_ref = 0 (Piano 1, Diff. 3)\n');
print_pos_metrics('FCL puro (K_rob = 0)',        res_s_fcl,  0.0);
print_pos_metrics('FCL + Quasi-SMC (K_rob > 0)', res_s_qsmc, 0.0);
print_pos_metrics('SMC ideale (Phi = 0, sign)',  res_s_smc,  0.0);
fprintf('\n');

%% =========================================================================
%  TEST L0.2 — Inseguimento Multi-Setpoint su Singolo Binario (Piano 1, Diff. 3)
%  =========================================================================
ref_steps = @(t) make_step_ref(t);
res_t_fcl  = run_single_track_sim(p_nom, ref_steps, cfg_fcl,  7.5);
res_t_qsmc = run_single_track_sim(p_nom, ref_steps, cfg_qsmc, 7.5);

rmse_t_fcl  = sqrt(mean((res_t_fcl.x  - res_t_fcl.x_ref).^2));
rmse_t_qsmc = sqrt(mean((res_t_qsmc.x - res_t_qsmc.x_ref).^2));

fprintf('[TEST L0.2] Inseguimento multi-setpoint (-0.05 -> +0.06 -> -0.02 m, 7.5 s)\n');
fprintf('            FCL puro (K_rob = 0)        : RMSE(x) = %.4f m | max|u| = %.3f rad | jitter = %.2f rad/s | piso_max = %d\n', ...
    rmse_t_fcl, max(abs(res_t_fcl.u_cmd)), res_t_fcl.jitter, max(res_t_fcl.piso));
fprintf('            FCL + Quasi-SMC (K_rob > 0) : RMSE(x) = %.4f m | max|u| = %.3f rad | jitter = %.2f rad/s | piso_max = %d\n\n', ...
    rmse_t_qsmc, max(abs(res_t_qsmc.u_cmd)), res_t_qsmc.jitter, max(res_t_qsmc.piso));

%% =========================================================================
%  TEST L0.3 — Regolazione Controllata della Velocita' di Uscita (mode = 'vel')
%  =========================================================================
fprintf('[TEST L0.3] Regolazione velocita'' controllata verso uscita x_exit = +0.12394 m (Piano 1, Diff. 3)\n');
v_targets = [0.12, 0.20, 0.28];
vel_traces = cell(numel(v_targets), 1);

for i = 1:numel(v_targets)
    vt = v_targets(i);
    ref_v = @(t) struct('mode', 'vel', 'x_ref', 0.0, 'v_ref', vt, 'a_ref', 0.0);
    rv_0 = run_single_track_sim(p_nom, ref_v, cfg_fcl,  3.5, true);
    rv_r = run_single_track_sim(p_nom, ref_v, cfg_qsmc, 3.5, true);
    vel_traces{i} = rv_r;
    fprintf('            v_ref = %.2f m/s | FCL: v_exit = %.4f m/s (err %+.4f) | Quasi-SMC: v_exit = %.4f m/s (err %+.4f)\n', ...
        vt, rv_0.v_exit, rv_0.v_exit - vt, rv_r.v_exit, rv_r.v_exit - vt);
end
fprintf('\n');

%% =========================================================================
%  TEST L0.4 — Ablation Study OOD (K_rob = 0 vs K_rob > 0) su Sella x_ref = 0
%  =========================================================================
scenarios = {
    'Nominale (simulink_match)',      @() monza_default_params(3, 'simulink_match');
    'OOD: c_v -30% (x0.7)',           @() set_field(monza_default_params(3, 'simulink_match'), 'c_v_scale', 0.7);
    'OOD: c_v +30% (x1.3)',           @() set_field(monza_default_params(3, 'simulink_match'), 'c_v_scale', 1.3);
    'OOD: physics_exact (alpha=1.0)', @() set_field(monza_default_params(3, 'physics_exact'), 'roll_inertia_factor', 1.0);
    'OOD: physics_exact (alpha=1.5)', @() set_field(monza_default_params(3, 'physics_exact'), 'roll_inertia_factor', 1.5);
    'OOD: noise 2mm + delay 33ms',    @() set_noise_delay(monza_default_params(3, 'simulink_match'), 0.002, 1);
};

fprintf('[TEST L0.4] Ablation OOD su stabilizzazione x_ref = 0 (5.0 s, Piano 1 Diff. 3)\n');
fprintf('  %-30s | %-28s | %-28s\n', 'Scenario', 'FCL puro (K_rob = 0)', 'FCL + Quasi-SMC (K_rob > 0)');
fprintf('  %s\n', repmat('-', 1, 92));

ood_err_fcl  = zeros(size(scenarios, 1), 1);
ood_err_qsmc = zeros(size(scenarios, 1), 1);
ood_res_alpha15_fcl  = [];
ood_res_alpha15_qsmc = [];

for s_idx = 1:size(scenarios, 1)
    sc_name = scenarios{s_idx, 1};
    p_sc    = scenarios{s_idx, 2}();

    rng(42); % seed deterministico per confronto equo sul rumore
    r0 = run_single_track_sim(p_sc, ref_saddle, cfg_fcl,  5.0);
    rng(42);
    rr = run_single_track_sim(p_sc, ref_saddle, cfg_qsmc, 5.0);

    % Errore a regime negli ultimi 1.5 s (t >= 3.5 s)
    ss0 = abs(r0.x(r0.t >= 3.5));
    ssr = abs(rr.x(rr.t >= 3.5));
    e_ss0 = mean(ss0);  if isempty(ss0), e_ss0 = NaN; end
    e_ssr = mean(ssr);  if isempty(ssr), e_ssr = NaN; end
    ok0 = (max(r0.piso) == 1) && ~r0.crashed;
    okr = (max(rr.piso) == 1) && ~rr.crashed;

    ood_err_fcl(s_idx)  = e_ss0;
    ood_err_qsmc(s_idx) = e_ssr;

    if contains(sc_name, 'alpha=1.5')
        ood_res_alpha15_fcl  = r0;
        ood_res_alpha15_qsmc = rr;
    end

    fprintf('  %-30s | e_ss=%.4fm rms_u=%.3f ok=%d | e_ss=%.4fm rms_u=%.3f ok=%d\n', ...
        sc_name, e_ss0, r0.rms_u, ok0, e_ssr, rr.rms_u, okr);
end
fprintf('\n');

%% =========================================================================
%  GRAFICI RIASSUNTIVI LIVELLO 0 (tema chiaro pronto per memoria)
%  =========================================================================
fig = figure('Visible', 'off', 'Color', 'w', 'Position', [80 80 1320 860]);
try
    fig.Theme = 'light';
catch
    % Compatibilita' con versioni MATLAB precedenti a R2025a
end

% 1) Stabilizzazione a sella x_ref = 0 (FCL vs Quasi-SMC vs SMC discontinuo)
subplot(2, 2, 1);
plot(res_s_fcl.t,  res_s_fcl.x,  'b-',  'LineWidth', 1.8); hold on;
plot(res_s_qsmc.t, res_s_qsmc.x, 'r-',  'LineWidth', 1.8);
plot(res_s_smc.t,  res_s_smc.x,  'k--', 'LineWidth', 1.2);
yline(0, 'g:', 'LineWidth', 1.4);
grid on; xlabel('Tempo [s]'); ylabel('Posizione x [m]');
title('L0.1: Stabilizzazione equilibrio a sella x_{ref} = 0');
legend('FCL puro (K_{rob}=0)', 'FCL + Quasi-SMC (K_{rob}>0)', 'SMC ideale (\Phi=0, chattering)', 'x_{ref}=0', 'Location', 'southeast');

% 2) Comandi u(t) e funzione di Lyapunov V(s) su L0.1
subplot(2, 2, 2);
stairs(res_s_fcl.t_u,  res_s_fcl.u_cmd,  'b-',  'LineWidth', 1.6); hold on;
stairs(res_s_qsmc.t_u, res_s_qsmc.u_cmd, 'r-',  'LineWidth', 1.6);
stairs(res_s_smc.t_u,  res_s_smc.u_cmd,  'k--', 'LineWidth', 1.1);
yline( cfg_qsmc.u_max, 'm:', 'LineWidth', 1.0);
yline(-cfg_qsmc.u_max, 'm:', 'LineWidth', 1.0);
grid on; xlabel('Tempo [s]'); ylabel('Comando u [rad]');
title('L0.1: Segnale di controllo ZOH (0.33 s) — Effetto strato limite \Phi');
legend('FCL puro', 'FCL + Quasi-SMC', 'SMC ideale (\Phi=0)', '\pm \pi/4', 'Location', 'northeast');

% 3) Inseguimento multi-setpoint (L0.2)
subplot(2, 2, 3);
plot(res_t_qsmc.t, res_t_qsmc.x_ref, 'k--', 'LineWidth', 1.5); hold on;
plot(res_t_fcl.t,  res_t_fcl.x,      'b-',  'LineWidth', 1.6);
plot(res_t_qsmc.t, res_t_qsmc.x,     'r-',  'LineWidth', 1.8);
grid on; xlabel('Tempo [s]'); ylabel('Posizione x [m]');
title(sprintf('L0.2: Tracking multi-setpoint (RMSE FCL=%.4fm, QSMC=%.4fm)', rmse_t_fcl, rmse_t_qsmc));
legend('x_{ref}(t)', 'FCL puro (K_{rob}=0)', 'FCL + Quasi-SMC (K_{rob}>0)', 'Location', 'southwest');

% 4) Confronto OOD su physics_exact (alpha = 1.5, disco rotolante) + Velocita' (L0.3)
subplot(2, 2, 4);
plot(ood_res_alpha15_fcl.t,  ood_res_alpha15_fcl.x,  'b-', 'LineWidth', 1.8); hold on;
plot(ood_res_alpha15_qsmc.t, ood_res_alpha15_qsmc.x, 'r-', 'LineWidth', 1.8);
yline(0, 'g:', 'LineWidth', 1.4);
grid on; xlabel('Tempo [s]'); ylabel('Posizione x [m]');
title('L0.4: Robustezza OOD su physics\_exact (\alpha = 1.5, disco rotolante)');
legend('FCL puro (K_{rob}=0)', 'FCL + Quasi-SMC (K_{rob}>0)', 'x_{ref}=0', 'Location', 'southeast');

out_png = fullfile(results_dir, 'level0_single_track.png');
exportgraphics(fig, out_png, 'Resolution', 150, 'BackgroundColor', 'white');
close(fig);
fprintf('Grafico salvato in: %s\n', out_png);

%% =========================================================================
%  HELPER LOCALI
%  =========================================================================
function ev = compute_zoh_poles(lambda, ks_eff, cv_scale, cfg)
% Calcola gli autovalori esatti della mappa discreta a 10 sottostep Forward Euler
% attorno all'equilibrio a sella x = 0, includendo la deriva inter-campione di phi(x).
    Ts = cfg.Ts;
    g  = cfg.g;
    gam_true = cfg.gamma * cv_scale;

    % Dinamica linearizzata sul singolo sottostep: d2x = +1.08*g*x - g*u - gam_true*dxt
    A1 = [1, Ts; 1.08 * g * Ts, 1 - gam_true * Ts];
    B1 = [0; -g * Ts];

    A10 = A1^10;
    B10 = zeros(2, 1);
    for j = 0:9
        B10 = B10 + (A1^j) * B1;
    end

    if lambda == 0 && ks_eff == 0
        Acl = A10;
    else
        kp = lambda * ks_eff;
        kd = lambda + ks_eff;
        % Include compensazione ZOH al punto medio: phi_eff ~ -1.08*(x + zoh_lead*dxt)
        zoh_lead = 0.0;
        if isfield(cfg, 'zoh_lead'), zoh_lead = cfg.zoh_lead; end
        K_lin = [1.08 + kp / g, (kd - cfg.gamma) / g + 1.08 * zoh_lead];
        Acl = A10 + B10 * K_lin;
    end
    ev = eig(Acl);
end

function ref = make_step_ref(t)
    if t < 2.5
        xr = -0.05;
    elseif t < 5.0
        xr = +0.06;
    else
        xr = -0.02;
    end
    ref = struct('mode', 'pos', 'x_ref', xr, 'v_ref', 0.0, 'a_ref', 0.0);
end

function res = run_single_track_sim(params, ref_fn, cfg, t_end, stop_on_exit)
    if nargin < 5, stop_on_exit = false; end
    params.max_time = max(params.max_time, t_end + 1.0);
    [st, obs] = monza_reset(params);

    n_ctrl = ceil(t_end / params.dt_ctrl);
    t_all = []; x_all = []; v_all = []; xref_all = []; piso_all = []; cont_all = [];
    t_u = zeros(n_ctrl, 1);
    u_cmd = zeros(n_ctrl, 1);
    V_all = zeros(n_ctrl, 1);
    sat_all = false(n_ctrl, 1);
    k_exec = 0;
    v_exit = NaN;

    for k = 1:n_ctrl
        tk = st.sim_time;
        ref = ref_fn(tk);

        % Regola Anti-Cheating: legge SOLO obs.pose_ref e obs.vel_ref
        [uk, dbg] = fcl_qsmc_law(obs.pose_ref(1), obs.vel_ref(1), ref, cfg);

        k_exec = k;
        t_u(k)     = tk;
        u_cmd(k)   = uk;
        V_all(k)   = dbg.V_lyap;
        sat_all(k) = dbg.sat_active;

        [st, obs, info] = monza_env_step(st, uk, params);
        tr = info.substeps_trace;
        if ~isempty(tr)
            t_all    = [t_all;    tr.t]; %#ok<AGROW>
            x_all    = [x_all;    tr.pose_ref(:, 1)]; %#ok<AGROW>
            v_all    = [v_all;    tr.vel_ref(:, 1)]; %#ok<AGROW>
            piso_all = [piso_all; tr.piso]; %#ok<AGROW>
            cont_all = [cont_all; tr.cont]; %#ok<AGROW>
            xref_all = [xref_all; repmat(ref.x_ref, numel(tr.t), 1)]; %#ok<AGROW>
        end

        if stop_on_exit
            % Cattura la velocita' esattamente all'ultimo campione su Piano 1 prima della caduta
            idx_fall = find(cont_all == 1, 1, 'first');
            if ~isempty(idx_fall)
                v_exit = v_all(max(1, idx_fall - 1));
                break;
            end
        end

        if info.terminated
            break;
        end
    end

    u_cmd = u_cmd(1:k_exec);
    t_u   = t_u(1:k_exec);

    res.t       = t_all;
    res.x       = x_all;
    res.v       = v_all;
    res.x_ref   = xref_all;
    res.piso    = piso_all;
    res.cont    = cont_all;
    res.t_u     = t_u;
    res.u_cmd   = u_cmd;
    res.V_lyap  = V_all(1:k_exec);
    res.sat_pct = 100 * mean(sat_all(1:k_exec));
    res.rms_u   = sqrt(mean(u_cmd.^2));
    if numel(u_cmd) > 1
        res.jitter = sum(abs(diff(u_cmd))) / (t_u(end) - t_u(1) + params.dt_ctrl);
    else
        res.jitter = 0.0;
    end
    res.crashed = strcmp(info.reason, 'crash');
    res.v_exit  = v_exit;
end

function print_pos_metrics(label, res, x_target)
    e = res.x - x_target;
    idx_ss = res.t >= (res.t(end) - 1.5);
    e_ss_max = max(abs(e(idx_ss)));
    overshoot = max(0, max(res.x) - x_target); % partenza da x < 0 verso 0
    % Tempo di assestamento al +/- 1 cm
    idx_out = find(abs(e) > 0.01, 1, 'last');
    if isempty(idx_out)
        t_settle = 0.0;
    elseif idx_out == numel(res.t)
        t_settle = NaN;
    else
        t_settle = res.t(idx_out + 1);
    end
    fprintf('            %-28s : t_set(1cm)=%4.2fs | ovs=%.4fm | e_ss=%.4fm | max|u|=%.3f | jitter=%.2f rad/s\n', ...
        label, t_settle, overshoot, e_ss_max, max(abs(res.u_cmd)), res.jitter);
end

function s = set_field(s, name, val)
    s.(name) = val;
end

function s = set_noise_delay(s, n_std, d_steps)
    s.noise_std   = n_std;
    s.delay_steps = d_steps;
end
