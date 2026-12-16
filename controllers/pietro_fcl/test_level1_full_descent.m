%% TEST_LEVEL1_FULL_DESCENT — Validazione Livello 1 (Discesa Completa Piano 1 -> 7)
% Testa il controllore completo a 2 livelli (FSM + FCL/Artstein + Quasi-SMC)
% su shared/monza_env_step.m (fix_piso67_bugs = true) su tutte le difficolta' 1..4.
%
% Verifica:
%   1) L1.1: Discesa nominale Piano 1 -> 7 su Diff. 1, 2, 3, 4
%            con confronto ablation K_rob = 0 (FCL puro) vs K_rob > 0 (FCL + Quasi-SMC).
%   2) L1.2: Matrice di robustezza OOD (senza ritaratura) su Diff. 1..4:
%            c_v -30%, c_v +30%, V_0 -20%, V_0 +20%, rumore 2 mm, ritardo 33 ms,
%            physics_exact (alpha = 1.0).
%   3) Diagnostica dettagliata di eventuali crash (piano, posizione, velocita') e
%      grafici riassuntivi in controllers/pietro_fcl/results/level1_full_descent.png.
%
% Regola Anti-Cheating:
%   Lo stimatore shared/monza_state_estimator.m e' aggiornato a 0.033 s a monte dello ZOH
%   usando solo pose_ref e vel_ref; il controllore legge solo (pose_ref, vel_ref, dif, est).

clear; clc; close all;

this_dir  = fileparts(mfilename('fullpath'));
repo_root = fileparts(fileparts(this_dir));
addpath(this_dir);
addpath(fullfile(repo_root, 'shared'));

results_dir = fullfile(this_dir, 'results');
if ~exist(results_dir, 'dir'), mkdir(results_dir); end

cfg_fcl  = pietro_controller_params(0.0);  % Ablation A: FCL puro (K_rob = 0)
cfg_qsmc = pietro_controller_params();     % Ablation B: FCL + Quasi-SMC (K_rob > 0)

fprintf('=============================================================================\n');
fprintf(' LIVELLO 1 — DISCESA COMPLETA PIANO 1 -> 7 (FSM + FCL/ARTSTEIN + QUASI-SMC)\n');
fprintf('=============================================================================\n\n');

%% =========================================================================
%  TEST L1.1 — Discesa Nominale Piano 1 -> 7 su Diff. 1..4 (Ablation K_rob)
%  =========================================================================
fprintf('[TEST L1.1] Discesa nominale su Diff. 1..4 (simulink_match, fix_piso67_bugs=true)\n');
fprintf('  Diff | Variante           | Esito    | P_max | T_tot  | max|u| | RMS(u) | Jitter\n');
fprintf('  %s\n', repmat('-', 1, 80));

nom_fcl  = cell(4, 1);
nom_qsmc = cell(4, 1);

for dif = 1:4
    p_nom = monza_default_params(dif, 'simulink_match');
    r0 = run_full_episode(p_nom, cfg_fcl);
    rr = run_full_episode(p_nom, cfg_qsmc);
    nom_fcl{dif}  = r0;
    nom_qsmc{dif} = rr;

    print_ep_row(dif, 'FCL puro (K=0)',   r0);
    print_ep_row(dif, 'FCL+Quasi-SMC',    rr);
end
fprintf('\n');

%% =========================================================================
%  TEST L1.2 — Matrice Robustezza OOD su Diff. 1..4 (senza ritaratura)
%  =========================================================================
ood_cases = {
    'c_v -30% (x0.7)',       @(d) set_p(monza_default_params(d, 'simulink_match'), 'c_v_scale', 0.7);
    'c_v +30% (x1.3)',       @(d) set_p(monza_default_params(d, 'simulink_match'), 'c_v_scale', 1.3);
    'V_0 -20% (x0.8)',       @(d) set_p(monza_default_params(d, 'simulink_match'), 'v0_scale',  0.8);
    'V_0 +20% (x1.2)',       @(d) set_p(monza_default_params(d, 'simulink_match'), 'v0_scale',  1.2);
    'Noise 2mm (pose_ref)',  @(d) set_p(monza_default_params(d, 'simulink_match'), 'noise_std', 0.002);
    'Delay 1 step (33ms)',   @(d) set_p(monza_default_params(d, 'simulink_match'), 'delay_steps', 1);
    'Delay 2 steps (66ms)',  @(d) set_p(monza_default_params(d, 'simulink_match'), 'delay_steps', 2);
    'physics_exact (a=1.0)', @(d) set_p(monza_default_params(d, 'physics_exact'),  'roll_inertia_factor', 1.0);
    'physics_exact (a=1.5)', @(d) set_p(monza_default_params(d, 'physics_exact'),  'roll_inertia_factor', 1.5);
};

n_ood = size(ood_cases, 1);
succ_fcl  = zeros(n_ood, 4);
succ_qsmc = zeros(n_ood, 4);
fail_log  = {};

fprintf('[TEST L1.2] Robustezza OOD su Diff. 1..4 (1 = goal, 0 = crash/timeout)\n');
fprintf('  %-22s | FCL puro [D1 D2 D3 D4] | Quasi-SMC [D1 D2 D3 D4]\n', 'Scenario OOD');
fprintf('  %s\n', repmat('-', 1, 74));

for i = 1:n_ood
    sc_name = ood_cases{i, 1};
    sc_fn   = ood_cases{i, 2};
    for dif = 1:4
        p_sc = sc_fn(dif);
        rng(100 + dif);
        r0 = run_full_episode(p_sc, cfg_fcl);
        rng(100 + dif);
        rr = run_full_episode(p_sc, cfg_qsmc);
        succ_fcl(i, dif)  = double(r0.success);
        succ_qsmc(i, dif) = double(rr.success);
        if ~rr.success
            fail_log{end+1} = sprintf('  [FAIL QSMC] %-22s D%d: %s@P%d (t=%.2fs, x=%.4f, v=%+.3f, max|u|=%.3f)', ...
                sc_name, dif, upper(rr.reason), rr.end_piso, rr.t_tot, rr.end_x, rr.end_v, rr.max_u); %#ok<AGROW>
        end
    end
    fprintf('  %-22s |   [%d  %d  %d  %d] (%d/4)   |    [%d  %d  %d  %d] (%d/4)\n', ...
        sc_name, succ_fcl(i,1), succ_fcl(i,2), succ_fcl(i,3), succ_fcl(i,4), sum(succ_fcl(i,:)), ...
        succ_qsmc(i,1), succ_qsmc(i,2), succ_qsmc(i,3), succ_qsmc(i,4), sum(succ_qsmc(i,:)));
end
fprintf('  %s\n', repmat('-', 1, 74));
fprintf('  %-22s |      Totale: %2d / %2d    |       Totale: %2d / %2d\n\n', ...
    'TOTALE OOD', sum(succ_fcl(:)), numel(succ_fcl), sum(succ_qsmc(:)), numel(succ_qsmc));

if ~isempty(fail_log)
    fprintf('[DIAGNOSTICA FALLIMENTI QUASI-SMC]\n');
    for f = 1:numel(fail_log)
        fprintf('%s\n', fail_log{f});
    end
    fprintf('\n');
end

%% =========================================================================
%  TEST L1.3 — Rumore Gaussiano 2 mm multi-seed (10 seed/diff = 40 episodi)
%  =========================================================================
n_seeds = 10;
noise_fcl  = zeros(4, 1);
noise_qsmc = zeros(4, 1);
for dif = 1:4
    p_n = set_p(monza_default_params(dif, 'simulink_match'), 'noise_std', 0.002);
    for sd = 1:n_seeds
        rng(1000 * dif + sd);
        r0 = run_full_episode(p_n, cfg_fcl);
        rng(1000 * dif + sd);
        rr = run_full_episode(p_n, cfg_qsmc);
        noise_fcl(dif)  = noise_fcl(dif)  + double(r0.success);
        noise_qsmc(dif) = noise_qsmc(dif) + double(rr.success);
    end
end
fprintf('[TEST L1.3] Rumore OOD 2 mm (10 seed/diff = 40 episodi, protocollo allineato a RL)\n');
fprintf('            FCL puro (K=0) : D1=%2d/10, D2=%2d/10, D3=%2d/10, D4=%2d/10  =>  %2d/40 (%.1f%%)\n', ...
    noise_fcl(1), noise_fcl(2), noise_fcl(3), noise_fcl(4), sum(noise_fcl), 100*sum(noise_fcl)/40);
fprintf('            FCL+Quasi-SMC  : D1=%2d/10, D2=%2d/10, D3=%2d/10, D4=%2d/10  =>  %2d/40 (%.1f%%)\n\n', ...
    noise_qsmc(1), noise_qsmc(2), noise_qsmc(3), noise_qsmc(4), sum(noise_qsmc), 100*sum(noise_qsmc)/40);

%% =========================================================================
%  GRAFICI DISCESA COMPLETA (Diff. 1..4, FCL + Quasi-SMC)
%  =========================================================================
fig = figure('Visible', 'off', 'Color', 'w', 'Position', [60 60 1380 860]);
try
    fig.Theme = 'light';
catch
end

for dif = 1:4
    r = nom_qsmc{dif};
    p_d = monza_default_params(dif, 'simulink_match');
    B = p_d.track_bounds;

    subplot(2, 2, dif); hold on; grid on;
    % Disegna i 7 binari parabolici nel frame del disco
    for k = 1:7
        xk = linspace(B.x_left(k), B.x_right(k), 50);
        yk = -0.54 * xk.^2 + p_d.h_tracks(k);
        if k == 7
            plot(xk, yk, 'g-', 'LineWidth', 3.0);
        else
            plot(xk, yk, 'k-', 'LineWidth', 1.6);
        end
    end
    % Traiettoria moneta (frame del disco quando su binario)
    on_tr = (r.cont ~= 1);
    plot(r.x(on_tr), r.y(on_tr), 'r-', 'LineWidth', 1.6);
    plot(r.x(end), r.y(end), 'bo', 'MarkerSize', 7, 'MarkerFaceColor', 'b');
    xlim([-0.23 0.23]); ylim([-0.20 0.14]);
    xlabel('x_{ref} [m]'); ylabel('y_{ref} [m]');
    title(sprintf('Diff. %d: %s | T = %.2f s | P_{max} = %d | max|u| = %.2f rad', ...
        dif, upper(r.reason), r.t_tot, r.max_piso, r.max_u));
end

out_png = fullfile(results_dir, 'level1_full_descent.png');
exportgraphics(fig, out_png, 'Resolution', 150, 'BackgroundColor', 'white');
close(fig);
fprintf('Grafico salvato in: %s\n', out_png);

%% =========================================================================
%  HELPER LOCALI
%  =========================================================================
function res = run_full_episode(params, cfg)
    [st, obs] = monza_reset(params);
    dif = params.dificultad;

    % Inizializza stimatore e stato controllore (solo uscite ufficiali)
    est = monza_state_estimator(obs.pose_ref, obs.vel_ref, dif, []);
    ctrl_state = [];

    max_ctrl = ceil(params.max_time / params.dt_ctrl) + 2;
    u_cmd = zeros(max_ctrl, 1);
    t_u   = zeros(max_ctrl, 1);
    x_all = []; y_all = []; v_all = []; t_all = []; piso_all = []; cont_all = [];
    k_exec = 0;

    for k = 1:max_ctrl
        [uk, ctrl_state, ~] = pietro_controller_step( ...
            obs.pose_ref, obs.vel_ref, dif, est, ctrl_state, cfg);

        k_exec   = k;
        t_u(k)   = st.sim_time;
        u_cmd(k) = uk;

        [st, obs, info] = monza_env_step(st, uk, params);
        tr = info.substeps_trace;

        if ~isempty(tr)
            t_all    = [t_all;    tr.t]; %#ok<AGROW>
            x_all    = [x_all;    tr.pose_ref(:, 1)]; %#ok<AGROW>
            y_all    = [y_all;    tr.pose_ref(:, 2)]; %#ok<AGROW>
            v_all    = [v_all;    tr.vel_ref(:, 1)]; %#ok<AGROW>
            piso_all = [piso_all; tr.piso]; %#ok<AGROW>
            cont_all = [cont_all; tr.cont]; %#ok<AGROW>

            % Aggiorna stimatore a 0.033 s a monte dello ZOH (sottostep 2..end,
            % perche' il 1o sottostep coincide gia' con obs del passo precedente)
            for j = 2:numel(tr.t)
                p_sub = tr.pose_ref(j, :);
                if params.noise_std > 0
                    p_sub = p_sub + params.noise_std * randn(1, 2);
                end
                est = monza_state_estimator(p_sub, tr.vel_ref(j, :), dif, est);
            end
        end
        % Ultimo campione a fine step (gia' rumoroso se noise_std > 0)
        est = monza_state_estimator(obs.pose_ref, obs.vel_ref, dif, est);

        if info.terminated
            break;
        end
    end

    u_cmd = u_cmd(1:k_exec);
    t_u   = t_u(1:k_exec);

    res.success  = info.success;
    res.reason   = info.reason;
    res.t_tot    = info.sim_time;
    res.max_piso = max([piso_all; st.piso]);
    res.end_piso = st.piso;
    res.end_x    = st.x;
    res.end_v    = st.dxt;
    res.max_u    = max(abs(u_cmd));
    res.rms_u    = sqrt(mean(u_cmd.^2));
    if numel(u_cmd) > 1
        % Metrica 3 INTERFACES.md: (1/Ts)*sum|du| + TV_rate = sum|du|/T_tot
        tv = sum(abs(diff(u_cmd)));
        res.jitter  = tv / params.Ts;
        res.tv_rate = tv / max(params.dt_ctrl, res.t_tot);
    else
        res.jitter  = 0.0;
        res.tv_rate = 0.0;
    end
    res.t = t_all; res.x = x_all; res.y = y_all; res.v = v_all;
    res.piso = piso_all; res.cont = cont_all;
    res.t_u = t_u; res.u_cmd = u_cmd;
end

function print_ep_row(dif, label, r)
    tag = upper(r.reason);
    if ~r.success
        tag = sprintf('%s@P%d', tag, r.end_piso);
    end
    fprintf('   D%d  | %-18s | %-8s |   %d   | %5.2fs |  %.3f |  %.3f |  %.2f\n', ...
        dif, label, tag, r.max_piso, r.t_tot, r.max_u, r.rms_u, r.jitter);
end

function s = set_p(s, field, val)
    s.(field) = val;
end
