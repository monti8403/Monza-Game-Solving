%% TEST_SIMULINK_CLOSED_LOOP — Sim-to-Sim Transfer Gap & Anello Chiuso su Simulink
% 1) Genera controllers/pietro_fcl/Monza_fcl_simulink.slx (ModelReference su
%    official_sim/TFM_SIMULACI_N1.slx + Unit Delay causale 0.033 s in retroazione).
% 2) Test S1 (Sim-to-Sim Transfer Gap): confronta 1:1 le traiettorie generate da
%    monza_env_step (modalita' forense fix_piso67_bugs = false) vs TFM_SIMULACI_N1.slx
%    a parita' di sequenza di comando u_seq del controllore FCL + Quasi-SMC.
% 3) Test S2 (Closed-Loop Simulink): esegue Monza_fcl_simulink.slx in anello chiuso
%    su tutte le difficolta' 1..4 con K_rob = 0.55 (FCL + Quasi-SMC) e verifica
%    il raggiungimento del Piano 7 dai dati [x, y] prima dello stop di case 7.
%
% Nota: official_sim/ resta rigorosamente READ-ONLY.

clear; clc; close all;

this_dir     = fileparts(mfilename('fullpath'));
repo_root    = fileparts(fileparts(this_dir));
shared_dir   = fullfile(repo_root, 'shared');
official_dir = fullfile(repo_root, 'official_sim');
results_dir  = fullfile(this_dir, 'results');
if ~exist(results_dir, 'dir'), mkdir(results_dir); end

addpath(this_dir, shared_dir, official_dir);

Ts = 0.033;
cfg = pietro_controller_params(); % K_rob = 0.55

fprintf('=========================================================================\n');
fprintf(' INTEGRAZIONE SIMULINK (TFM_SIMULACI_N1.slx) & SIM-TO-SIM TRANSFER GAP\n');
fprintf('=========================================================================\n\n');

%% =========================================================================
%  STEP 0 — Costruzione modello Simulink locale (official_sim/ READ-ONLY)
%  =========================================================================
model_path = build_monza_fcl_simulink();
[~, model_name] = fileparts(model_path);
fprintf('\n');

%% =========================================================================
%  TEST S1 — Sim-to-Sim Transfer Gap (monza_env_step forense vs TFM_SIMULACI_N1)
%  =========================================================================
fprintf('[TEST S1] Sim-to-Sim Transfer Gap (replay sequenza FCL+Quasi-SMC, fix_piso67_bugs=false)\n');
fprintf('  Diff | Campioni | Max |err_x| [m] | Max |err_y| [m] | Max |err_dxt| [m/s]\n');
fprintf('  %s\n', repmat('-', 1, 74));

for dif = 1:4
    % Genera rollout forense 1:1 con TFM_SIMULACI_N1.slx (R2025b)
    p_for = monza_default_params(dif, 'simulink_match');
    p_for.fix_piso67_bugs = false;
    [st, obs] = monza_reset(p_for);
    est = monza_state_estimator(obs.pose_ref, obs.vel_ref, dif, []);
    cs  = [];

    u_seq = [];
    tr_x = []; tr_y = []; tr_v = [];
    for k = 1:80
        [uk, cs, ~] = pietro_controller_step(obs.pose_ref, obs.vel_ref, dif, est, cs, cfg);
        u_seq(end+1, 1) = uk; %#ok<SAGROW>
        [st, obs, info] = monza_env_step(st, uk, p_for);
        sub = info.substeps_trace;
        if ~isempty(sub)
            tr_x = [tr_x; sub.pose_ref(:, 1)]; %#ok<AGROW>
            tr_y = [tr_y; sub.pose_ref(:, 2)]; %#ok<AGROW>
            tr_v = [tr_v; sub.vel_ref(:, 1)];  %#ok<AGROW>
            for j = 2:numel(sub.t)
                est = monza_state_estimator(sub.pose_ref(j,:), sub.vel_ref(j,:), dif, est);
            end
        end
        est = monza_state_estimator(obs.pose_ref, obs.vel_ref, dif, est);
        if info.terminated, break; end
    end

    % Costruisci profilo ingresso a passo Ts per sim_official_monza
    n_ctrl = numel(u_seq);
    t_stop = (n_ctrl * 10 - 1) * Ts;
    t_in   = (0:Ts:t_stop)';
    u_in   = zeros(size(t_in));
    for idx = 1:numel(t_in)
        blk = min(floor((idx - 1) / 10) + 1, n_ctrl);
        u_in(idx) = u_seq(blk);
    end

    sim_sl = sim_official_monza(dif, t_in, u_in, t_stop);
    N = min(numel(sim_sl.t), numel(tr_x));

    ex = max(abs(tr_x(1:N) - sim_sl.pose_ref(1:N, 1)));
    ey = max(abs(tr_y(1:N) - sim_sl.pose_ref(1:N, 2)));
    ev = max(abs(tr_v(1:N) - sim_sl.vel_ref(1:N, 1)));

    fprintf('   D%d  |   %4d   |    %.3e    |    %.3e    |      %.3e\n', dif, N, ex, ey, ev);
end
fprintf('\n');

%% =========================================================================
%  TEST S2 — Simulazione Anello Chiuso su Monza_fcl_simulink.slx (Diff. 1..4)
%  =========================================================================
fprintf('[TEST S2] Anello chiuso su Monza_fcl_simulink.slx (Unit Delay 0.033 s in retroazione)\n');
fprintf('  Diff | T_end  | x_end [m] | y_end [m] | P_est | max|u| [deg] | RMS(u) [deg] | Piano 7?\n');
fprintf('  %s\n', repmat('-', 1, 90));

% Sposta cache Simulink in cartella temporanea
prev_cfg  = Simulink.fileGenControl('getConfig');
cache_dir = fullfile(tempdir, 'monza_simulink_cache');
Simulink.fileGenControl('set', ...
    'CacheFolder', cache_dir, ...
    'CodeGenFolder', cache_dir, ...
    'createDir', true);
cleanup_cfg = onCleanup(@() Simulink.fileGenControl('set', ...
    'CacheFolder', prev_cfg.CacheFolder, ...
    'CodeGenFolder', prev_cfg.CodeGenFolder)); %#ok<NASGU>

if ~bdIsLoaded(model_name)
    load_system(model_path);
end
cleanup_bd = onCleanup(@() close_system(model_name, 0)); %#ok<NASGU>

w_state = warning('off', 'all');
cleanup_w = onCleanup(@() warning(w_state)); %#ok<NASGU>

sl_runs = cell(4, 1);

for dif = 1:4
    simIn = Simulink.SimulationInput(model_name);
    simIn = simIn.setVariable('Ts', Ts);
    simIn = simIn.setVariable('dif', double(dif));
    simIn = simIn.setVariable('K_rob', cfg.K_rob);
    simIn = simIn.setModelParameter('StopTime', '20');

    simOut = sim(simIn);
    yout   = simOut.yout;

    sig_iner = yout.getElement(1).Values;
    sig_ref  = yout.getElement(2).Values;
    sig_vel  = yout.getElement(3).Values;
    sig_u    = yout.getElement(4).Values;
    sig_piso = yout.getElement(5).Values;

    t_s = sig_ref.Time(:);
    pr  = squeeze(sig_ref.Data);  if size(pr, 2) ~= 2, pr = pr.'; end
    vr  = squeeze(sig_vel.Data);  if size(vr, 2) ~= 2, vr = vr.'; end
    u_s = squeeze(sig_u.Data);    u_s = u_s(:);
    p_s = squeeze(sig_piso.Data); p_s = p_s(:);

    % Campioni ZOH effettivi (ogni 10 campioni a 0.33 s)
    u_zoh   = u_s(1:10:end);
    max_u_d = rad2deg(max(abs(u_zoh)));
    rms_u_d = rad2deg(sqrt(mean(u_zoh.^2)));

    % Verifica raggiungimento Piano 7 (h_7 = -0.1600, finestra x in [-0.12744, -0.02554])
    x_end = pr(end, 1);
    y_end = pr(end, 2);
    reached_p7 = (min(pr(:, 2)) <= -0.155);
    if reached_p7
        p7_str = 'SI (stop bug case 7)';
    else
        p7_str = sprintf('NO (fermato @ P%d)', round(max(p_s)));
    end

    fprintf('   D%d  | %5.2fs |  %+.4f  |  %+.4f  |   %d   |    %5.1f     |     %4.1f     | %s\n', ...
        dif, t_s(end), x_end, y_end, round(max(p_s)), max_u_d, rms_u_d, p7_str);

    sl_runs{dif} = struct('t', t_s, 'pr', pr, 'vr', vr, 'u', u_s, 'piso', p_s, 'reached_p7', reached_p7);
end
fprintf('\n');

%% =========================================================================
%  GRAFICO RIASSUNTIVO ANELLO CHIUSO SIMULINK
%  =========================================================================
fig = figure('Visible', 'off', 'Color', 'w', 'Position', [60 60 1380 860]);
try
    fig.Theme = 'light';
catch
end

for dif = 1:4
    r = sl_runs{dif};
    p_d = monza_default_params(dif, 'simulink_match');
    B = p_d.track_bounds;

    subplot(2, 2, dif); hold on; grid on;
    for k = 1:7
        xk = linspace(B.x_left(k), B.x_right(k), 50);
        yk = -0.54 * xk.^2 + p_d.h_tracks(k);
        if k == 7
            plot(xk, yk, 'g-', 'LineWidth', 3.0);
        else
            plot(xk, yk, 'k-', 'LineWidth', 1.6);
        end
    end
    plot(r.pr(:, 1), r.pr(:, 2), 'r-', 'LineWidth', 1.5);
    plot(r.pr(end, 1), r.pr(end, 2), 'bo', 'MarkerSize', 7, 'MarkerFaceColor', 'b');
    xlim([-0.23 0.23]); ylim([-0.20 0.14]);
    xlabel('x_{ref} [m]'); ylabel('y_{ref} [m]');
    if r.reached_p7
        tag = 'PIANO 7 RAGGIUNTO';
    else
        tag = sprintf('STOP @ P%d (bug solver.m)', round(max(r.piso)));
    end
    title(sprintf('Simulink Diff. %d: %s | t = %.2f s | y_{end} = %.3f m', ...
        dif, tag, r.t(end), r.pr(end, 2)));
end

out_png = fullfile(results_dir, 'simulink_closed_loop.png');
exportgraphics(fig, out_png, 'Resolution', 150, 'BackgroundColor', 'white');
close(fig);
fprintf('Grafico Simulink salvato in: %s\n', out_png);
