%% TEST_SIMULINK_CLOSED_LOOP — Confronto Simulink PRIMA (official) vs DOPO (sim_fixed)
% Esegue la validazione completa in anello chiuso con Unit Delay causale a 0.033 s:
%   1) Costruisce Monza_fcl_simulink.slx su shared/sim_fixed/TFM_SIMULACI_N1_fixed.slx
%      (pianta corretta R2025b concordata con Lorenzo dopo OK del Prof. Dominguez).
%   2) Test S1 (DOPO - sim_fixed): anello chiuso su Monza_fcl_simulink.slx (Diff. 1..4)
%      per FCL+Quasi-SMC (K_rob = 0.55) e FCL puro (K_rob = 0), verificando discesa
%      completa 1 -> 7 + stabilizzazione finale nella finestra [-0.12744, -0.02554].
%   3) Test S2 (PRIMA - official_sim): anello chiuso sulla pianta originale intatta
%      (official_sim/TFM_SIMULACI_N1.slx) per il confronto prima/dopo richiesto dal prof.
%
% Nota: official_sim/ resta rigorosamente READ-ONLY.

clear; clc; close all;

this_dir     = fileparts(mfilename('fullpath'));
repo_root    = fileparts(fileparts(this_dir));
shared_dir   = fullfile(repo_root, 'shared');
simfix_dir   = fullfile(shared_dir, 'sim_fixed');
official_dir = fullfile(repo_root, 'official_sim');
results_dir  = fullfile(this_dir, 'results');
if ~exist(results_dir, 'dir'), mkdir(results_dir); end

addpath(this_dir, shared_dir, simfix_dir, official_dir);

Ts  = 0.033;
cfg = pietro_controller_params(); % K_rob = 0.55

fprintf('=================================================================================\n');
fprintf(' SIMULINK ANELLO CHIUSO (Unit Delay 0.033 s): DOPO (sim_fixed) vs PRIMA (official)\n');
fprintf('=================================================================================\n\n');

% Sposta cache Simulink in cartella temporanea per non sporcare il repo
prev_cfg  = Simulink.fileGenControl('getConfig');
cache_dir = fullfile(tempdir, 'monza_simulink_cache');
Simulink.fileGenControl('set', ...
    'CacheFolder', cache_dir, ...
    'CodeGenFolder', cache_dir, ...
    'createDir', true);
cleanup_cfg = onCleanup(@() Simulink.fileGenControl('set', ...
    'CacheFolder', prev_cfg.CacheFolder, ...
    'CodeGenFolder', prev_cfg.CodeGenFolder)); %#ok<NASGU>

w_state   = warning('off', 'all');
cleanup_w = onCleanup(@() warning(w_state)); %#ok<NASGU>

%% =========================================================================
%  TEST S1 — DOPO: Anello chiuso su shared/sim_fixed/TFM_SIMULACI_N1_fixed.slx
%  =========================================================================
mdl_fixed_path = build_monza_fcl_simulink(true);
[~, mdl_fixed] = fileparts(mdl_fixed_path);
load_system(mdl_fixed_path);
cleanup_f = onCleanup(@() close_system(mdl_fixed, 0)); %#ok<NASGU>

fprintf('\n[TEST S1] DOPO (shared/sim_fixed/TFM_SIMULACI_N1_fixed.slx, Unit Delay 0.033 s)\n');
fprintf('  Diff | Variante      | Esito    | T_tot  | x_end   | v_end  | max|u| | RMS(u) | Jitter | TV_rate\n');
fprintf('  %s\n', repmat('-', 1, 98));

runs_fixed_qsmc = cell(4, 1);
for dif = 1:4
    r0 = run_simulink_case(mdl_fixed, dif, 0.0, Ts);
    rr = run_simulink_case(mdl_fixed, dif, cfg.K_rob, Ts);
    runs_fixed_qsmc{dif} = rr;

    print_sl_row(dif, 'FCL puro',      r0);
    print_sl_row(dif, 'FCL+Quasi-SMC', rr);
end
fprintf('\n');

%% =========================================================================
%  TEST S2 — PRIMA: Confronto su official_sim/TFM_SIMULACI_N1.slx (READ-ONLY)
%  =========================================================================
mdl_off_path = build_monza_fcl_simulink(false);
[~, mdl_off] = fileparts(mdl_off_path);
load_system(mdl_off_path);
cleanup_o = onCleanup(@() cleanup_temp_model(mdl_off, mdl_off_path)); %#ok<NASGU>

fprintf('\n[TEST S2] PRIMA (official_sim/TFM_SIMULACI_N1.slx intatta, Unit Delay 0.033 s, K_rob=0.55)\n');
fprintf('  Diff | T_end  | x_end [m] | y_end [m] | max|u| [deg] | RMS(u) [deg] | Comportamento originale\n');
fprintf('  %s\n', repmat('-', 1, 94));

for dif = 1:4
    ro = run_simulink_case(mdl_off, dif, cfg.K_rob, Ts);
    if min(ro.pr(:, 2)) <= -0.155
        note = 'Piano 7 raggiunto -> stop 1o camp. (bug case 7)';
    else
        note = sprintf('Fermato a P%d (bug solver.m R2025b)', round(max(ro.piso)));
    end
    fprintf('   D%d  | %5.2fs |  %+.4f  |  %+.4f  |    %5.1f     |     %4.1f     | %s\n', ...
        dif, ro.t_end, ro.x_end, ro.y_end, rad2deg(ro.max_u), rad2deg(ro.rms_u), note);
end
fprintf('\n');

%% =========================================================================
%  GRAFICO RIASSUNTIVO ANELLO CHIUSO SIMULINK (TFM_SIMULACI_N1_fixed.slx)
%  =========================================================================
fig = figure('Visible', 'off', 'Color', 'w', 'Position', [60 60 1380 860]);
try
    fig.Theme = 'light';
catch
end

for dif = 1:4
    r = runs_fixed_qsmc{dif};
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
    title(sprintf('Simulink (sim\\_fixed) Diff. %d: %s | T = %.2f s | max|u| = %.1f^\\circ', ...
        dif, r.status, r.t_end, rad2deg(r.max_u)));
end

out_png = fullfile(results_dir, 'simulink_closed_loop.png');
exportgraphics(fig, out_png, 'Resolution', 150, 'BackgroundColor', 'white');
close(fig);
fprintf('Grafico Simulink salvato in: %s\n', out_png);

%% =========================================================================
%  HELPER LOCALI
%  =========================================================================
function r = run_simulink_case(model_name, dif, K_rob_val, Ts)
    simIn = Simulink.SimulationInput(model_name);
    simIn = simIn.setVariable('Ts', Ts);
    simIn = simIn.setVariable('dif', double(dif));
    simIn = simIn.setVariable('K_rob', double(K_rob_val));
    simIn = simIn.setModelParameter('StopTime', '20');

    simOut = sim(simIn);
    yout   = simOut.yout;

    sig_ref  = yout.getElement(2).Values;
    sig_vel  = yout.getElement(3).Values;
    sig_u    = yout.getElement(4).Values;
    sig_piso = yout.getElement(5).Values;

    t_s = sig_ref.Time(:);
    pr  = squeeze(sig_ref.Data);  if size(pr, 2) ~= 2, pr = pr.'; end
    vr  = squeeze(sig_vel.Data);  if size(vr, 2) ~= 2, vr = vr.'; end
    u_s = squeeze(sig_u.Data);    u_s = u_s(:);
    p_s = squeeze(sig_piso.Data); p_s = p_s(:);

    % Campioni effettivi allo ZOH (ogni 10 campioni da 0.033 s)
    u_zoh = u_s(1:10:end);

    r.t       = t_s;
    r.t_end   = t_s(end);
    r.pr      = pr;
    r.vr      = vr;
    r.piso    = p_s;
    r.x_end   = pr(end, 1);
    r.y_end   = pr(end, 2);
    r.v_end   = vr(end, 1);
    r.max_u   = max(abs(u_zoh));
    r.rms_u   = sqrt(mean(u_zoh.^2));
    if numel(u_zoh) > 1
        tv = sum(abs(diff(u_zoh)));
        r.jitter  = tv / Ts;
        r.tv_rate = tv / max(0.33, r.t_end);
    else
        r.jitter  = 0.0;
        r.tv_rate = 0.0;
    end

    % Criterio GOAL su TFM_SIMULACI_N1_fixed: fermo dentro finestra Piano 7 [-0.12744, -0.02554]
    in_p7 = (r.y_end <= -0.155) && (r.x_end >= -0.12744) && (r.x_end <= -0.02554);
    if in_p7 && (r.t_end < 19.9)
        r.goal   = true;
        r.status = 'GOAL';
    elseif r.t_end >= 19.9
        r.goal   = false;
        r.status = 'TIMEOUT';
    else
        r.goal   = false;
        r.status = sprintf('CRASH@P%d', round(max(p_s)));
    end
end

function print_sl_row(dif, label, r)
    fprintf('   D%d  | %-13s | %-8s | %5.2fs | %+.4f | %+.3f |  %.3f |  %.3f | %6.1f |  %.3f\n', ...
        dif, label, r.status, r.t_end, r.x_end, r.v_end, r.max_u, r.rms_u, r.jitter, r.tv_rate);
end

function cleanup_temp_model(mdl_name, mdl_path)
    if bdIsLoaded(mdl_name)
        close_system(mdl_name, 0);
    end
    % Rimuove la copia temporanea *_official.slx per lasciare pulita la cartella
    if exist(mdl_path, 'file')
        delete(mdl_path);
    end
end
