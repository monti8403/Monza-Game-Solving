%% VALIDATE_SIM — Validazione 1:1 del simulatore veloce e dello stimatore di stato
% Verifica:
%   1) Confronto 1:1 tra shared/monza_env_step.m ('simulink_match') e
%      official_sim/TFM_SIMULACI_N1.slx su una discesa multi-piano (Diff. 1).
%   2) Confronto critico di Fase 1-2 tra 'simulink_match' e 'physics_exact'
%      (punto materiale alpha=1.0 e moneta che rotola alpha=1.5).
%   3) Benchmark di velocita' computazionale (steps/sec per training RL).
%   4) Validazione di shared/monza_state_estimator.m su dati puliti e rumorosi (OOD).
%   5) Verifica della discesa completa fino al Piano 7 (goal con bug 6->7 corretti).

clear; clc; close all;

this_dir = fileparts(mfilename('fullpath'));
addpath(this_dir);
results_dir = fullfile(this_dir, 'results');
if ~exist(results_dir, 'dir'), mkdir(results_dir); end

Ts = 0.033;

fprintf('===================================================================\n');
fprintf(' VALIDAZIONE SIMULATORE VELOCE (monza_env_step) & STIMATORE STATO\n');
fprintf('===================================================================\n\n');

%% =========================================================================
%  TEST 1 — Match 1:1 con official_sim/TFM_SIMULACI_N1.slx (Diff. 1 multi-piano)
%  =========================================================================
% Sequenza open-loop a 3 Hz (un comando ogni 0.33 s) che guida la moneta
% attraverso piu' piani: Piano 1 (destra) -> Piano 2 (sinistra) -> Piano 3 (destra)
% -> Piano 4 (sinistra).
u_seq = [ ...
    -0.25, -0.25, -0.15, ...   % Piano 1 -> caduta su Piano 2
    +0.25, +0.25, +0.20, ...   % Piano 2 -> caduta su Piano 3
    -0.25, -0.25, -0.20, ...   % Piano 3 -> caduta su Piano 4
    +0.25, +0.25, +0.20  ...   % Piano 4 -> caduta su Piano 5
];
n_ctrl = length(u_seq);
t_stop = (n_ctrl * 10 - 1) * Ts;

% Costruisci profilo ingresso a passo Ts per Simulink (costante su ogni blocco da 10)
t_in = (0:Ts:t_stop)';
u_in = zeros(size(t_in));
for k = 1:length(t_in)
    blk = min(floor((k-1)/10) + 1, n_ctrl);
    u_in(k) = u_seq(blk);
end

% 1A) Simulazione su TFM_SIMULACI_N1.slx ufficiale
tic;
sim_sl = sim_official_monza(1, t_in, u_in, t_stop);
t_simulink = toc;

% 1B) Simulazione su monza_env_step.m ('simulink_match')
params_match = monza_default_params(1, 'simulink_match');
params_match.fix_piso67_bugs = false; % modalita' forense 1:1 per validazione ufficiale
[trace_fast, final_info_fast] = rollout_fast(u_seq, params_match);

% Allinea lunghezze in caso di arresto anticipato
N = min(length(sim_sl.t), length(trace_fast.t));
tt = sim_sl.t(1:N);

err_x   = trace_fast.pose_ref(1:N, 1)  - sim_sl.pose_ref(1:N, 1);
err_y   = trace_fast.pose_ref(1:N, 2)  - sim_sl.pose_ref(1:N, 2);
err_dxt = trace_fast.vel_ref(1:N, 1)   - sim_sl.vel_ref(1:N, 1);
err_xo  = trace_fast.pose_iner(1:N, 1) - sim_sl.pose_iner(1:N, 1);
err_yo  = trace_fast.pose_iner(1:N, 2) - sim_sl.pose_iner(1:N, 2);

fprintf('[TEST 1] Confronto 1:1 simulink_match vs TFM_SIMULACI_N1.slx (Diff. 1, N=%d campioni)\n', N);
fprintf('         Piani attraversati : 1 -> %d\n', max(trace_fast.piso));
fprintf('         Max |err_x|        : %.3e m   (RMSE: %.3e m)\n', max(abs(err_x)),   sqrt(mean(err_x.^2)));
fprintf('         Max |err_y|        : %.3e m   (RMSE: %.3e m)\n', max(abs(err_y)),   sqrt(mean(err_y.^2)));
fprintf('         Max |err_dxt|      : %.3e m/s (RMSE: %.3e m/s)\n', max(abs(err_dxt)), sqrt(mean(err_dxt.^2)));
fprintf('         Max |err_xo,yo|    : %.3e m / %.3e m\n\n', max(abs(err_xo)), max(abs(err_yo)));

%% =========================================================================
%  TEST 2 — Confronto critico Fase 1-2: simulink_match vs physics_exact
%  =========================================================================
params_ex1 = monza_default_params(1, 'physics_exact');
params_ex1.roll_inertia_factor = 1.0; % punto materiale scorrevole
[trace_ex1, ~] = rollout_fast(u_seq, params_ex1);

params_ex15 = monza_default_params(1, 'physics_exact');
params_ex15.roll_inertia_factor = 1.5; % disco pieno che rotola senza strisciare
[trace_ex15, ~] = rollout_fast(u_seq, params_ex15);

N_ex = min([N, length(trace_ex1.t), length(trace_ex15.t)]);
diff_ex1_x  = max(abs(trace_ex1.pose_ref(1:N_ex, 1)  - trace_fast.pose_ref(1:N_ex, 1)));
diff_ex15_x = max(abs(trace_ex15.pose_ref(1:N_ex, 1) - trace_fast.pose_ref(1:N_ex, 1)));

fprintf('[TEST 2] Confronto critico Fase 1-2 (simulink_match vs physics_exact)\n');
fprintf('         Scarto max |x| physics_exact (alpha=1.0, scorrevole) : %.4f m\n', diff_ex1_x);
fprintf('         Scarto max |x| physics_exact (alpha=1.5, rotolante)   : %.4f m\n\n', diff_ex15_x);

%% =========================================================================
%  TEST 3 — Benchmark di velocita' (monza_env_step vs Simulink)
%  =========================================================================
n_runs = 200;
tic;
for r = 1:n_runs
    [st_b, ~] = monza_reset(params_match);
    for k = 1:n_ctrl
        [st_b, ~, inf_b] = monza_env_step(st_b, u_seq(k), params_match);
        if inf_b.terminated, break; end
    end
end
t_fast_avg = toc / n_runs;
steps_per_sec = (n_runs * n_ctrl) / (t_fast_avg * n_runs);

fprintf('[TEST 3] Benchmark Velocita'' Computazionale\n');
fprintf('         TFM_SIMULACI_N1.slx : %.3f s / episodio\n', t_simulink);
fprintf('         monza_env_step.m    : %.5f s / episodio (speedup ~%.0fx, %.0f ctrl-steps/s)\n\n', ...
    t_fast_avg, t_simulink / t_fast_avg, steps_per_sec);

%% =========================================================================
%  TEST 4 — Validazione shared/monza_state_estimator.m (pulito e rumoroso OOD)
%  =========================================================================
% 4A) Dati puliti
[piso_est_clean, cad_est_clean] = run_estimator_over_trace(trace_fast, 1, 0.0);
% 4B) Dati rumorosi OOD (sigma = 2 mm su Pose Referencial)
rng(42);
[piso_est_noisy, cad_est_noisy] = run_estimator_over_trace(trace_fast, 1, 0.002);

true_piso = trace_fast.piso;
true_cad  = (trace_fast.cont == 1);
on_track_mask = (trace_fast.cont == 0 | trace_fast.cont == 2 | trace_fast.cont == 100);

acc_piso_clean = 100 * mean(piso_est_clean(on_track_mask) == true_piso(on_track_mask));
acc_cad_clean  = 100 * mean(cad_est_clean == true_cad);
acc_piso_noisy = 100 * mean(piso_est_noisy(on_track_mask) == true_piso(on_track_mask));
acc_cad_noisy  = 100 * mean(cad_est_noisy == true_cad);

fprintf('[TEST 4] Validazione shared/monza_state_estimator.m (solo uscite ufficiali)\n');
fprintf('         Pulito (sigma=0 mm)   : acc piso (su binario) = %.1f%% | acc in_caduta = %.1f%%\n', ...
    acc_piso_clean, acc_cad_clean);
fprintf('         OOD    (sigma=2 mm)   : acc piso (su binario) = %.1f%% | acc in_caduta = %.1f%%\n\n', ...
    acc_piso_noisy, acc_cad_noisy);

%% =========================================================================
%  TEST 5 — Verifica discesa completa fino al Piano 7 (goal con bug 6->7 corretti)
%  =========================================================================
% Controllore dimostrativo minimale basato SOLO su monza_state_estimator
% (nessun accesso ai DataStore) per verificare tutta la catena fino al Piano 7.
params_goal = monza_default_params(1, 'simulink_match'); % fix_piso67_bugs = true
[st_g, obs_g] = monza_reset(params_goal);
est_g = monza_state_estimator(obs_g.pose_ref, obs_g.vel_ref, 1, []);
max_piso_g = 1;
for k = 1:80
    x_cur = obs_g.pose_ref(1);
    v_cur = obs_g.vel_ref(1);
    if est_g.piso < 7
        if est_g.in_caduta
            % In caduta: raddrizza il disco per un atterraggio pulito
            u_g = 0.0;
        else
            % Velocita' moderata verso l'uscita (leggermente piu' sostenuta su piano 6)
            v_mag = 0.22;
            if est_g.piso == 6, v_mag = 0.28; end
            v_des = v_mag * est_g.dir_target;
            phi_x = atan(-1.08 * x_cur);
            a_des = 3.2 * v_cur + 4.0 * (v_des - v_cur);
            u_g = asin(max(-0.5, min(0.5, -a_des / 9.8))) - phi_x;
        end
    else
        % Sul piano 7: frenata decisa per stabilizzare al centro [-0.127, -0.025]
        x_mid = -0.0765;
        phi_x = atan(-1.08 * x_cur);
        a_des = 3.2 * v_cur + 14.0 * (x_mid - x_cur) - 9.0 * v_cur;
        u_g = asin(max(-0.65, min(0.65, -a_des / 9.8))) - phi_x;
    end
    [st_g, obs_g, info_g] = monza_env_step(st_g, u_g, params_goal);
    % Aggiorna lo stimatore sui sottostep interni (come a 30 Hz su Simulink)
    for j = 1:length(info_g.substeps_trace.t)
        est_g = monza_state_estimator( ...
            info_g.substeps_trace.pose_ref(j,:), ...
            info_g.substeps_trace.vel_ref(j,:), 1, est_g);
    end
    est_g = monza_state_estimator(obs_g.pose_ref, obs_g.vel_ref, 1, est_g);
    max_piso_g = max(max_piso_g, st_g.piso);
    if info_g.terminated
        break;
    end
end
fprintf('[TEST 5] Verifica discesa completa fino al Piano 7 (fix_piso67_bugs = true)\n');
fprintf('         Esito: reason = ''%s'', success = %d, max_piso = %d, t_fin = %.2f s\n\n', ...
    info_g.reason, info_g.success, max_piso_g, info_g.sim_time);

%% =========================================================================
%  GRAFICI DI VALIDAZIONE
%  =========================================================================
fig = figure('Visible', 'off', 'Position', [100 100 1250 850]);

subplot(2, 2, 1);
plot(tt, sim_sl.pose_ref(1:N, 1), 'k-', 'LineWidth', 2.2); hold on;
plot(tt, trace_fast.pose_ref(1:N, 1), 'r--', 'LineWidth', 1.4);
grid on; xlabel('Tempo [s]'); ylabel('x_{ref} [m]');
title(sprintf('Test 1: Match 1:1 x(t) — max |err| = %.2e m', max(abs(err_x))));
legend('TFM\_SIMULACI\_N1.slx', 'monza\_env\_step (simulink\_match)', 'Location', 'best');

subplot(2, 2, 2);
plot(tt, sim_sl.pose_ref(1:N, 2), 'k-', 'LineWidth', 2.2); hold on;
plot(tt, trace_fast.pose_ref(1:N, 2), 'r--', 'LineWidth', 1.4);
grid on; xlabel('Tempo [s]'); ylabel('y_{ref} [m]');
title(sprintf('Test 1: Match 1:1 y(t) — max |err| = %.2e m', max(abs(err_y))));
legend('TFM\_SIMULACI\_N1.slx', 'monza\_env\_step (simulink\_match)', 'Location', 'best');

subplot(2, 2, 3);
plot(tt(1:N_ex), trace_fast.pose_ref(1:N_ex, 1), 'k-', 'LineWidth', 1.8); hold on;
plot(tt(1:N_ex), trace_ex1.pose_ref(1:N_ex, 1), 'b--', 'LineWidth', 1.5);
plot(tt(1:N_ex), trace_ex15.pose_ref(1:N_ex, 1), 'm:', 'LineWidth', 1.8);
grid on; xlabel('Tempo [s]'); ylabel('x_{ref} [m]');
title('Test 2: simulink\_match vs physics\_exact (Fase 1-2)');
legend('simulink\_match', 'physics\_exact (\alpha=1.0)', 'physics\_exact (\alpha=1.5)', 'Location', 'best');

subplot(2, 2, 4);
stairs(trace_fast.t, true_piso, 'k-', 'LineWidth', 2.0); hold on;
stairs(trace_fast.t, piso_est_clean, 'g--', 'LineWidth', 1.4);
stairs(trace_fast.t, piso_est_noisy, 'r:', 'LineWidth', 1.4);
ylim([0.5 7.5]); grid on; xlabel('Tempo [s]'); ylabel('Piano (piso)');
title(sprintf('Test 4: Stimatore piano (pulito %.1f%%, OOD 2mm %.1f%%)', acc_piso_clean, acc_piso_noisy));
legend('Vero (interno)', 'Stimato (pulito)', 'Stimato (OOD 2mm)', 'Location', 'northwest');

saveas(fig, fullfile(results_dir, 'validate_sim_results.png'));
close(fig);

fprintf('Grafico di validazione salvato in: %s\n', fullfile(results_dir, 'validate_sim_results.png'));

%% =========================================================================
%  HELPER LOCALI
%  =========================================================================
function [tr, last_info] = rollout_fast(u_seq, params)
    [st, ~] = monza_reset(params);
    tr.t = []; tr.pose_iner = []; tr.pose_ref = []; tr.vel_ref = [];
    tr.cont = []; tr.piso = [];
    last_info = [];
    for k = 1:length(u_seq)
        [st, ~, info] = monza_env_step(st, u_seq(k), params);
        last_info = info;
        if ~isempty(info.substeps_trace)
            s = info.substeps_trace;
            tr.t         = [tr.t;         s.t];
            tr.pose_iner = [tr.pose_iner; s.pose_iner];
            tr.pose_ref  = [tr.pose_ref;  s.pose_ref];
            tr.vel_ref   = [tr.vel_ref;   s.vel_ref];
            tr.cont      = [tr.cont;      s.cont];
            tr.piso      = [tr.piso;      s.piso];
        end
        if info.terminated
            break;
        end
    end
end

function [piso_est, cad_est] = run_estimator_over_trace(tr, dificultad, noise_std)
    N = length(tr.t);
    piso_est = zeros(N, 1);
    cad_est  = false(N, 1);
    est = [];
    for k = 1:N
        p_ref = tr.pose_ref(k, :) + noise_std * randn(1, 2);
        v_ref = tr.vel_ref(k, :);
        est = monza_state_estimator(p_ref, v_ref, dificultad, est);
        piso_est(k) = est.piso;
        cad_est(k)  = est.in_caduta;
    end
end
