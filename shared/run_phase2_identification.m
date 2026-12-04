%% FASE 2 — Identificazione Sperimentale su Simulink (TFM_SIMULACI_N1.slx)
% Esegue 4 esperimenti open-loop sul blocco ufficiale del professore
% (senza modificare official_sim/) per identificare dai dati:
%   1) Smorzamento viscoso c_v / M (e c_v noto M = 0.007 kg)
%   2) Velocita' iniziale di stacco V_0 e soglia angolare di partenza
%   3) Periodo dello Zero-Order Hold in ingresso (Ts*10 = 0.33 s)
%   4) Soglie di attrito statico di Coulomb (blocco e ripartenza)
%
% Salva grafici e riepilogo numerico in shared/results/.

clear; clc; close all;

this_dir = fileparts(mfilename('fullpath'));
addpath(this_dir);
results_dir = fullfile(this_dir, 'results');
if ~exist(results_dir, 'dir'), mkdir(results_dir); end

Ts = 0.033;
g  = 9.8;
M_nom = 0.007;

fprintf('=============================================================\n');
fprintf(' FASE 2: IDENTIFICAZIONE OPEN-LOOP SU TFM_SIMULACI_N1.slx\n');
fprintf('=============================================================\n\n');

%% =========================================================================
%  ESPERIMENTO 1 — Identificazione smorzamento viscoso c_v / M
%  =========================================================================
% Usiamo Diff. 3 (piano 1 lungo fino a x1d = 0.12394) con inclinazione
% costante u = -0.25 rad (rotazione oraria -> la moneta scivola verso destra).
u1_const = -0.25;
t1 = (0:Ts:1.5)';
u1 = u1_const * ones(size(t1));
sim1 = sim_official_monza(3, t1, u1, t1(end));

x1   = sim1.pose_ref(:, 1);
y1   = sim1.pose_ref(:, 2);
dxt1 = sim1.vel_ref(:, 1);
tt1  = sim1.t;

% Seleziona solo i campioni in cui la moneta e' in moto sul piano 1:
% - e' gia' partita (x > -0.1075 e dxt > 0.01)
% - e' ancora sul piano 1 (residuo verticale dalla parabola 1 < 1e-4)
res_piso1 = abs(y1 - (-0.54 * x1.^2 + 0.1143));
on_track1 = (res_piso1 < 1e-4) & (dxt1 > 0.01) & (x1 > -0.1075);

% Accelerazione discreta Forward Euler: d2x(k) = (dxt(k+1) - dxt(k)) / Ts
idx1 = find(on_track1(1:end-1) & on_track1(2:end));
% Escludi il primo campione di transizione (reset integratore)
idx1 = idx1(2:end-1);

d2x_meas = (dxt1(idx1+1) - dxt1(idx1)) / Ts;
a_grav   = -g * sin(atan(-1.08 * x1(idx1)) + u1_const);

% Modello: d2x = a_grav - (c_v/M) * dxt  =>  (a_grav - d2x) = (c_v/M) * dxt
y_reg = a_grav - d2x_meas;
phi_reg = dxt1(idx1);
cv_over_M_hat = (phi_reg' * y_reg) / (phi_reg' * phi_reg);
cv_hat = cv_over_M_hat * M_nom;
tau_hat = 1 / cv_over_M_hat;
rmse_exp1 = sqrt(mean((y_reg - cv_over_M_hat * phi_reg).^2));

fprintf('[EXP 1] Smorzamento viscoso (Diff. 3, u = %.2f rad, N = %d campioni)\n', u1_const, numel(idx1));
fprintf('        c_v / M stimato = %.6f s^-1  (atteso: %.6f s^-1)\n', cv_over_M_hat, 0.0223/0.007);
fprintf('        c_v stimato     = %.6f N*s/m (atteso: 0.022300)\n', cv_hat);
fprintf('        Costante tempo  = %.4f s       (RMSE fit: %.2e m/s^2)\n\n', tau_hat, rmse_exp1);

%% =========================================================================
%  ESPERIMENTO 2 — Identificazione V_0 e soglia angolare di stacco iniziale
%  =========================================================================
% Applichiamo una scala decrescente di u (a gradini ogni 0.33 s) partendo da
% u = 0 rad fino a u = -0.16 rad per catturare esattamente il primo istante
% di stacco dal fermo iniziale (x = -0.11).
t2 = (0:Ts:3.0)';
u2 = zeros(size(t2));
u_steps_exp2 = [0.00, -0.04, -0.07, -0.085, -0.095, -0.11, -0.13, -0.16, -0.16, -0.16];
for k = 1:length(t2)
    blk = min(floor(t2(k) / (10*Ts)) + 1, length(u_steps_exp2));
    u2(k) = u_steps_exp2(blk);
end
sim2 = sim_official_monza(3, t2, u2, t2(end));

x2   = sim2.pose_ref(:, 1);
dxt2 = sim2.vel_ref(:, 1);
tt2  = sim2.t;

% Primo campione in cui la velocita' diventa non nulla (stacco da cont=100)
k_launch = find(abs(dxt2) > 1e-4, 1, 'first');
V0_hat = dxt2(k_launch);
x0_launch_hat = x2(k_launch);
u_launch = u2(max(1, floor((k_launch-1)/10)*10 + 1)); % valore tenuto dallo ZOH
phi_init = atan(-1.08 * (-0.11)); % pendenza parabola in x = -0.11 (+0.1182 rad)
ang_moneda_launch = phi_init + u_launch;

fprintf('[EXP 2] Stacco iniziale da piano 1 (rampa a gradini)\n');
fprintf('        Istante di stacco t = %.3f s (campione %d)\n', tt2(k_launch), k_launch);
fprintf('        x_0_mov stimato     = %.4f m   (atteso: -0.1070 m)\n', x0_launch_hat);
fprintf('        V_0 stimato         = %.5f m/s (atteso: 0.05000 m/s)\n', V0_hat);
fprintf('        u allo stacco       = %.4f rad => ang_moneda = %.4f rad (soglia < 0.03 rad)\n\n', ...
    u_launch, ang_moneda_launch);

%% =========================================================================
%  ESPERIMENTO 3 — Verifica dello Zero-Order Hold in ingresso (0.33 s)
%  =========================================================================
% Lanciamo la moneta con u = -0.25 rad, poi invertiamo bruscamente il comando
% a u = +0.25 rad esattamente a t = 0.43 s (dentro la finestra ZOH [0.33, 0.66)).
% Se c'e' uno ZOH a 0.33 s, l'impianto deve ignorare il cambio fino a t = 0.66 s!
t3 = (0:Ts:1.32)';
t_cmd_switch = 0.43; % intenzionalmente NON multiplo di 0.33 s
u3 = -0.25 * ones(size(t3));
u3(t3 >= t_cmd_switch) = +0.25;
sim3 = sim_official_monza(3, t3, u3, t3(end));

x3   = sim3.pose_ref(:, 1);
y3   = sim3.pose_ref(:, 2);
dxt3 = sim3.vel_ref(:, 1);
tt3  = sim3.t;

% Ricostruiamo u_eff(k) invertendo l'equazione del binario sui campioni validi
d2x3 = (dxt3(2:end) - dxt3(1:end-1)) / Ts;
arg_asin = max(-1, min(1, -(d2x3 + cv_over_M_hat * dxt3(1:end-1)) / g));
u_eff3 = asin(arg_asin) - atan(-1.08 * x3(1:end-1));
tt3_mid = tt3(1:end-1);

% Trova il primo campione dopo t_cmd_switch in cui u_eff cambia di > 0.1 rad
k_after = find(tt3_mid >= t_cmd_switch);
k_eff_switch = k_after(find(abs(u_eff3(k_after) - (-0.25)) > 0.1, 1, 'first'));
t_eff_switch = tt3_mid(k_eff_switch);

fprintf('[EXP 3] Verifica Zero-Order Hold (Ts*10 = 0.33 s)\n');
fprintf('        Comando u commutato a t = %.3f s (-0.25 -> +0.25 rad)\n', t_cmd_switch);
fprintf('        Effetto misurato su u_eff a t = %.3f s (ritardo ZOH = %.3f s)\n', ...
    t_eff_switch, t_eff_switch - t_cmd_switch);
fprintf('        Allineato al multiplo di 0.33 s? t = 0.660 s -> %s\n\n', ...
    string(abs(t_eff_switch - 0.66) < 0.04));

%% =========================================================================
%  ESPERIMENTO 4 — Soglie di attrito statico di Coulomb (cont == 2)
%  =========================================================================
% Strategia: lanciamo la moneta dal punto iniziale verso il vertice x ~ 0
% del piano 1 (Diff. 3) con u = -0.25 rad per 0.33 s (arriva a x ~ -0.053 m
% con dxt ~ 0.32 m/s), poi freniamo dolcemente con u = +0.03 rad per 0.33 s
% cosi' si ferma vicino al vertice x ~ 0, teniamo disco piatto u = 0 per
% agganciare cont == 2 (|dxt| < 0.02, |ang_moneda| < 0.01), infine applichiamo
% una rampa lenta di -0.004 rad ogni 0.33 s per misurare la soglia di
% ripartenza (|ang_moneda| > 0.02 rad).
t4 = (0:Ts:6.60)';
u4 = zeros(size(t4));
for k = 1:length(t4)
    tk = t4(k);
    if tk < 0.33
        u4(k) = -0.25;        % lancio verso il vertice del piano 1
    elseif tk < 0.66
        u4(k) = +0.03;        % frenata dolce fino a x ~ 0
    elseif tk < 1.32
        u4(k) = 0.00;         % disco piatto vicino al vertice -> entra in cont == 2
    else
        % Rampa lenta a gradini di -0.004 rad ogni 0.33 s (da t = 1.32 s)
        step_idx = floor((tk - 1.32) / (10*Ts)) + 1;
        u4(k) = -0.004 * step_idx;
    end
end
sim4 = sim_official_monza(3, t4, u4, t4(end));

x4   = sim4.pose_ref(:, 1);
dxt4 = sim4.vel_ref(:, 1);
tt4  = sim4.t;

% Valore effettivo dello ZOH a ogni campione di tt4
u4_zoh = zeros(size(tt4));
for k = 1:length(tt4)
    idx_z = min(floor((k-1)/10)*10 + 1, length(u4));
    u4_zoh(k) = u4(idx_z);
end

% Identifica intervallo di blocco in cont == 2 (NON cont == 100 a x = -0.11!)
dx_step4 = abs(diff(x4));
idx_after_brake = find(tt4(1:end-1) >= 0.70 & x4(1:end-1) > -0.08);
stuck_mask = (dx_step4 < 1e-9) & (x4(1:end-1) > -0.08);
k_stuck_rel = find(stuck_mask(idx_after_brake), 1, 'first');

if ~isempty(k_stuck_rel)
    k_stuck = idx_after_brake(k_stuck_rel);
    k_break_rel = find(~stuck_mask(k_stuck:end), 1, 'first');
    if ~isempty(k_break_rel)
        k_break = k_stuck + k_break_rel - 1;
    else
        k_break = length(tt4);
    end
    ang4 = atan(-1.08 * x4) + u4_zoh;
    ang_stuck_entry = ang4(k_stuck);
    ang_break_free  = ang4(k_break);
    fprintf('[EXP 4] Attrito statico di Coulomb (stiction cont == 2)\n');
    fprintf('        Blocco rilevato a t = %.3f s (x = %.4f m, |ang_moneda| = %.4f rad < 0.01)\n', ...
        tt4(k_stuck), x4(k_stuck), abs(ang_stuck_entry));
    fprintf('        Ripartenza a      t = %.3f s (|ang_moneda| = %.4f rad, soglia > 0.02)\n\n', ...
        tt4(k_break), abs(ang_break_free));
else
    k_stuck = NaN; k_break = NaN; ang_stuck_entry = NaN; ang_break_free = NaN;
    fprintf('[EXP 4] Nota: stiction cont==2 non agganciato (x finale = %.4f m).\n\n', x4(end));
end

%% =========================================================================
%  SALVATAGGIO RISULTATI E GRAFICI RIASSUNTIVI
%  =========================================================================
phase2.cv_over_M_hat = cv_over_M_hat;
phase2.cv_hat        = cv_hat;
phase2.tau_hat       = tau_hat;
phase2.rmse_exp1     = rmse_exp1;
phase2.V0_hat        = V0_hat;
phase2.x0_launch_hat = x0_launch_hat;
phase2.ang_launch    = ang_moneda_launch;
phase2.t_cmd_switch  = t_cmd_switch;
phase2.t_eff_switch  = t_eff_switch;
phase2.ang_stuck     = ang_stuck_entry;
phase2.ang_break     = ang_break_free;

save(fullfile(results_dir, 'phase2_results.mat'), 'phase2');

fig = figure('Visible', 'off', 'Position', [100 100 1200 820]);

% Subplot 1: Regressione lineare c_v / M
subplot(2, 2, 1);
plot(phi_reg, y_reg, 'bo', 'MarkerSize', 6, 'LineWidth', 1.2); hold on;
x_line = linspace(0, max(phi_reg)*1.05, 50);
plot(x_line, cv_over_M_hat * x_line, 'r-', 'LineWidth', 1.8);
grid on;
xlabel('Velocita'' $\dot{x}$ [m/s]', 'Interpreter', 'latex');
ylabel('$a_g - \ddot{x}$ [m/s$^2$]', 'Interpreter', 'latex');
title(sprintf('Exp 1: Fit c_v/M = %.4f s^{-1} (c_v = %.5f)', cv_over_M_hat, cv_hat));
legend('Dati Simulink', 'Regressione OLS', 'Location', 'northwest');

% Subplot 2: Stacco iniziale V_0
subplot(2, 2, 2);
yyaxis left;
plot(tt2, dxt2, 'b-', 'LineWidth', 1.6); hold on;
plot(tt2(k_launch), dxt2(k_launch), 'ro', 'MarkerSize', 8, 'LineWidth', 1.8);
ylabel('Velocita'' dxt [m/s]');
yyaxis right;
stairs(t2, u2, 'k--', 'LineWidth', 1.2);
ylabel('Ingresso u [rad]');
xlim([0 max(tt2)]); grid on; xlabel('Tempo [s]');
title(sprintf('Exp 2: Stacco a t=%.2fs, V_0=%.4f m/s', tt2(k_launch), V0_hat));

% Subplot 3: Verifica ZOH 0.33 s
subplot(2, 2, 3);
stairs(t3, u3, 'k--', 'LineWidth', 1.4); hold on;
stairs(tt3_mid, u_eff3, 'b-', 'LineWidth', 1.8);
xline(t_cmd_switch, 'r:', 'LineWidth', 1.3);
xline(0.66, 'g:', 'LineWidth', 1.3);
xlim([0 max(tt3)]); ylim([-0.35 0.35]); grid on;
xlabel('Tempo [s]'); ylabel('Angolo disco [rad]');
title(sprintf('Exp 3: ZOH 0.33 s (cmd @ %.2fs -> eff @ %.2fs)', t_cmd_switch, t_eff_switch));
legend('u comandato', 'u_{eff} ricostruito', 'Switch cmd', 'Bordo ZOH 0.66s', 'Location', 'northwest');

% Subplot 4: Attrito statico Coulomb
subplot(2, 2, 4);
yyaxis left;
plot(tt4, x4, 'b-', 'LineWidth', 1.6); hold on;
if ~isnan(k_stuck)
    xline(tt4(k_stuck), 'r--', 'LineWidth', 1.2);
    xline(tt4(k_break), 'g--', 'LineWidth', 1.2);
end
ylabel('Posizione x [m]');
yyaxis right;
stairs(t4, u4, 'k:', 'LineWidth', 1.3);
ylabel('Ingresso u [rad]');
xlim([0 max(tt4)]); grid on; xlabel('Tempo [s]');
title('Exp 4: Stiction Coulomb (blocco e ripartenza)');

saveas(fig, fullfile(results_dir, 'phase2_identification.png'));
close(fig);

fprintf('Grafico salvato in: %s\n', fullfile(results_dir, 'phase2_identification.png'));
fprintf('Risultati salvati in: %s\n', fullfile(results_dir, 'phase2_results.mat'));
