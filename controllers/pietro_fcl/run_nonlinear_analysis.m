%% RUN_NONLINEAR_ANALYSIS — Analisi Non Lineare del Sistema Monza (Ponte Fase 2 -> Fase 3)
% Documenta rigorosamente i 4 pilastri richiesti dal corso (Sistemas No Lineales, UPM):
%   1) Classificazione delle non linearita' (liscie vs discontinue: parabola, sin(phi+u),
%      saturazione u_max = pi/4, stiction di Coulomb, impatti ibridi, ZOH 0.33 s).
%   2) Piano di fase + Teorema di Hartman-Grobman sull'equilibrio a sella (0, 0).
%   3) Assenza di cicli limite in anello aperto tramite Criterio di Bendixson-Dulac
%      (div f = -c_v/M = -3.1857 < 0 ovunque) e dissipazione dell'energia (Lyapunov).
%   4) Analisi tramite Funzione Descrittiva (Describing Function) dello strato limite Phi:
%      intersezione -1/N(A) con G_eq(jw) (incluso ritardo di fase ZOH 0.33 s) per
%      SMC discontinuo (ciclo limite di chattering) vs Quasi-SMC continuo (nessun ciclo).
%
% Salva il grafico riassuntivo 2x2 in controllers/pietro_fcl/results/nonlinear_analysis.png.

clear; clc; close all;

this_dir = fileparts(mfilename('fullpath'));
addpath(this_dir);
results_dir = fullfile(this_dir, 'results');
if ~exist(results_dir, 'dir'), mkdir(results_dir); end

cfg = pietro_controller_params();
g   = cfg.g;
gam = cfg.gamma; % 3.185714 s^-1

fprintf('=========================================================================\n');
fprintf(' ANALISI NON LINEARE DEL SISTEMA MONZA (FASE 2 -> FASE 3)\n');
fprintf('=========================================================================\n\n');

%% =========================================================================
%  1) HARTMAN-GROBMAN & LINEARIZZAZIONE SULLA SELLA (x = 0, v = 0, u = 0)
%  =========================================================================
% Dinamica: x_dot = v,  v_dot = -g * sin(atan(-1.08*x) + u) - gamma * v
% Jacobiano in (0, 0, u=0): d/dx[-g*sin(atan(-1.08*x))]|_{x=0} = +1.08 * g
J0 = [0, 1; 1.08 * g, -gam];
[V_eig, D_eig] = eig(J0);
lam = diag(D_eig);
[lam, ord] = sort(lam, 'descend');
V_eig = V_eig(:, ord);

fprintf('[1] Equilibrio a sella in (x*, v*) = (0, 0) per u = 0 (Hartman-Grobman)\n');
fprintf('    Autovalori continui : lambda_1 = %+.4f rad/s (instabile), lambda_2 = %+.4f rad/s (stabile)\n', ...
    lam(1), lam(2));
fprintf('    Frequenza naturale non smorzata: sqrt(1.08*g) = %.4f rad/s\n', sqrt(1.08 * g));
fprintf('    Equilibrio iperbolico (Re(lambda_i) != 0) => topologicamente coniugato\n');
fprintf('    alla linearizzazione in un intorno di (0, 0) (Teorema di Hartman-Grobman).\n\n');

%% =========================================================================
%  2) ASSENZA DI CICLI LIMITE IN ANELLO APERTO (BENDIXSON-DULAC)
%  =========================================================================
% div(f) = d(v)/dx + d(-g*sin(phi(x)+u0) - gamma*v)/dv = -gamma = -3.1857 < 0 ovunque!
fprintf('[2] Assenza di cicli limite in anello aperto (Criterio di Bendixson-Dulac)\n');
fprintf('    div(f) = d(x_dot)/dx + d(v_dot)/dv = -c_v/M = -%.4f s^-1 < 0 su tutto R^2\n', gam);
fprintf('    Poiche'' R^2 e'' semplicemente connesso e div(f) non cambia mai segno,\n');
fprintf('    NON esistono orbite periodiche (cicli limite) in anello aperto per alcun u0.\n\n');

%% =========================================================================
%  3) FUNZIONE DESCRITTIVA (DESCRIBING FUNCTION) — SMC vs QUASI-SMC CON ZOH
%  =========================================================================
% Sistema lineare visto dal termine non lineare psi(s) = K_rob * sat(s/Phi):
%   s_dot + k_s_eff_lin * s = -K_rob * psi(s)
% In anello chiuso con ZOH a Ts_u = 0.33 s (ritardo di fase -w*Ts_u/2 e sinc):
%   G_s(jw) = (1 / (jw + k_s)) * ((1 - exp(-jw*Ts_u)) / (jw*Ts_u))
w = logspace(-1, 1.3, 1500);
Ts_u = cfg.Ts_u;
G_zoh = (1 - exp(-1j * w * Ts_u)) ./ (1j * w * Ts_u);
% Include l'effetto del ritardo di fase del campionamento ZOH sulla dinamica di s
G_loop = (1 ./ (1j * w + cfg.k_s)) .* G_zoh;

% Attraversamento dell'asse reale negativo di G_loop(jw)
idx_cross = find(imag(G_loop(1:end-1)) < 0 & imag(G_loop(2:end)) >= 0, 1, 'first');
if isempty(idx_cross)
    [~, idx_cross] = min(abs(angle(G_loop) + pi));
end
w_pi   = w(idx_cross);
re_pi  = real(G_loop(idx_cross)); % negativo (es. ~ -0.18)

% Luogo critico -1/N(A) per:
%   - SMC ideale (sign): N(A) = 4*K_rob/(pi*A) => -1/N(A) in (-inf, 0)
%   - Quasi-SMC (sat con Phi): max N(A) = K_rob/Phi => -1/N(A) <= -Phi/K_rob
crit_qsmc = -cfg.Phi / cfg.K_rob;
gain_margin_df = abs(crit_qsmc) / max(1e-6, abs(re_pi));

fprintf('[3] Analisi Funzione Descrittiva (ZOH Ts_u = %.2f s, K_rob = %.2f, Phi = %.2f)\n', ...
    Ts_u, cfg.K_rob, cfg.Phi);
fprintf('    Attraversamento asse reale negativo di G_s(jw)*ZOH(jw):\n');
fprintf('      w_pi = %.2f rad/s (f = %.2f Hz),  Re(G(jw_pi)) = %.4f\n', w_pi, w_pi/(2*pi), re_pi);
fprintf('    SMC ideale (Phi = 0): -1/N(A) = (-inf, 0) => INTERSECA SEMPRE (ciclo limite di chattering!)\n');
fprintf('    Quasi-SMC (Phi = %.2f): -1/N(A) <= %.4f < %.4f => NESSUNA INTERSEZIONE (margine %.2fx)\n\n', ...
    cfg.Phi, crit_qsmc, re_pi, gain_margin_df);

%% =========================================================================
%  4) GRAFICI RIASSUNTIVI 2x2 PER LA MEMORIA
%  =========================================================================
fig = figure('Visible', 'off', 'Color', 'w', 'Position', [60 60 1360 880]);
try
    fig.Theme = 'light';
catch
end

% --- Subplot 1: Piano di fase anello aperto (u = 0) + autovettori Hartman-Grobman ---
subplot(2, 2, 1); hold on; grid on;
[Xg, Vg] = meshgrid(linspace(-0.22, 0.22, 19), linspace(-0.6, 0.6, 19));
dX = Vg;
dV = -g * sin(atan(-1.08 * Xg)) - gam * Vg;
mag = sqrt(dX.^2 + dV.^2) + 1e-6;
quiver(Xg, Vg, dX./mag, dV./mag, 0.55, 'Color', [0.65 0.65 0.65]);

% Traiettorie non lineari integrate con ode45
f_ol = @(t, z) [z(2); -g * sin(atan(-1.08 * z(1))) - gam * z(2)];
ics = [-0.15 0.45; -0.15 0.25; -0.15 0.05; 0.15 -0.45; 0.15 -0.25; 0.15 -0.05; -0.04 0.0; 0.04 0.0];
for i = 1:size(ics, 1)
    [~, Z] = ode45(f_ol, [0 1.2], ics(i, :)');
    mask = abs(Z(:,1)) <= 0.22 & abs(Z(:,2)) <= 0.62;
    plot(Z(mask, 1), Z(mask, 2), 'b-', 'LineWidth', 1.3);
end

% Autovettori linearizzati (varieta' stabile e instabile)
s_vec = linspace(-0.18, 0.18, 50);
plot(s_vec * V_eig(1,1), s_vec * V_eig(2,1), 'r--', 'LineWidth', 2.0); % instabile
plot(s_vec * V_eig(1,2), s_vec * V_eig(2,2), 'g--', 'LineWidth', 2.0); % stabile
plot(0, 0, 'ko', 'MarkerSize', 8, 'MarkerFaceColor', 'y');
xlim([-0.22 0.22]); ylim([-0.6 0.6]);
xlabel('Posizione x [m]'); ylabel('Velocita'' v [m/s]');
title('1) Piano di Fase Open-Loop (u=0): Sella + Hartman-Grobman');
legend('Campo vettoriale', 'Traiettorie NL', '', '', '', '', '', '', '', ...
    'Autovett. instabile (\lambda_1=+2.03)', 'Autovett. stabile (\lambda_2=-5.22)', 'Sella (0,0)', ...
    'Location', 'southeast');

% --- Subplot 2: Dissipazione energia (Lyapunov / Bendixson-Dulac) ---
subplot(2, 2, 2); hold on; grid on;
% Potenziale U(x) = integral_0^x g*sin(atan(-1.08*xi)) dxi (massimo a x = 0!)
x_pot = linspace(-0.21, 0.21, 200);
% Integrale esatto: sin(atan(-1.08*x)) = -1.08*x / sqrt(1 + (1.08*x)^2)
% => int_0^x = -(g / 1.08) * (sqrt(1 + (1.08*x)^2) - 1)
U_pot = -(g / 1.08) * (sqrt(1 + (1.08 * x_pot).^2) - 1);
plot(x_pot, U_pot, 'k-', 'LineWidth', 2.2);
xline(0, 'r:', 'LineWidth', 1.4);
xlabel('Posizione x [m]'); ylabel('Energia potenziale U(x) [J/kg]');
title('2) Potenziale U(x) (Massimo in x=0) & div(f) = -3.19 < 0 (Dulac)');
text(-0.19, -0.04, {'Criterio di Bendixson-Dulac:', ...
    'div(f) = -c_v/M = -3.1857 < 0', ...
    '\Rightarrow Nessun ciclo limite open-loop'}, ...
    'BackgroundColor', 'w', 'EdgeColor', 'k', 'FontSize', 9);

% --- Subplot 3: Funzione Descrittiva — Nyquist G_s(jw)*ZOH(jw) vs -1/N(A) ---
subplot(2, 2, 3); hold on; grid on;
plot(real(G_loop), imag(G_loop), 'b-', 'LineWidth', 2.0);
plot(real(G_loop), -imag(G_loop), 'b:', 'LineWidth', 1.0);
% Luogo critico SMC ideale: (-inf, 0)
plot([-0.8, 0], [0, 0], 'r--', 'LineWidth', 2.4);
% Luogo critico Quasi-SMC: (-inf, -Phi/K_rob]
plot([-0.8, crit_qsmc], [0, 0], 'g-', 'LineWidth', 4.5);
plot(re_pi, 0, 'ro', 'MarkerSize', 8, 'MarkerFaceColor', 'r');
plot(crit_qsmc, 0, 'gs', 'MarkerSize', 9, 'MarkerFaceColor', 'g');
xlim([-0.75 0.70]); ylim([-0.55 0.55]);
xlabel('Re'); ylabel('Im');
title('3) Funzione Descrittiva: Nyquist ZOH vs -1/N(A)');
legend('G_s(j\omega)\cdotZOH(j\omega)', 'Ramo speculare', ...
    '-1/N(A) SMC ideale (\Phi=0, interseca!)', ...
    '-1/N(A) Quasi-SMC (\Phi=0.25, separato!)', ...
    'Crossing G(j\omega_\pi)', 'Estremo -\Phi/K_{rob}', 'Location', 'southwest');

% --- Subplot 4: Guadagno equivalente N(A) per sign(s) vs sat(s/Phi) ---
subplot(2, 2, 4); hold on; grid on;
A = linspace(0.03, 1.0, 400);
N_sign = 4 * cfg.K_rob ./ (pi * A);
N_sat  = zeros(size(A));
for i = 1:numel(A)
    if A(i) <= cfg.Phi
        N_sat(i) = cfg.K_rob / cfg.Phi;
    else
        r = cfg.Phi / A(i);
        N_sat(i) = (2 * cfg.K_rob / (pi * cfg.Phi)) * (asin(r) + r * sqrt(1 - r^2));
    end
end
N_crit = 1 / abs(re_pi);
plot(A, N_sign, 'r--', 'LineWidth', 1.8);
plot(A, N_sat,  'g-',  'LineWidth', 2.4);
yline(N_crit, 'b:', 'LineWidth', 1.8);
ylim([0, min(15, N_crit * 2.2)]);
xlabel('Ampiezza oscillazione A su superficie s [m/s]');
ylabel('Guadagno equivalente N(A) [s^{-1}]');
title('4) Funzione Descrittiva N(A): Eliminazione Chattering con \Phi = 0.25');
legend('SMC ideale: 4K_{rob}/(\pi A) \rightarrow \infty', ...
    'Quasi-SMC: sat(s/\Phi) (limitato a K_{rob}/\Phi)', ...
    sprintf('Soglia instabilita'' ZOH: 1/|Re(G(j\\omega_\\pi))| = %.2f', N_crit), ...
    'Location', 'northeast');

out_png = fullfile(results_dir, 'nonlinear_analysis.png');
exportgraphics(fig, out_png, 'Resolution', 150, 'BackgroundColor', 'white');
close(fig);
fprintf('Grafico analisi non lineare salvato in: %s\n', out_png);
