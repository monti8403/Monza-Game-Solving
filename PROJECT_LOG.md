# Project Log — Monza (Sistemas No Lineales)

Registro cronologico delle modifiche significative, decisioni architetturali e stato di avanzamento delle fasi d'esame.

---

## Storico Modifiche e Decisioni

| Data | Autore | Branch | Area | Modifiche / Decisioni |
| :--- | :--- | :--- | :--- | :--- |
| 2026-12-01 | Lorenzo | `main` | Repo / Setup | Bootstrap repository condivisa (`official_sim/`, `shared/`, `controllers/lorenzo_rl/`, `controllers/pietro_fcl/`, `docs/`, `.agents/rules/`). Verificata ground truth di `TFM_SIMULACI_N1.slx`: ZOH ingresso `U` a `0.33 s` (`Ts*10`), integratori Forward Euler a `Ts = 0.033 s`, `g = 9.8`, equazione diretta in $\ddot{x}$, assenza di termini $\dot{u}/\ddot{u}$, bug di `solver.m`. Congelati contratti in `INTERFACES.md` e workflow a branch separati (`lorenzo/rl`, `pietro/fcl`). |
| 2026-12-02 | Lorenzo | `shared/fast-sim` | Fase 2 / `shared/` | Aggiunta regola stile accademico Master UPM in `.agents/rules/00-project-workflow.md`. Implementati ed eseguiti su MATLAB: (1) Fase 2 (`shared/sim_official_monza.m`, `shared/run_phase2_identification.m`) con 4 esperimenti open-loop su `TFM_SIMULACI_N1.slx` ($c_v/M = 3.1857\text{ s}^{-1}$ RMSE $8.16\times 10^{-16}$, $V_0 = 0.0500\text{ m/s}$, ZOH `0.33 s` verificato, stiction Coulomb `[0.0095, 0.0225] rad`); (2) simulatore veloce (`shared/monza_default_params.m`, `shared/monza_reset.m`, `shared/monza_env_step.m`, `u_max = pi/4`) con `simulink_match` + `physics_exact` (Eulero-Lagrange completo + RK4 + `roll_inertia_factor`), correggendo di default i 3 bug oggettivi scoperti (`solver.m` `+0.16`, `solver.m` indice fisso `pto_choque(3,1)` rotto in R2025b, `MAIN` `case 7` `xo >= x7i \|\| xo < x7d`); (3) validazione `shared/validate_sim.m` (match forense 1:1 `3.47e-18 m`, `>11k ctrl-steps/s`, discesa completa `1->7` `goal` in `7.76 s`); (4) stimatore anti-cheating `shared/monza_state_estimator.m` (`96.6%` acc. `piso` anche con rumore OOD `2 mm`). |
| 2026-12-04 | Lorenzo & Pietro | `shared/fast-sim` -> `main` | Contratti / Merge | Cross-check completato da Pietro su MATLAB (confermati Fase 2, `validate_sim.m`, `physics_exact` e `monza_state_estimator.m`). Approvato e congelato `u_max = pi/4` in `INTERFACES.md` (con note su `cand_piso`/`cand_count`, `fix_piso67_bugs` e valutazione Piano 7 su `Monza_simulacion.slx`). Eseguito merge `shared/fast-sim` $\to$ `main`. |
| 2026-12-14 | Pietro | `pietro/fcl` | Fase 3 / Livello 0 (`controllers/pietro_fcl/`) | Progettata architettura a 2 livelli (FSM + FCL/Artstein + Quasi-SMC discreto con flag ablation `K_rob`). Implementati `pietro_controller_params.m`, `fcl_qsmc_law.m` (inversione esatta con saturazione dipendente dallo stato $w_{\text{sat}}\in[\sin(\phi-u_{\max}),\sin(\phi+u_{\max})]$ e compensazione ZOH al punto medio $\phi(x + \frac{1}{2}T_{s,u}\dot{x})$) e `test_level0_single_track.m`. Verificati su `shared/monza_env_step.m`: poli discreti ZOH a 10 sottostep $\max|z| \le 0.595$ su $c_v \pm 30\%$ (vs anello aperto $z_1 = 1.912$), stabilizzazione sella $x=0$ in `0.83 s` senza overshoot (`jitter 0.04` vs `0.46 rad/s` SMC discontinuo), tracking velocità `0.12..0.28 m/s` con errore $\le 0.013\text{ m/s}$ e 6/6 scenari OOD stabilizzati (`c_v ±30%`, `physics_exact` $\alpha=1.0, 1.5$, rumore `2 mm` + ritardo `33 ms`). |
| 2026-12-14 | Pietro | `pietro/fcl` | Fase 3 / Livello 1 (`controllers/pietro_fcl/`) | Implementati Livello Alto (`monza_fsm_planner.m` con gestione debounce `cand_piso`/`cand_count`, `WALL_PROTECT`, `PRE_EXIT_CATCH` predittivo ZOH su Piano 6→7, `FREE_FALL_CATCH` con $u_{\text{catch},6}\in[-0.14,-0.13]\text{ rad}$ attorno a $u_{\text{eq},7}=-0.082\text{ rad}$ e Reference Governor su Piano 7), interfaccia comune (`pietro_controller_step.m`) e suite completa (`test_level1_full_descent.m`). Risultati su `shared/monza_env_step.m` (FCL+Quasi-SMC vs FCL puro `K_rob=0`): **4/4 GOAL** nominali su Diff. 1–4 (`5.84 / 6.86 / 10.23 / 12.11 s`, `max|u| <= 0.314 rad = 18.0°`, `RMS ~ 8.6°`), **40/40 (100.0%)** su `Noise 2 mm` (10 seed/diff, vs `29/40 = 72.5%` FCL puro), **4/4 (100%)** su `Delay 33 ms`, **4/4** su `V_0 ±20%`, **4/4** su `c_v +30%`, `2/4` su `physics_exact` ($\alpha=1.0$ e $\alpha=1.5$), totale matrice OOD **25/32 (78.1%)** vs `18/32 (56.3%)` FCL puro. |
| 2026-12-14 | Pietro | `pietro/fcl` | Fase 3–4 / Simulink & Analisi NL | Creati `build_monza_fcl_simulink.m` $\to$ `Monza_fcl_simulink.slx` (ModelReference su `official_sim/TFM_SIMULACI_N1.slx` READ-ONLY + `Unit Delay` causale `0.033 s` in retroazione allineato a `lorenzo_rl`), `test_simulink_closed_loop.m` e `run_nonlinear_analysis.m` (Hartman-Grobman sulla sella $\lambda_{1,2} = +2.03, -5.22\text{ rad/s}$, Bendixson-Dulac $\nabla\cdot f = -3.1857 < 0$, Funzione Descrittiva ZOH con margine $8.32\times$ per $\Phi=0.25$). Sim-to-Sim Transfer Gap `0.00e+00 .. 1.62e-11 m` su D1–D4; in anello chiuso su Simulink ufficiale **4/4 Piano 7 raggiunto** (`D1: 5.68s`, `D2: 6.63s`, `D3: 8.61s`, `D4: 9.74s` con `y_end = -0.160..-0.167 m`, `max|u| = 14.3°..22.1°`, `RMS = 9.1°..10.0°`, arresto al 1° campione Piano 7 per bug `case 7`). |
| 2026-12-16 | Lorenzo & Pietro | `shared/sim-fixed` -> `main` | `shared/sim_fixed/` | Ottenuta conferma via email del Prof. Sergio Domínguez (*libertà di introdurre modifiche purché motivate e confrontate prima/dopo in memoria*). Creata da Lorenzo copia Simulink compatibile R2025b in `shared/sim_fixed/` (`solver_fixed.m`, `TFM_SIMULACI_N1_fixed.slx`, `build_and_verify_sim_fixed.m`) lasciando `official_sim/` intatta; cross-check completato da Pietro su MATLAB R2025b (`235/235` campioni fino a `goal` su Diff. 1, `max|e_x| <= 5.55e-17 m` su Diff. 1–4) e eseguito merge in `main`. |

---

## Stato Avanzamento Fasi d'Esame

- [ ] **Fase 1 (Carta e penna + codice):** Derivazione equazioni Eulero-Lagrange (moto su binario, caduta libera, impatto) e documentazione anomalie `solver.m` / equazione $\ddot{x}$.
- [x] **Fase 2 (Identificazione su Simulink):** 4 esperimenti open-loop su `official_sim/TFM_SIMULACI_N1.slx` (`Ts = 0.033`) per identificare $c_v/M$, $V_0$, ZOH e soglie Coulomb (`shared/run_phase2_identification.m`).
- [x] **Infrastruttura condivisa (`shared/`):**
  - [x] `monza_env_step.m` (`simulink_match` + `physics_exact`, 10 sottostep interni) + `monza_default_params.m` + `monza_reset.m`
  - [x] `validate_sim.m` (confronto 1:1 con `TFM_SIMULACI_N1.slx`, errore `3.47e-18 m`)
  - [x] `monza_state_estimator.m` (stima `piso`, `in_caduta`, `dist_exit` solo da uscite ufficiali)
- [x] **Fase 3 & 4 — Pietro (`controllers/pietro_fcl/`):** Analisi non lineare (piano di fase, Hartman-Grobman, Dulac, Funzione Descrittiva) + FSM + FCL/Artstein + Quasi-SMC (`K_rob = 0` vs `K_rob > 0`) + `Monza_fcl_simulink.slx` (`4/4` Piano 7 in anello chiuso).
- [ ] **Fase 3 & 4 — Lorenzo (`controllers/lorenzo_rl/`):** Environment MATLAB RL Toolbox + Policy SAC/TD3 + Curriculum Learning (`Diff 1 -> 4`) + Domain Randomization + blocco in `Monza_simulacion.slx`.
- [ ] **Benchmark & Conclusioni:** Esecuzione protocollo 6 metriche + test OOD + risposta checklist `Model Agnostic` + Memoria e Presentazione.

---

## Riferimenti Teorici, Equazioni e Anomalie Verificate (per Memoria Finale)

Questa sezione raccoglie le fonti esatte delle scelte implementate in `shared/` in modo che entrambi i membri possano fare cross-check e generare la memoria finale senza ambiguità:

1. **Geometria e Dinamica Semplificata (`simulink_match`):**
   * *Fonti:* `docs/TrabajoAsignatura.pdf` (slide 11–13) e XML/Stateflow interno di `official_sim/TFM_SIMULACI_N1.slx` (`MAIN`, `Subsystem1/MATLAB Function4`, `Subsystem2/MATLAB Function`, `solver.m`).
   * *Equazione sul binario del prof:* $\ddot{x} = \frac{M g (-\sin(\arctan(-1.08x)+u)) - c_v\dot{x}}{M}$, integrata in Forward Euler puro (`Ts = 0.033 s`), con `U` campionato da `Zero-Order Hold1` a `Ts*10 = 0.33 s`.
2. **Modello Fisico Completo (`physics_exact`, Fase 1):**
   * *Fonti:* Meccanica Analitica (Eulero-Lagrange $\frac{d}{dt}\frac{\partial \mathcal{L}}{\partial \dot{x}} - \frac{\partial \mathcal{L}}{\partial x} = Q_x$ su vincolo olonomo $y(x)=-0.54x^2+h_i$ ruotato di $u$; es. Goldstein *Classical Mechanics* / Spong et al. *Robot Modeling and Control*), cinematica dei corpi rigidi ($I=\frac{1}{2}MR^2$ per disco pieno rotolante $\Rightarrow \alpha = 1.5$; $\alpha = 1.0$ per punto scorrevole), urto puramente anelastico normale al binario (proiezione tangenziale sul versore ruotato $\hat{\mathbf{t}}_{\text{iner}}$).
   * *Equazione sul binario:* $\ddot{x} = \frac{-g\sin(\phi(x)+u)}{\alpha\sqrt{1+y'^2}} - \frac{y'y''}{1+y'^2}\dot{x}^2 - \frac{c_v}{\alpha M}\dot{x}$ (integrata con RK4; ipotesi quasi-statica $\dot{u}=\ddot{u}=0$ tra i campioni ZOH a `0.33 s`).
   * *Scarto quantificato (`shared/validate_sim.m`, Test 2):* fino a `0.0727 m` ($\alpha=1.0$) e `0.0358 m` ($\alpha=1.5$) rispetto a `simulink_match` su Piano 1 $\rightarrow$ 2.
3. **3 Bug Oggettivi Documentati in `official_sim/` (corretti in `shared/monza_env_step.m` con `fix_piso67_bugs = true`):**
   * `official_sim/solver.m` (`case 6`): usa `+0.16` invece di `-0.16` (quota del binario 7).
   * `official_sim/TFM_SIMULACI_N1.slx` (`MAIN`, `case 7`): condizione di arresto `xo >= x7i || xo < x7d` sempre vera a $u \approx 0$ (sostituita con finestra valida `[x7i, x7d]`).
   * `official_sim/solver.m` su MATLAB R2025b: `pto_choque(3,1)` / `(2,1)` assumeva ordinamento crescente delle radici, mentre `solve()` in R2025b ordina per valore assoluto crescente restituendo una radice negativa alle spalle della moneta (`-0.2145` invece di `+0.0867`).
4. **Identificazione Sperimentale Fase 2 (`shared/run_phase2_identification.m`):**
   * Regressione OLS $a_g - \ddot{x} = (c_v/M)\dot{x}$ $\Rightarrow$ $c_v/M = 3.185714\text{ s}^{-1}$ (RMSE $8.16\times 10^{-16}\text{ m/s}^2$), $V_0 = 0.05000\text{ m/s}$, ZOH confermato a `0.660 s` su switch a `0.430 s`, stiction Coulomb `[0.0095, 0.0225] rad`.
5. **Stimatore Anti-Cheating (`shared/monza_state_estimator.m`):**
   * Usa solo `[x, y, dxt, dyt]` e `dificultad`. Separazione inter-binario $\Delta h = 0.0457\text{ m}$ $\Rightarrow$ soglie di isteresi `eps_enter = 0.012 m`, `eps_exit = 0.008 m`, debounce `2` campioni e controllo cinematico $|\dot{y} - (-1.08 x \dot{x})|$. Validato con `96.6%` accuratezza su `piso` (anche con rumore OOD $\sigma = 2\text{ mm}$).
