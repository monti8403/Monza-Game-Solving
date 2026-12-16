# Project Log — Monza (Sistemas No Lineales)

Registro cronologico delle modifiche significative, decisioni architetturali e stato di avanzamento delle fasi d'esame.

---

## Storico Modifiche e Decisioni

| Data | Autore | Branch | Area | Modifiche / Decisioni |
| :--- | :--- | :--- | :--- | :--- |
| 2026-12-01 | Lorenzo | `main` | Repo / Setup | Bootstrap repository condivisa (`official_sim/`, `shared/`, `controllers/lorenzo_rl/`, `controllers/pietro_fcl/`, `docs/`, `.agents/rules/`). Verificata ground truth di `TFM_SIMULACI_N1.slx`: ZOH ingresso `U` a `0.33 s` (`Ts*10`), integratori Forward Euler a `Ts = 0.033 s`, `g = 9.8`, equazione diretta in $\ddot{x}$, assenza di termini $\dot{u}/\ddot{u}$, bug di `solver.m`. Congelati contratti in `INTERFACES.md` e workflow a branch separati (`lorenzo/rl`, `pietro/fcl`). |
| 2026-12-02 | Lorenzo | `shared/fast-sim` | Fase 2 / `shared/` | Aggiunta regola stile accademico Master UPM in `.agents/rules/00-project-workflow.md`. Implementati ed eseguiti su MATLAB: (1) Fase 2 (`shared/sim_official_monza.m`, `shared/run_phase2_identification.m`) con 4 esperimenti open-loop su `TFM_SIMULACI_N1.slx` ($c_v/M = 3.1857\text{ s}^{-1}$ RMSE $8.16\times 10^{-16}$, $V_0 = 0.0500\text{ m/s}$, ZOH `0.33 s` verificato, stiction Coulomb `[0.0095, 0.0225] rad`); (2) simulatore veloce (`shared/monza_default_params.m`, `shared/monza_reset.m`, `shared/monza_env_step.m`, `u_max = pi/4`) con `simulink_match` + `physics_exact` (Eulero-Lagrange completo + RK4 + `roll_inertia_factor`), correggendo di default i 3 bug oggettivi scoperti (`solver.m` `+0.16`, `solver.m` indice fisso `pto_choque(3,1)` rotto in R2025b, `MAIN` `case 7` `xo >= x7i \|\| xo < x7d`); (3) validazione `shared/validate_sim.m` (match forense 1:1 `3.47e-18 m`, `>11k ctrl-steps/s`, discesa completa `1->7` `goal` in `7.76 s`); (4) stimatore anti-cheating `shared/monza_state_estimator.m` (`96.6%` acc. `piso` anche con rumore OOD `2 mm`). |
| 2026-12-04 | Lorenzo & Pietro | `shared/fast-sim` -> `main` | Contratti / Merge | Cross-check completato da Pietro su MATLAB (confermati Fase 2, `validate_sim.m`, `physics_exact` e `monza_state_estimator.m`). Approvato e congelato `u_max = pi/4` in `INTERFACES.md` (con note su `cand_piso`/`cand_count`, `fix_piso67_bugs` e valutazione Piano 7 su `Monza_simulacion.slx`). Eseguito merge `shared/fast-sim` $\to$ `main`. |
| 2026-12-16 | Lorenzo | `shared/sim-fixed` | `shared/sim_fixed/` | Ottenuta conferma via email del Prof. Sergio Domínguez (*libertà di introdurre modifiche purché motivate e confrontate prima/dopo in memoria*). Creata copia Simulink compatibile R2025b in `shared/sim_fixed/` (`solver_fixed.m`, `TFM_SIMULACI_N1_fixed.slx`, `build_and_verify_sim_fixed.m`) lasciando `official_sim/` intatta: corretti i soli 3 bug oggettivi (`roots()` per selezione radici R2025b, `-0.16` su `case 6`, finestra valida `[x7i, x7d]` + stabilizzazione goal in `MAIN case 7`) più guardia anti-caduta fuori disco (`yo < -0.26 \|\| \|xo\| > 0.26`). Verificato match 1:1 campione-campione con `monza_env_step.m` (`fix_piso67_bugs = true`) su Diff. `1..4` (`235/235` campioni su Diff. 1 fino a `goal`, `max\|e_x\| = 0.00 .. 5.55e-17 m`, `max\|e_y\| = 0.00 .. 2.78e-17 m`). |

---

## Stato Avanzamento Fasi d'Esame

- [ ] **Fase 1 (Carta e penna + codice):** Derivazione equazioni Eulero-Lagrange (moto su binario, caduta libera, impatto) e documentazione anomalie `solver.m` / equazione $\ddot{x}$.
- [x] **Fase 2 (Identificazione su Simulink):** 4 esperimenti open-loop su `official_sim/TFM_SIMULACI_N1.slx` (`Ts = 0.033`) per identificare $c_v/M$, $V_0$, ZOH e soglie Coulomb (`shared/run_phase2_identification.m`).
- [x] **Infrastruttura condivisa (`shared/`):**
  - [x] `monza_env_step.m` (`simulink_match` + `physics_exact`, 10 sottostep interni) + `monza_default_params.m` + `monza_reset.m`
  - [x] `validate_sim.m` (confronto 1:1 con `TFM_SIMULACI_N1.slx`, errore `3.47e-18 m`)
  - [x] `monza_state_estimator.m` (stima `piso`, `in_caduta`, `dist_exit` solo da uscite ufficiali)
- [ ] **Fase 3 & 4 — Pietro (`controllers/pietro_fcl/`):** Analisi non lineare (piano di fase, Hartman-Grobman, Dulac, Funzione Descrittiva) + FSM + FCL/Artstein + Quasi-SMC (`K_rob = 0` vs `K_rob > 0`).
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
