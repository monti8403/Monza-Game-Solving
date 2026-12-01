# Project Log — Monza (Sistemas No Lineales)

Registro cronologico delle modifiche significative, decisioni architetturali e stato di avanzamento delle fasi d'esame.

---

## Storico Modifiche e Decisioni

| Data | Autore | Branch | Area | Modifiche / Decisioni |
| :--- | :--- | :--- | :--- | :--- |
| 2026-12-01 | Lorenzo | `main` | Repo / Setup | Bootstrap repository condivisa (`official_sim/`, `shared/`, `controllers/lorenzo_rl/`, `controllers/pietro_fcl/`, `docs/`, `.agents/rules/`). Verificata ground truth di `TFM_SIMULACI_N1.slx`: ZOH ingresso `U` a `0.33 s` (`Ts*10`), integratori Forward Euler a `Ts = 0.033 s`, `g = 9.8`, equazione diretta in $\ddot{x}$, assenza di termini $\dot{u}/\ddot{u}$, bug di `solver.m`. Congelati contratti in `INTERFACES.md` e workflow a branch separati (`lorenzo/rl`, `pietro/fcl`). |

---

## Stato Avanzamento Fasi d'Esame

- [ ] **Fase 1 (Carta e penna + codice):** Derivazione equazioni Eulero-Lagrange (moto su binario, caduta libera, impatto) e documentazione anomalie `solver.m` / equazione $\ddot{x}$.
- [ ] **Fase 2 (Identificazione su Simulink):** 4 esperimenti open-loop su `official_sim/Monza_simulacion.slx` (`Ts = 0.033`) per identificare $c_v/M$, $V_0$, ZOH e soglie Coulomb.
- [ ] **Infrastruttura condivisa (`shared/`):**
  - [ ] `monza_env_step.m` (`simulink_match` + `physics_exact`, 10 sottostep interni)
  - [ ] `validate_sim.m` (confronto 1:1 con `TFM_SIMULACI_N1.slx`)
  - [ ] `monza_state_estimator.m` (stima `piso`, `in_caduta`, `dist_exit` solo da uscite ufficiali)
- [ ] **Fase 3 & 4 — Pietro (`controllers/pietro_fcl/`):** Analisi non lineare (piano di fase, Hartman-Grobman, Dulac, Funzione Descrittiva) + FSM + FCL/Artstein + Quasi-SMC (`K_rob = 0` vs `K_rob > 0`).
- [ ] **Fase 3 & 4 — Lorenzo (`controllers/lorenzo_rl/`):** Environment MATLAB RL Toolbox + Policy SAC/TD3 + Curriculum Learning (`Diff 1 -> 4`) + Domain Randomization + blocco in `Monza_simulacion.slx`.
- [ ] **Benchmark & Conclusioni:** Esecuzione protocollo 6 metriche + test OOD + risposta checklist `Model Agnostic` + Memoria e Presentazione.
