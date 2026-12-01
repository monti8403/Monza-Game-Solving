---
trigger: model_decision
description: Regole e linee guida specifiche per lavorare sul controllore Reinforcement Learning di Lorenzo (controllers/lorenzo_rl/)
---

# Linee Guida — Controllore Reinforcement Learning (Lorenzo)

Quando operi in `controllers/lorenzo_rl/` o sull'addestramento/validazione dell'agente RL:

1. **Tooling:** tutto lo sviluppo, training ed export va eseguito in **MATLAB / Simulink** usando il *Reinforcement Learning Toolbox* (policy continua **SAC** o **TD3**).
2. **Fedeltà a `3 Hz` (Action Repeat = 10):**
   * Ogni azione `u_k` scelta dall'agente RL resta costante per `0.33 s` (`10` sottostep interni Forward Euler da `Ts = 0.033 s` dentro `shared/monza_env_step.m`).
   * Verifica sempre urti, cambio piano e game-over a **ogni sottostep** interno.
3. **Osservazioni e Confronto Equo:**
   * L'agente esegue controllo end-to-end sull'intera discesa, ma riceve osservazioni ingegnerizzate tramite `shared/monza_state_estimator.m` (posizione `x`, velocità `dxt`, `piso`, distanza dal bordo di uscita, flag `in_caduta`, `u_{k-1}`, difficoltà) in modo che l'informazione geometrica sia trasparente ed equivalente a quella usata dall'FSM di Pietro.
4. **Reward Shaping & Smoothness:**
   * Usa reward denso (progresso verso l'apertura del piano corrente + bonus per ogni cambio piano riuscito + bonus completamento piano 7 + penalità crash) e aggiungi una penalità quadratica su `|u_k - u_{k-1}|` (e/o rate limiter condiviso) per ottenere segnali fisicamente realistici senza jitter eccessivo.
5. **Curriculum Learning & Domain Randomization:**
   * Addestra progressivamente salvando i pesi migliori ad ogni stadio (`Diff. 1 -> Diff. 2 -> Diff. 3 -> Diff. 4` + mix finale su tutte le difficoltà).
   * Applica Domain Randomization leggero su `c_v` e `V_0` in training per migliorare la tenuta ai test OOD.
6. **Validazione Sim-to-Sim:** prima di considerare concluso qualsiasi esperimento, valida la policy dentro `Monza_simulacion.slx` (su tutti i livelli `1..4`) e confronta il transfer gap rispetto al simulatore veloce.
