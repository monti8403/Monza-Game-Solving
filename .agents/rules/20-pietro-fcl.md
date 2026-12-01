---
trigger: model_decision
description: Regole e linee guida specifiche per lavorare sul controllore Model-Based (FCL + Quasi-SMC + FSM) di Pietro (controllers/pietro_fcl/)
---

# Linee Guida — Controllore Non Lineare Model-Based (Pietro)

Quando operi in `controllers/pietro_fcl/` o sull'analisi teorica del controllore di Pietro:

1. **Inquadramento Teorico Allineato al Corso:**
   * Imposta la sintesi come **Controllo Non Lineare basato su Funzione di Controllo Lyapunov (FCL / Teorema di Artstein)** con **inversione esatta dell'ingresso** ($w = \sin(\phi(x)+u)$, $u = \arcsin(\text{sat}(w)) - \phi(x)$ dove $\phi(x) = \arctan(-1.08\,x)$) e **termine robusto continuo (Quasi-SMC)** su superficie $s = \dot{e} + \lambda e$ con strato limite $\text{sat}(s/\Phi)$ o $\tanh(s/\Phi)$.
   * Giustifica lo strato limite $\Phi$ rispetto a $\text{sign}(s)$ tramite la **Funzione Descrittiva** ($N(A) = \frac{4M}{\pi A} \to \infty$ per $A \to 0$) e il campionamento ZOH a `0.33 s`.
2. **Architettura a 2 Livelli (solo uscite ufficiali):**
   * **Livello Alto (FSM + Pianificatore):** legge `shared/monza_state_estimator.m` (mai i DataStore interni di `TFM_SIMULACI_N1.slx`), genera $(x_{\text{ref}}, \dot{x}_{\text{ref}})$ con velocità di uscita controllata $v_{\text{exit}}$ per non saltare il binario inferiore ai livelli 3–4, e imposta $u_{\text{catch}}$ in caduta/ricezione.
   * **Livello Basso (FCL + Quasi-SMC):** progettato tenendo conto che `U` è tenuto costante per `0.33 s` (`Ts*10`).
3. **Ablation Flag Obbligatorio:**
   * Mantieni un parametro/flag esplicito `K_rob` (`K_rob = 0` $\Rightarrow$ FCL/FBL puro; `K_rob > 0` $\Rightarrow$ FCL + Quasi-SMC) per dimostrare in Fase 4 il guadagno di robustezza nei test perturbati/OOD.
4. **Analisi Non Lineare (ponte Fase 2 -> Fase 3):**
   * Documenta classificazione delle non linearità, piano di fase + Hartman-Grobman sull'equilibrio a sella, assenza di cicli limite in anello aperto (Lyapunov/Dulac) e analisi qualitativa via Funzione Descrittiva.
