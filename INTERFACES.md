# INTERFACES & Ground Truth del Simulatore

Questo documento è l'**unica fonte di verità** per:
1. I parametri e le equazioni reali verificate dentro `official_sim/TFM_SIMULACI_N1.slx` e `official_sim/solver.m`.
2. I contratti di I/O dei moduli condivisi in `shared/` e dei due controllori (`lorenzo_rl` e `pietro_fcl`).
3. Il protocollo comune di benchmark per Fase 4 e Conclusioni.

> Qualsiasi modifica alle firme o alle convenzioni in questo file richiede **accordo esplicito** tra Lorenzo e Pietro e va annotata in `PROJECT_LOG.md`.

---

## 1. Ground Truth Verificata (`official_sim/TFM_SIMULACI_N1.slx`)

Dall'analisi diretta dell'XML interno di `TFM_SIMULACI_N1.slx` e `solver.m`:

* **Tempo di campionamento base:** `Ts = 0.033 s` ($30.303\text{ Hz}$).
* **ZOH in ingresso (`Zero-Order Hold1`):** il segnale di controllo `U` (`giro`, in radianti) viene campionato ogni **`Ts * 10 = 0.33 s` ($\approx 3.03\text{ Hz}$)**. Le uscite vengono invece aggiornate a `Ts = 0.033 s`.
  * Convenzione segno: `U < 0` $\Rightarrow$ rotazione **oraria**; `U > 0` $\Rightarrow$ rotazione **antioraria**.
* **Integratori (`Discrete-Time Integrator`):** **Forward Euler** puro (`gainval = 1.0`, `SampleTime = Ts = 0.033 s`), `ExternalReset = falling`, `InitialConditionSource = external`.
* **Equazione sul binario (`Switch Case Action Subsystem1 / MATLAB Function4`):**
  * Scritta direttamente in coordinate $x$ (nessuna proiezione $\cos\phi$ lungo l'elemento d'arco):
    $$\ddot{x} = \frac{M g \big(-\sin(\arctan(-1.08\,x) + u)\big) - c_v \dot{x}}{M}, \qquad \dot{y} = -1.08\,x\,\dot{x}$$
  * Parametri interni: `g = 9.8`, `M = 0.007`, `c_v = Gain2 = 0.0223` ($\Rightarrow c_v/M \approx 3.1857\text{ s}^{-1}$, $\tau \approx 0.314\text{ s}$), velocità iniziale `V_0 = Gain = 0.05`.
  * **Nessun termine** in $\dot{u}, \ddot{u}$ (centrifuga/Coriolis/Eulero) e **nessun controllo** di distacco unilaterale $N > 0$.
* **Geometria dei 7 binari attivi** (nel sistema referenziale solidale al disco):
  $$y_i(x) = -0.54\,x^2 + h_i, \qquad h = [+0.1143,\; +0.0686,\; +0.0229,\; -0.0229,\; -0.0686,\; -0.1143,\; -0.1600]\text{ m}$$
  * Stato iniziale: `piso = 1`, $x_{\text{init}} = -0.11\text{ m}$ (`x_0_mov = -0.107` allo stacco iniziale con `ang_moneda < 0.03` e `dxt_0_mov = Vo`).
* **Stato `cont` (macchina a stati interna, NON leggibile direttamente dai controllori):**
  * `100`: attesa iniziale su binario 1.
  * `0`: moto su binario (`piso` $1\dots 7$). Game over (`set_param(gcs, 'SimulationCommand', 'stop')`) al superamento del lato sbagliato del binario (o di entrambi i limiti sul piano 7).
  * `1`: caduta libera balistica. **Nota importante:** durante `cont == 1`, il simulatore scrive `xo, yo` (inerziali) anche nei DataStore `x, y` di `Pose Referencial`.
  * `2`: attrito statico di Coulomb attivo se $|\dot{x}| < 0.02$, $x_{\text{rot}} > x_{1i} + 0.02$ e $|\theta_{\text{moneta}}| < 0.01\text{ rad}$ (riparte quando $|\theta_{\text{moneta}}| > 0.02\text{ rad}$).
* **Anomalia nota di `solver.m` (da documentare in Fase 1):**
  * Manca una coppia di parentesi attorno al termine moltiplicato per `b` nella parabola ruotata (`-b*xc + a*(...) == -0.54*(a*xc + b*(xc-d)*tan(...) + ...)^2 + h_i`) e la radice è estratta con indice fisso (`pto_choque(3,1)` / `(2,1)`).
* **Uscite ufficiali esposte dal blocco `TFM_SIMULACI_N1.slx`:**
  1. `Pose Inercial` = $[x_o, y_o]$
  2. `Pose Referencial` = $[x, y]$
  3. `Vel Referencial` = $[\dot{x}, \dot{y}]$

---

## 2. Regola Anti-Cheating (Equità del Confronto)

Entrambi i controllori (`lorenzo_rl` e `pietro_fcl`) **possono leggere esclusivamente**:
* `Pose Referencial` $[x, y]$
* `Vel Referencial` $[\dot{x}, \dot{y}]$
* `Pose Inercial` $[x_o, y_o]$
* `DIFICULTAD` $\in \{1, 2, 3, 4\}$
* Propri comandi passati ($u_{k-1}, \dots$)

È **vietato** leggere direttamente i `DataStore` interni di `TFM_SIMULACI_N1.slx` (`piso`, `cont`, `x_choque`, ecc.).

---

## 3. Contratti dei Moduli Condivisi (`shared/`)

### A. Simulatore veloce: `shared/monza_env_step.m`
Esegue **1 step decisionale di controllo** da `0.33 s` (`10` sottostep interni Forward Euler a `Ts = 0.033 s`, mantenendo costante `u_k` sullo ZOH), controllando transizioni, urti e game-over a ogni sottostep.

```matlab
[next_state, obs_raw, info] = monza_env_step(state, u_k, params)
```
* **`u_k`**: scalare in radianti (sottoposto a saturazione comune `|u| <= params.u_max`, e rate limiter se abilitato).
* **`params.mode`**:
  * `'simulink_match'` (default per training RL e validazione): replica Forward Euler `Ts = 0.033 s`, `g = 9.8`, equazione diretta in $\ddot{x}$, stessa formula di intersezione di `solver.m` ma risolta numericamente con `roots()`.
  * `'physics_exact'`: fisica esatta (Eulero-Lagrange con elemento d'arco $ds$ + rotazione corretta in `solver`), usata in Fase 1–2 per confronto critico.
* **`params` opzionali per OOD & Domain Randomization**: `dificultad` (`1..4`), `c_v_scale` (default `1.0`), `v0_scale` (default `1.0`), `noise_std` (default `0`), `delay_steps` (default `0`).
* **`obs_raw`**: struct/vettore con `pose_iner = [xo, yo]`, `pose_ref = [x, y]`, `vel_ref = [dxt, dyt]`.
* **`info`**: `terminated` (`bool`), `success` (`bool`, arrivato al target sul piano 7 senza crash), `reason` (`'running' | 'crash' | 'goal' | 'timeout'`), `sim_time`, `substeps_trace`.

### B. Stimatore di stato condiviso: `shared/monza_state_estimator.m`
Deduce piano corrente e stato di caduta **usando solo le uscite ufficiali** `[x, y, dxt, dyt]` (nessun accesso ai DataStore interni).

```matlab
est = monza_state_estimator(pose_ref, vel_ref, dificultad, prev_est)
```
* **Output `est`**:
  * `piso` $\in \{1,\dots,7\}$: piano stimato minimizzando il residuo verticale $|y - (-0.54x^2 + h_i)|$ con filtraggio/isteresi anti-falso positivo su singolo campione di transizione.
  * `in_caduta` (`bool`): `true` se distanza minima dalle parabole supera la soglia $\varepsilon$ (coerente col fatto che in caduta `Pose Referencial == Pose Inercial`).
  * `dist_exit` (`double`): distanza con segno dall'estremo di caduta aperto del piano `piso` per la `dificultad` corrente.
  * `dist_wall` (`double`): distanza dal lato chiuso/crash del piano `piso`.
  * `dir_target` (`+1` per piani dispari $1,3,5$; `-1` per piani pari $2,4,6$; `0` per piano 7).

### C. Interfaccia comune dei controllori (per Benchmark e `Monza_simulacion.slx`)
Ogni controllore deve esporre almeno:
* Una funzione/blocco chiamabile ogni `0.33 s` (o compatibile con la porta `U` di `Monza_simulacion.slx` dove c'è `ZOH = 0.33 s`) con ingresso `(pose_ref, vel_ref, dificultad, est)` e uscita `u` (`rad`) saturata entro `[-u_max, +u_max]` (con `u_max` fissato in comune nei parametri di benchmark, es. $\pi/3$ o valore da definire in Fase 2).

---

## 4. Protocollo di Benchmark Comune (Fase 4 & Conclusioni)

Entrambi i controllori vengono valutati su `official_sim/Monza_simulacion.slx` su tutte le difficoltà `1..4` con queste **6 metriche**:
1. **Success Rate** e livelli completati (`Diff. 1 -> 4`).
2. **Tempo totale di completamento** $T_{\text{tot}}$ (`s`, criterio *Velocidad*).
3. **Sforzo e fattibilità del comando**: $\max|u|$, $\text{RMS}(u)$ e regolarità/jitter $\frac{1}{T_s}\sum_k |u[k]-u[k-1]|$.
4. **Sim-to-Sim Transfer Gap**: scarto tra `monza_env_step.m` (`simulink_match`) e `TFM_SIMULACI_N1.slx`.
5. **Robustezza OOD (senza ritaratura né riaddestramento)**:
   * Su simulatore veloce: variazione $c_v \pm 30\%$ e $V_0 \pm 20\%$.
   * Su Simulink ufficiale: rumore gaussiano su `Pose Referencial` + ritardo di `1` campione (`33 ms`) in retroazione.
6. **Checklist critica del prof (`8. Model Agnostic-2.pdf`, slide 13)**: gestione di perturbazioni, rumore, variazioni parametriche, assenza di cicli limite, garanzie di stabilità e idoneità a sistemi *safety-critical*.
