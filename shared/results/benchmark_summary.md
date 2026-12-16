# Benchmark Congiunto Fase 4 — FCL puro vs FCL+Quasi-SMC vs RL SAC

## 1. Prestazioni Nominali `0 ms` (`shared/monza_env_step.m`, `fix_piso67_bugs = true`)

| Diff. | Controllore | Esito | Max Piano | $T_{\text{tot}}$ [s] | $\max\|u\|$ [deg] | $\text{RMS}(u)$ [deg] | Jitter [rad/s] | $\text{TV}_{\text{rate}}$ [rad/s] |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| D1 | FCL puro (K=0) | CRASH@P7 | 7 | 6.34 | 11.0 | 7.3 | 55.67 | 0.29 |
| D1 | FCL + Quasi-SMC | GOAL | 7 | 5.84 | 14.3 | 8.8 | 76.47 | 0.43 |
| D1 | RL SAC (128x128) | GOAL | 7 | 3.89 | 33.6 | 14.3 | 104.03 | 0.88 |
| D2 | FCL puro (K=0) | GOAL | 7 | 9.83 | 12.7 | 7.9 | 71.23 | 0.24 |
| D2 | FCL + Quasi-SMC | GOAL | 7 | 6.86 | 16.0 | 8.6 | 82.05 | 0.39 |
| D2 | RL SAC (128x128) | GOAL | 7 | 4.46 | 28.7 | 16.8 | 146.86 | 1.09 |
| D3 | FCL puro (K=0) | GOAL | 7 | 11.12 | 19.3 | 8.7 | 92.71 | 0.28 |
| D3 | FCL + Quasi-SMC | GOAL | 7 | 10.23 | 18.0 | 8.4 | 101.93 | 0.33 |
| D3 | RL SAC (128x128) | GOAL | 7 | 6.07 | 41.3 | 17.8 | 158.49 | 0.86 |
| D4 | FCL puro (K=0) | GOAL | 7 | 12.41 | 19.4 | 9.1 | 104.54 | 0.28 |
| D4 | FCL + Quasi-SMC | GOAL | 7 | 12.11 | 16.6 | 8.4 | 97.89 | 0.27 |
| D4 | RL SAC (128x128) | GOAL | 7 | 9.08 | 31.8 | 14.6 | 165.32 | 0.60 |

## 2. Simulink Anello Chiuso (`shared/sim_fixed/TFM_SIMULACI_N1_fixed.slx`, `Unit Delay 0.033 s`)

| Diff. | Controllore | Esito | $T_{\text{tot}}$ [s] | $x_{\text{end}}$ [m] | $\max\|u\|$ [deg] | $\text{RMS}(u)$ [deg] | Jitter [rad/s] | $\text{TV}_{\text{rate}}$ [rad/s] |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| D1 | FCL puro (K=0) | GOAL | 7.29 | -0.1252 | 11.8 | 8.3 | 70.11 | 0.32 |
| D1 | FCL + Quasi-SMC | GOAL | 6.47 | -0.1210 | 14.3 | 9.9 | 84.09 | 0.43 |
| D1 | RL SAC (128x128) | GOAL | 4.19 | -0.1188 | 32.2 | 13.8 | 103.17 | 0.81 |
| D2 | FCL puro (K=0) | GOAL | 9.47 | -0.1060 | 13.6 | 9.1 | 78.68 | 0.27 |
| D2 | FCL + Quasi-SMC | GOAL | 6.73 | -0.0264 | 18.2 | 9.5 | 94.64 | 0.46 |
| D2 | RL SAC (128x128) | GOAL | 5.81 | -0.0450 | 27.2 | 16.1 | 152.47 | 0.87 |
| D3 | FCL puro (K=0) | GOAL | 11.68 | -0.0966 | 19.4 | 9.1 | 90.12 | 0.25 |
| D3 | FCL + Quasi-SMC | GOAL | 9.74 | -0.0671 | 21.9 | 8.7 | 93.02 | 0.32 |
| D3 | RL SAC (128x128) | GOAL | 6.11 | -0.0619 | 40.6 | 18.6 | 156.91 | 0.85 |
| D4 | FCL puro (K=0) | CRASH@P6 | 9.60 | +0.1661 | 19.9 | 10.6 | 97.93 | 0.34 |
| D4 | FCL + Quasi-SMC | GOAL | 11.05 | -0.0723 | 22.2 | 9.5 | 111.54 | 0.33 |
| D4 | RL SAC (128x128) | GOAL | 6.96 | -0.0508 | 32.9 | 16.2 | 162.88 | 0.77 |

## 3. Matrice OOD & `physics_exact` (zero ritaratura / zero retraining)

| Scenario | FCL puro (K=0) | FCL + Quasi-SMC | RL SAC (128x128) |
| :--- | :---: | :---: | :---: |
| c_v -30% | 1/4 | 1/4 | 3/4 |
| c_v +30% | 3/4 | 4/4 | 2/4 |
| V_0 -20% | 3/4 | 4/4 | 4/4 |
| V_0 +20% | 3/4 | 4/4 | 4/4 |
| Noise 2 mm (10 seed) | 70.0% (28/40) | 97.5% (39/40) | 97.5% (39/40) |
| Delay 33 ms (att.) | 3/4 | 4/4 | 4/4 |
| Delay 66 ms (att.) | 0/4 | 1/4 | 1/4 |
| EL RK4 (alpha=1.0) | 1/4 | 2/4 | 1/4 |
| EL RK4 (alpha=1.5) | 1/4 | 2/4 | 1/4 |
| **Totale celle 100% (su 36)** | **15/36 (49.4%)** | **25/36 (71.9%)** | **23/36 (66.4%)** |
