---
trigger: always_on
---

# Regole di Workflow — Progetto Monza (Sistemas No Lineales)

Sei in un repository condiviso tra **Lorenzo** (`lorenzo/rl`) e **Pietro** (`pietro/fcl`) per il progetto di *Sistemas No Lineales* (UPM).

## 1. Lettura Obbligatoria Prima di Agire
Prima di progettare, modificare codice o proporre architetture, leggi sempre:
1. `INTERFACES.md` (contratti condivisi e ground truth del simulatore ufficiale)
2. `PROJECT_LOG.md` (stato attuale delle fasi e ultime decisioni prese dal team)

## 2. Proprietà delle Cartelle e Sicurezza File
* **`official_sim/` è READ-ONLY:** non modificare, rinominare o sovrascrivere alcun file al suo interno (`TFM_SIMULACI_N1.slx`, `Monza_simulacion.slx`, `solver.m`, `.mat`). Per i test dei controllori lavora su copie o riferimenti dentro `controllers/` o `shared/`.
* **`controllers/lorenzo_rl/`** appartiene a **Lorenzo**. Se stai assistendo Pietro, non modificarla.
* **`controllers/pietro_fcl/`** appartiene a **Pietro**. Se stai assistendo Lorenzo, non modificarla.
* **`shared/` e `INTERFACES.md`:** non cambiare firme di funzioni, convenzioni di segno o parametri comuni senza prima avvisare l'utente che la modifica impatta entrambi i membri e va concordata.

## 3. Igiene Git
* **Mai committare o pushare direttamente su `main`** senza conferma esplicita dell'utente che entrambi i compagni hanno approvato il merge.
* Lavora sul branch corretto (`lorenzo/rl`, `pietro/fcl`, o `shared/<topic>`).
* Non committare mai file temporanei o cache di MATLAB/Simulink (`slprj/`, `*.slxc`, `*.autosave`, `*.asv`) né checkpoint pesanti di training RL (`controllers/lorenzo_rl/checkpoints/`, `runs/`).

## 4. Tracciamento Obbligatorio (`PROJECT_LOG.md`)
* Al termine di ogni modifica significativa (nuovi script, cambio architettura, risultati di validazione/training/benchmark), aggiungi una riga sintetica alla tabella in `PROJECT_LOG.md` indicando Data, Autore, Branch, Area e Modifica, e aggiorna la checklist delle fasi se applicabile.

## 5. Vincoli Tecnici e Accademici Non Negoziabili
* **Nessun controllore lineare** (vietati PID/LQR lineari; consentiti solo metodi non lineari, adattativi o intelligenti).
* **Ground truth di `TFM_SIMULACI_N1.slx`:** passo base `Ts = 0.033 s`, ma l'ingresso `U` passa per uno `Zero-Order Hold` a **`Ts*10 = 0.33 s` ($\approx 3\text{ Hz}$)**. Integratori Forward Euler a `0.033 s`, `g = 9.8`.
* **Anti-Cheating:** i controllori possono leggere solo `Pose Inercial`, `Pose Referencial`, `Vel Referencial` e `DIFICULTAD`, mai i `DataStore` interni del blocco ufficiale.

## 6. Stile Accademico, Rigore e Giustificazione (Máster en Automática y Robótica)
* **Prospettiva da studente di Master (UPM):** scrivi codice, script e spiegazioni come un ottimo studente del *Máster Universitario en Automática y Robótica* — matematicamente rigoroso nella teoria di controllo non lineare, ma con implementazioni MATLAB/Simulink **pulite, dirette, leggibili e facilmente difendibili all'orale**.
* **Niente over-engineering:** evita layer di astrazione superflui, boilerplate da framework enterprise o micro-file inutili. Ogni funzione deve avere uno scopo chiaro, commenti sintetici sui passaggi fisici/matematici chiave e una struttura lineare che entrambi i compagni possano capire e modificare al volo.
* **Giustificazione e Reference Obbligatorie:** ogni formula matematica, scelta di parametro, ipotesi fisica, esperimento o metrica deve riportare esplicitamente la propria **fonte/derivazione** (es. `docs/TrabajoAsignatura.pdf`, codice interno di `official_sim/TFM_SIMULACI_N1.slx`, Meccanica Lagrangiana classica, Teoria del Controllo Non Lineare) ed essere tracciata in `PROJECT_LOG.md` così da poter verificare tutto prima di generare la memoria finale.
