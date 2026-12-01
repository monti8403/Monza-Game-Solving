# Monza Game Solving — Sistemas No Lineales (UPM)

Repository di lavoro condiviso tra **Lorenzo Montineri** e **Pietro** per il progetto dell'esame di *Sistemas No Lineales* (Máster Universitario en Automática y Robótica, UPM) sulla piattaforma non lineare **Monza**.

> **Nota sulla consegna:** questa repo è uno strumento interno di sviluppo e confronto. Al professore verrà consegnato esclusivamente il pacchetto pulito su `main` (modelli, script di test, grafici e memoria).

---

## Obiettivo e Confronto Architetturale

Confrontiamo due approcci opposti della tassonomia del corso sullo stesso impianto ibrido non lineare (livelli di difficoltà `1 -> 4`, comando discreto a `3 Hz` tramite ZOH `0.33 s`):

* **Pietro (`controllers/pietro_fcl/`) — Model-Based:** Controllo Non Lineare basato su Funzione di Controllo Lyapunov (FCL / Teorema di Artstein) con inversione esatta dell'ingresso parabolico e termine robusto continuo (Quasi-SMC con boundary layer), guidato da supervisore FSM a 2 livelli.
* **Lorenzo (`controllers/lorenzo_rl/`) — Intelligent Control:** Policy neurale continua *Reinforcement Learning* (SAC / TD3) addestrata in MATLAB RL Toolbox con *Curriculum Learning* (`Diff. 1 -> 4`), *Domain Randomization* e validazione Sim-to-Sim su `Monza_simulacion.slx`.

---

## Struttura della Repository

```text
Trabajo/
├── official_sim/               # [READ-ONLY] Simulatore ufficiale del prof (ex MONZA_SIMULACIÓN)
│   ├── Monza_simulacion.slx    # Banco di prova principale Simulink
│   ├── TFM_SIMULACI_N1.slx     # Pianta ufficiale (NON modificare)
│   ├── solver.m                # Risolutore simbolico impatto caduta
│   ├── simulacion_monza_tfm.m  # Animazione grafica post-simulazione
│   └── dificultad1..4.mat      # Geometrie e parametri dei 4 livelli
├── shared/                     # Moduli comuni (Fase 1-2, sim veloce, stimatore stato, benchmark)
├── controllers/
│   ├── lorenzo_rl/             # Cartella autonoma di Lorenzo (struttura interna libera)
│   └── pietro_fcl/             # Cartella autonoma di Pietro (struttura interna libera)
├── docs/
│   └── TrabajoAsignatura.pdf   # Consegna ufficiale e criteri di valutazione
├── .agents/rules/              # Regole condivise per gli agenti AI (Antigravity)
├── INTERFACES.md               # Contratti I/O congelati & ground truth verificata del simulatore
├── PROJECT_LOG.md              # Registro cronologico modifiche, decisioni e stato fasi
└── README.md                   # Questa guida
```

### Regole di Proprietà
* **`official_sim/` è READ-ONLY:** non modificare o salvare sovrascrivendo i file originali del professore.
* **`controllers/lorenzo_rl/` e `controllers/pietro_fcl/`:** ciascuno organizza liberamente la struttura interna della propria cartella (sottocartelle, script helper, file `.slx` locali), purché rispetti i contratti di I/O e sicurezza definiti in `INTERFACES.md`.
* **`shared/` e `INTERFACES.md`:** ogni modifica alle firme o al comportamento dei moduli condivisi va concordata prima tra entrambi.

---

## Workflow Git e Regole d'Oro

1. **`main` resta sempre pulito e pronto per la consegna:** nessun commit diretto su `main`. Il merge su `main` si fa **solo dopo accordo esplicito di entrambi**.
2. **Branch separati:**
   * `lorenzo/rl` — sviluppo del controllore RL di Lorenzo
   * `pietro/fcl` — sviluppo del controllore FCL + Quasi-SMC di Pietro
   * `shared/<argomento>` — modifiche concordate ai file comuni (`shared/`, `INTERFACES.md`)
3. **File binari Simulink (`.slx`, `.mat`):** Git non può fare il merge automatico di file `.slx`. Non modificare mai lo stesso `.slx` in parallelo su due branch diversi.
4. **Tracciabilità obbligatoria:** ogni modifica significativa va registrata in `PROJECT_LOG.md` (Data, Autore, Branch, Area, Descrizione).

### Comandi Git rapidi (uso quotidiano)
```bash
# 1. Spostati sul tuo branch e aggiorna da remoto
git checkout lorenzo/rl   # oppure pietro/fcl
git pull --rebase origin lorenzo/rl

# 2. Se main è stato aggiornato con file condivisi approvati, integrali nel tuo branch
git fetch origin
git merge origin/main

# 3. Salva e pubblica il tuo lavoro
git add -A
git commit -m "feat(rl): descrizione chiara"
git push origin lorenzo/rl

# 4. Merge su main (SOLO quando entrambi siete d'accordo!)
git checkout main
git pull origin main
git merge --no-ff lorenzo/rl
git push origin main
```

---

## Setup Rapido MATLAB / Simulink

```matlab
% Dalla root del repository:
addpath('official_sim', 'shared');
Ts = 0.033; % Obbligatorio nel workspace prima di compilare Monza_simulacion.slx
```
