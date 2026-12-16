function cfg = monza_rl_config()
% MONZA_RL_CONFIG Configurazione centralizzata del controllore RL (SAC) di Lorenzo.
%
% Tutte le costanti fisiche/geometriche sono coerenti con INTERFACES.md e
% shared/monza_default_params.m. I pesi della reward e gli iperparametri SAC
% sono raccolti qui per facilitare tuning mirato e tracciabilita' nella memoria.

    % --- Azione (azione diretta saturata: u_k = a_k * u_max) ---
    cfg.u_max = pi / 4;          % Concordato in INTERFACES.md (45 deg)

    % --- Normalizzazione osservazioni (10 feature fisiche in ~[-1, 1]) ---
    % Giustificazione fisica dei divisori:
    %   x         : raggio utile disco 0.2057 m, estremo binario |x3i|=0.2114 m -> 0.22 m
    %   dxt       : velocita' operativa tipica sul binario -> 0.80 m/s
    %   dyt       : velocita' caduta verticale sqrt(2*g*0.0457) ~ 0.95 m/s -> 1.00 m/s
    %   dist_*    : lunghezza max binario (Piano 3 Diff. 4 = 0.36 m) -> 0.35 m
    cfg.obs.dim        = 10;
    cfg.obs.scale_x    = 0.22;
    cfg.obs.scale_dxt  = 0.80;
    cfg.obs.scale_dyt  = 1.00;
    cfg.obs.scale_dist = 0.35;
    cfg.obs.clip_val   = 2.0;    % Clipping di sicurezza per stati OOD estremi

    % --- Pesi Reward Function (Potential-Based Shaping, iterazione v2) ---
    % Riferimento teorico: Ng, Harada & Russell (1999) per Delta(dist_exit).
    % Calibrazione v2 (post Pilot v1): evita il minimo locale sicuro su cont=100
    % rendendo lo stallo/timeout (-88) strettamente peggiore di lanciarsi (-20 crash).
    cfg.reward.w_prog      = 40.0;   % Progresso su piani 1..6: w_prog * (d_prev - d_curr)
    cfg.reward.prog_clip   = 10.0;   % Limite anti-picco su singolo step
    cfg.reward.w_piso7_pos = 2.0;    % Bonus prossimita' centro finestra Piano 7
    cfg.reward.sigma_piso7 = 0.03;   % Ampiezza gaussiana su Piano 7 [m]
    cfg.reward.w_piso7_vel = 1.0;    % Penalita' velocita' residua su Piano 7
    cfg.reward.r_floor     = 25.0;   % Bonus per ogni piano superato (1->2..6->7)
    cfg.reward.r_goal      = 150.0;  % Premio completamento Piano 7 (success=true)
    cfg.reward.r_crash     = -20.0;  % Penalita' game-over (crash)
    cfg.reward.r_timeout   = -40.0;  % Penalita' timeout
    cfg.reward.r_time      = -0.30;  % Penalita' per step (criterio Velocidad)
    cfg.reward.r_stall     = -0.50;  % Penalita' extra per stallo (|dxt| < 0.01 su piani 1..6)
    cfg.reward.w_u         = 0.05;   % Penalita' sforzo comando (u / u_max)^2
    cfg.reward.w_du        = 0.15;   % Penalita' smoothness ((u_k - u_{k-1}) / u_max)^2

    % --- Architettura Reti & Iperparametri SAC (Haarnoja et al., 2018) ---
    cfg.sac.hidden_units        = [128, 128];
    cfg.sac.discount_factor     = 0.99;   % Orizzonte ~100 step (> durata episodio ~25-40)
    cfg.sac.lr_actor            = 3e-4;
    cfg.sac.lr_critic           = 3e-4;
    cfg.sac.lr_entropy          = 3e-4;
    cfg.sac.lr_finetune         = 5e-5;   % LR morbido per fine-tuning Stadio 4 (stabilita' off-policy)
    cfg.sac.buffer_length       = 100000;
    cfg.sac.mini_batch_size     = 128;
    cfg.sac.target_smooth       = 5e-3;
    cfg.sac.warm_start_steps    = 300;
    cfg.sac.warm_start_finetune = 1500;   % Pre-riempimento buffer (~90 ep bilanciati) al resume Stadio 4
    cfg.sac.learning_frequency  = 1;      % Aggiornamento Critic a ogni step (max qualita')
    cfg.sac.policy_update_freq  = 2;      % Delayed Policy Update (Fujimoto et al., 2018): piu' stabile e ~30% piu' veloce
    cfg.sac.init_entropy_weight = 0.2;    % Temperatura iniziale bilanciata
    cfg.sac.target_entropy      = -1.0;   % -dim(A) standard
    cfg.sac.sample_time         = 0.33;   % ZOH Ts*10 = 0.33 s
    cfg.sac.avg_window          = 50;     % Finestra media mobile per stop serio (evita stop su strisce brevi)

    % --- Orizzonte episodio ---
    % In training 36 step (11.88 s = 36*0.33 s): >2x durata di un goal (4-7 s),
    % taglia gli step inutili sugli stalli e fa scattare r_timeout=-40 prima.
    % In valutazione deterministica / Fase 4 restano 20 s (61 step).
    cfg.env.max_steps           = 36;
    cfg.env.max_time            = cfg.env.max_steps * cfg.sac.sample_time; % 11.88 s esatti -> attiva timeout
    cfg.env.eval_max_steps      = 61;
    cfg.env.eval_max_time       = 20.0;

    % --- Domain Randomization leggero (Stadi 3-4) ---
    % Range strettamente piu' ristretto del test OOD finale (c_v +/-30%, V_0 +/-20%,
    % noise 2 mm, delay 66 ms) cosi' i test di Fase 4 restano genuinamente OOD.
    % In Stadio 4 includiamo anche il ritardo causale 0/33 ms (1 campione Ts) per
    % compensare il Unit Delay obbligatorio sul ModelReference di Simulink.
    cfg.dr.cv_scale_range      = [0.85, 1.15]; % +/- 15%
    cfg.dr.v0_scale_range      = [0.90, 1.10]; % +/- 10%
    cfg.dr.noise_std           = 0.001;        % 1 mm su Pose Referencial
    cfg.dr.simulink_delay_mode = true;         % Stadio 4 Opzione 2: 50% 0 ms, 50% 33 ms sensore Simulink, zero delay_steps=1

    % --- Curriculum Learning a 4 stadi (mix anti-Catastrophic Forgetting) ---
    % stop_avg_reward = 295 su finestra 50 per Stadi 3-4: con goal ~315-340 e
    % crash ~0..50 richiede ~90-95% di successi reali prima di chiudere lo stadio.
    stages(1) = struct('name', 'Stage1_Diff1',   'diffs', [1],         'probs', [1.00],                  'use_dr', false, 'max_episodes', 500, 'stop_avg_reward', 265);
    stages(2) = struct('name', 'Stage2_Diff12',  'diffs', [1, 2],      'probs', [0.30, 0.70],            'use_dr', false, 'max_episodes', 500, 'stop_avg_reward', 265);
    stages(3) = struct('name', 'Stage3_Diff123', 'diffs', [1, 2, 3],   'probs', [0.15, 0.25, 0.60],      'use_dr', true,  'max_episodes', 500, 'stop_avg_reward', 295);
    stages(4) = struct('name', 'Stage4_All_DR',  'diffs', [1, 2, 3, 4],'probs', [0.10, 0.15, 0.25, 0.50],'use_dr', true,  'max_episodes', 250, 'stop_avg_reward', 290);
    cfg.curriculum = stages;

    cfg.seed = 42;
end
