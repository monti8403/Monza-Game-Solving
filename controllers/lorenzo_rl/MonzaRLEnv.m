classdef MonzaRLEnv < rl.env.MATLABEnvironment
% MONZARLENV Environment MATLAB RL Toolbox per il gioco Monza (passo 0.33 s).
%
% Collega:
%   - shared/monza_env_step.m (10 sottostep Forward Euler a Ts = 0.033 s)
%   - shared/monza_state_estimator.m (osservazioni 100% anti-cheating)
%   - monza_rl_build_obs.m (normalizzazione 10x1 condivisa col deployment)
%
% Supporta Curriculum Learning (StageIdx = 1..4), Domain Randomization leggero
% (negli stadi 3-4) e modalita' di valutazione deterministica (EvalMode = true).

    properties
        Config
        StageIdx       = 1
        EvalMode       = false
        EvalDifficulty = 1
        EvalParamsOverride = struct()

        % Stato interno dell'episodio corrente
        SimParams
        SimState
        EstState
        PrevTruePiso     = 1
        PrevTrueDistExit = 0.0
        PrevU            = 0.0
        StepCount        = 0
        UseSensorDelay   = false
        LastInfo         = struct()
    end

    methods
        function this = MonzaRLEnv(cfg, stage_idx)
            if nargin < 1 || isempty(cfg)
                cfg = monza_rl_config();
            end
            if nargin < 2 || isempty(stage_idx)
                stage_idx = 1;
            end

            % Assicura che shared/ sia nel path MATLAB
            this_dir  = fileparts(mfilename('fullpath'));
            repo_root = fileparts(fileparts(this_dir));
            shared_dir = fullfile(repo_root, 'shared');
            if isempty(strfind(path, shared_dir)) %#ok<STREMP>
                addpath(shared_dir);
            end

            obsInfo = rlNumericSpec([cfg.obs.dim, 1], ...
                'Name', 'MonzaObs', ...
                'Description', '10 normalized anti-cheating observations');

            actInfo = rlNumericSpec([1, 1], ...
                'LowerLimit', -1.0, ...
                'UpperLimit',  1.0, ...
                'Name', 'DiskTiltNorm', ...
                'Description', 'Normalized disk angle u_k / u_max');

            this = this@rl.env.MATLABEnvironment(obsInfo, actInfo);
            this.Config   = cfg;
            this.StageIdx = stage_idx;
        end

        function InitialObservation = reset(this)
            cfg = this.Config;

            % 1) Seleziona difficolta' e attiva eventuale Domain Randomization
            if this.EvalMode
                dif = this.EvalDifficulty;
                params = monza_default_params(dif, 'simulink_match');
                params.u_max    = cfg.u_max;
                if isfield(cfg.env, 'eval_max_time')
                    params.max_time = cfg.env.eval_max_time;
                else
                    params.max_time = cfg.env.max_time;
                end
                fnames = fieldnames(this.EvalParamsOverride);
                for i = 1:numel(fnames)
                    params.(fnames{i}) = this.EvalParamsOverride.(fnames{i});
                end
            else
                stage = cfg.curriculum(this.StageIdx);
                dif = sample_categorical(stage.diffs, stage.probs);
                params = monza_default_params(dif, 'simulink_match');
                params.u_max    = cfg.u_max;
                params.max_time = cfg.env.max_time;

                if stage.use_dr
                    r_cv = cfg.dr.cv_scale_range;
                    r_v0 = cfg.dr.v0_scale_range;
                    params.c_v_scale = r_cv(1) + (r_cv(2) - r_cv(1)) * rand();
                    params.v0_scale  = r_v0(1) + (r_v0(2) - r_v0(1)) * rand();
                    params.noise_std = cfg.dr.noise_std;
                end

                % In Stadio 4 Opzione 2: 50% 0 ms, 50% 33 ms ritardo sensore Simulink
                % (1:1 con Unit Delay 0.033 s in retroazione, zero delay_steps=1)
                this.UseSensorDelay = false;
                params.delay_steps  = 0;
                if this.StageIdx == 4 && isfield(cfg.dr, 'simulink_delay_mode') && cfg.dr.simulink_delay_mode
                    this.UseSensorDelay = (rand() >= 0.5);
                end
            end

            if this.EvalMode
                this.UseSensorDelay = false;
            end

            % 2) Reset simulatore fisico e stimatore anti-cheating
            this.SimParams = params;
            [st, obs_raw] = monza_reset(params);
            this.SimState = st;

            p_ref_init = obs_raw.pose_ref;
            if params.noise_std > 0
                p_ref_init = p_ref_init + params.noise_std * randn(1, 2);
            end
            this.EstState = monza_state_estimator(p_ref_init, obs_raw.vel_ref, dif, []);

            this.PrevTruePiso     = st.piso;
            this.PrevTrueDistExit = compute_true_dist_exit(st.x, st.piso, params.track_bounds);
            this.PrevU            = 0.0;
            this.StepCount        = 0;
            this.LastInfo         = struct('terminated', false, 'success', false, ...
                                           'reason', 'running', 'sim_time', 0.0);

            InitialObservation = monza_rl_build_obs( ...
                p_ref_init, obs_raw.vel_ref, this.EstState, this.PrevU, dif, cfg);
        end

        function [NextObs, Reward, IsDone, LoggedSignals] = step(this, Action)
            cfg    = this.Config;
            params = this.SimParams;
            dif    = params.dificultad;

            % 1) Azione diretta saturata u_k = a_k * u_max
            a_norm = max(-1.0, min(1.0, double(Action(1))));
            u_k    = a_norm * cfg.u_max;

            % 2) Esegui 1 passo di controllo da 0.33 s (10 sottostep interni)
            [next_st, obs_raw, info] = monza_env_step(this.SimState, u_k, params);

            % 3) Aggiorna lo stimatore anti-cheating a ogni sottostep da 0.033 s
            %    (coerente con l'esecuzione a 30 Hz in Simulink!)
            est = this.EstState;
            last_pr_delayed = obs_raw.pose_ref;
            last_vr_delayed = obs_raw.vel_ref;
            if ~isempty(info.substeps_trace) && ~isempty(info.substeps_trace.t)
                n_sub = size(info.substeps_trace.pose_ref, 1);
                for j = 1:n_sub
                    pr = info.substeps_trace.pose_ref(j, :);
                    if params.noise_std > 0
                        pr = pr + params.noise_std * randn(1, 2);
                    end
                    vr = info.substeps_trace.vel_ref(j, :);
                    est = monza_state_estimator(pr, vr, dif, est);
                    last_pr_delayed = pr;
                    last_vr_delayed = vr;
                end
            end
            if this.UseSensorDelay
                % Ritardo causale 1 campione (33 ms): l'osservazione vista dall'Actor
                % e' quella del sottostep t_k - 0.033 s (1:1 con Unit Delay di Simulink)
                obs_pose_next = last_pr_delayed;
                obs_vel_next  = last_vr_delayed;
            else
                est = monza_state_estimator(obs_raw.pose_ref, obs_raw.vel_ref, dif, est);
                obs_pose_next = obs_raw.pose_ref;
                obs_vel_next  = obs_raw.vel_ref;
            end

            % 4) Calcolo della Reward a 5 termini (privileged reward solo in training)
            rw = cfg.reward;
            cur_piso   = next_st.piso;
            cur_d_exit = compute_true_dist_exit(next_st.x, cur_piso, params.track_bounds);

            % 4a) Progresso verso l'uscita (Potential-Based Shaping) o stabilizzazione Piano 7
            r_prog = 0.0;
            if cur_piso < 7
                if (cur_piso == this.PrevTruePiso) && (next_st.cont == 0)
                    delta_d = this.PrevTrueDistExit - cur_d_exit;
                    r_prog = max(-rw.prog_clip, min(rw.prog_clip, rw.w_prog * delta_d));
                end
            else
                % Piano 7: premia vicinanza al centro finestra e bassa velocita'
                x_mid7 = 0.5 * (params.track_bounds.x_left(7) + params.track_bounds.x_right(7));
                e_x7   = next_st.x - x_mid7;
                r_prog = rw.w_piso7_pos * exp(-0.5 * (e_x7 / rw.sigma_piso7)^2) ...
                         - rw.w_piso7_vel * abs(next_st.dxt);
            end

            % 4b) Bonus cambio piano (checkpoint)
            floors_gained = max(0, cur_piso - this.PrevTruePiso);
            r_floor = rw.r_floor * floors_gained;

            % 4c) Eventi terminali
            r_term = 0.0;
            if info.terminated
                if info.success
                    r_term = rw.r_goal;
                elseif strcmp(info.reason, 'crash')
                    r_term = rw.r_crash;
                elseif strcmp(info.reason, 'timeout')
                    r_term = rw.r_timeout;
                end
            end

            % 4d) Penalita' tempo (Velocidad), stallo su piani 1..6 e sforzo/smoothness
            r_time = rw.r_time;
            r_stall = 0.0;
            if (cur_piso < 7) && (abs(next_st.dxt) < 0.01)
                r_stall = rw.r_stall;
            end
            du_norm = (u_k - this.PrevU) / cfg.u_max;
            u_norm  = u_k / cfg.u_max;
            r_ctrl  = -rw.w_u * (u_norm^2) - rw.w_du * (du_norm^2);

            Reward = r_prog + r_floor + r_term + r_time + r_stall + r_ctrl;

            % 5) Aggiorna stato interno e costruisci osservazione successiva
            this.StepCount        = this.StepCount + 1;
            this.SimState         = next_st;
            this.EstState         = est;
            this.PrevTruePiso     = cur_piso;
            this.PrevTrueDistExit = cur_d_exit;
            this.PrevU            = u_k;
            this.LastInfo         = info;

            if this.EvalMode && isfield(cfg.env, 'eval_max_steps')
                step_limit = cfg.env.eval_max_steps;
            else
                step_limit = cfg.env.max_steps;
            end
            IsDone = info.terminated || (this.StepCount >= step_limit);
            NextObs = monza_rl_build_obs(obs_pose_next, obs_vel_next, est, u_k, dif, cfg);
            LoggedSignals = [];
        end
    end
end

%% --- Helper locali ---
function d_exit = compute_true_dist_exit(x, piso, B)
    if any(piso == [1, 3, 5])
        d_exit = B.x_right(piso) - x;
    elseif any(piso == [2, 4, 6])
        d_exit = x - B.x_left(piso);
    else
        x_mid7 = 0.5 * (B.x_left(7) + B.x_right(7));
        d_exit = abs(x_mid7 - x);
    end
end

function val = sample_categorical(values, probs)
    cdf = cumsum(probs) / sum(probs);
    idx = find(rand() <= cdf, 1, 'first');
    if isempty(idx), idx = numel(values); end
    val = values(idx);
end
