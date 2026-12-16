function res = evaluate_monza_rl(diffs_to_test, use_sensor_delay)
% EVALUATE_MONZA_RL Valuta i pesi SAC esportati (monza_rl_controller) su Monza.
%
%   res = evaluate_monza_rl()            % Valuta su Diff. 1 (0 ms)
%   res = evaluate_monza_rl(1:4)         % Valuta su Diff. 1..4 (0 ms)
%   res = evaluate_monza_rl(1:4, true)   % Valuta su Diff. 1..4 con ritardo sensore 33 ms (Simulink)
%
% Calcola le metriche comuni di INTERFACES.md su shared/monza_env_step.m
% ('simulink_match', fix_piso67_bugs = true) e genera un grafico diagnostico.

    if nargin < 1 || isempty(diffs_to_test)
        diffs_to_test = 1;
    end
    if nargin < 2 || isempty(use_sensor_delay)
        use_sensor_delay = false;
    end

    this_dir  = fileparts(mfilename('fullpath'));
    repo_root = fileparts(fileparts(this_dir));
    addpath(fullfile(repo_root, 'shared'), this_dir);

    res_dir = fullfile(this_dir, 'results');
    if ~exist(res_dir, 'dir'), mkdir(res_dir); end

    w_path = fullfile(this_dir, 'models', 'monza_sac_weights.mat');
    s = load(w_path, 'weights');
    weights = s.weights;
    cfg = weights.cfg;

    if use_sensor_delay
        delay_str = '33 ms sensore (Simulink Unit Delay)';
    else
        delay_str = '0 ms (nominale)';
    end
    fprintf('=================================================================\n');
    fprintf(' VALUTAZIONE POLICY SAC ESPORTATA — %s\n', delay_str);
    fprintf('=================================================================\n');

    res = struct([]);
    for idx = 1:numel(diffs_to_test)
        dif = diffs_to_test(idx);
        params = monza_default_params(dif, 'simulink_match');
        params.u_max = cfg.u_max;
        if isfield(cfg.env, 'eval_max_time')
            params.max_time = cfg.env.eval_max_time;
            eval_steps      = cfg.env.eval_max_steps;
        else
            params.max_time = 20.0;
            eval_steps      = 61;
        end

        [st, obs_raw] = monza_reset(params);
        est = monza_state_estimator(obs_raw.pose_ref, obs_raw.vel_ref, dif, []);

        obs_pose = obs_raw.pose_ref;
        obs_vel  = obs_raw.vel_ref;
        u_prev   = 0.0;
        u_hist   = [];
        t_sub    = [];
        x_sub    = [];
        p_sub    = [];

        for k = 1:eval_steps
            u_k = monza_rl_controller(obs_pose, obs_vel, dif, est, u_prev, weights);
            u_hist(end+1) = u_k; %#ok<AGROW>

            [st, obs_raw, info] = monza_env_step(st, u_k, params);

            % Aggiorna stimatore a 30 Hz (come su Simulink) e registra traccia
            last_pr = obs_raw.pose_ref;
            last_vr = obs_raw.vel_ref;
            if ~isempty(info.substeps_trace) && ~isempty(info.substeps_trace.t)
                tr = info.substeps_trace;
                for j = 1:numel(tr.t)
                    est = monza_state_estimator(tr.pose_ref(j,:), tr.vel_ref(j,:), dif, est);
                end
                last_pr = tr.pose_ref(end, :);
                last_vr = tr.vel_ref(end, :);
                t_sub = [t_sub; tr.t(:)]; %#ok<AGROW>
                x_sub = [x_sub; tr.pose_ref(:,1)]; %#ok<AGROW>
                p_sub = [p_sub; tr.piso(:)]; %#ok<AGROW>
            end
            if use_sensor_delay
                % Ritardo causale 0.033 s: allo step successivo l'Actor e lo stimatore
                % restano fermi all'ultimo sottostep t_k - 0.033 s (1:1 con Unit Delay)
                obs_pose = last_pr;
                obs_vel  = last_vr;
            else
                est      = monza_state_estimator(obs_raw.pose_ref, obs_raw.vel_ref, dif, est);
                obs_pose = obs_raw.pose_ref;
                obs_vel  = obs_raw.vel_ref;
            end
            u_prev = u_k;

            if info.terminated
                break;
            end
        end

        max_u  = max(abs(u_hist));
        rms_u  = sqrt(mean(u_hist.^2));
        if numel(u_hist) > 1
            jitter = sum(abs(diff(u_hist))) / params.Ts; % Metrica 3 INTERFACES.md
        else
            jitter = 0.0;
        end

        res(idx).dificultad = dif;
        res(idx).success    = info.success;
        res(idx).reason     = info.reason;
        res(idx).max_piso   = max(p_sub);
        res(idx).T_tot      = info.sim_time;
        res(idx).max_u      = max_u;
        res(idx).rms_u      = rms_u;
        res(idx).jitter     = jitter;
        res(idx).u_hist     = u_hist;
        res(idx).t_sub      = t_sub;
        res(idx).x_sub      = x_sub;
        res(idx).p_sub      = p_sub;

        fprintf('Diff. %d | success=%d (%-7s) | max_piso=%d | T_tot=%.2fs | max|u|=%.3f | RMS=%.3f | jitter=%.2f\n', ...
            dif, info.success, info.reason, res(idx).max_piso, info.sim_time, max_u, rms_u, jitter);
    end
    fprintf('\n');

    if ~use_sensor_delay
        % Genera figura diagnostica (3 pannelli: x & piso, u(t), curva di training)
        fig = figure('Visible', 'off', 'Position', [100 100 1200 820]);

        subplot(3, 1, 1);
        r1 = res(1);
        yyaxis left;
        plot(r1.t_sub, r1.x_sub, 'b-', 'LineWidth', 1.6);
        ylabel('x_{ref} [m]');
        yyaxis right;
        stairs(r1.t_sub, r1.p_sub, 'r--', 'LineWidth', 1.5);
        ylim([0.5 7.5]); ylabel('Piano (piso)');
        grid on; xlabel('Tempo [s]');
        title(sprintf('Traiettoria Diff. %d (%s, T_{tot}=%.2fs, max piso=%d)', ...
            r1.dificultad, r1.reason, r1.T_tot, r1.max_piso));

        subplot(3, 1, 2);
        t_u = (0:numel(r1.u_hist)-1) * cfg.sac.sample_time;
        stairs(t_u, rad2deg(r1.u_hist), 'k-', 'LineWidth', 1.6); hold on;
        yline(rad2deg(cfg.u_max),  'r:', 'LineWidth', 1.1);
        yline(-rad2deg(cfg.u_max), 'r:', 'LineWidth', 1.1);
        grid on; xlabel('Tempo [s]'); ylabel('Comando u_k [deg]');
        title(sprintf('Comando a 3 Hz (max|u|=%.1f deg, RMS=%.1f deg, jitter=%.2f)', ...
            rad2deg(r1.max_u), rad2deg(r1.rms_u), r1.jitter));

        subplot(3, 1, 3);
        hist_file = fullfile(res_dir, 'train_history.mat');
        if exist(hist_file, 'file')
            h = load(hist_file, 'history');
            ep_all  = [];
            avg_all = [];
            for s_i = 1:numel(h.history)
                ep_all  = [ep_all;  h.history(s_i).episode_reward(:)]; %#ok<AGROW>
                avg_all = [avg_all; h.history(s_i).average_reward(:)]; %#ok<AGROW>
            end
            plot(1:numel(ep_all), ep_all, 'Color', [0.7 0.8 0.95]); hold on;
            plot(1:numel(avg_all), avg_all, 'b-', 'LineWidth', 1.8);
            grid on; xlabel('Episodio'); ylabel('Reward');
            title('Curva di Apprendimento SAC (EpisodeReward & Media mobile)');
            legend('EpisodeReward', 'AverageReward', 'Location', 'southeast');
        end

        if numel(diffs_to_test) == 1 && diffs_to_test(1) == 1
            out_png = fullfile(res_dir, 'stage1_pilot_eval.png');
        else
            out_png = fullfile(res_dir, 'eval_all_diffs.png');
        end
        saveas(fig, out_png);
        close(fig);
        fprintf('Grafico valutazione salvato in: %s\n', out_png);
    end
end
