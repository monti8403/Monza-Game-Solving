function animate_monza_rl(dificultad, sim_mode, speed_mult)
% ANIMATE_MONZA_RL Animazione 2D del controllore RL SAC sul disco Monza.
% (Script opzionale per ispezione visiva / presentazione; usa in sola lettura
%  i file geometrici official_sim/dificultad1..4.mat e circulos.mat).
%
%   animate_monza_rl()                         % Diff. 1, fisica corretta (1 -> 7)
%   animate_monza_rl(4)                        % Diff. 4, fisica corretta (1 -> 7)
%   animate_monza_rl(1, 'official_bugs')       % Diff. 1, replica 1:1 bug R2025b del prof
%   animate_monza_rl(3, 'corrected', 0.5)      % Diff. 3 a meta' velocita' (slow-motion)
%
% Argomenti opzionali:
%   dificultad : 1, 2, 3 o 4 (default: 1)
%   sim_mode   : 'corrected' (default, fix_piso67_bugs=true) oppure
%                'official_bugs' (fix_piso67_bugs=false, mostra i bug di official_sim)
%   speed_mult : moltiplicatore velocita' animazione (default: 1.0 = tempo reale)

    if nargin < 1 || isempty(dificultad), dificultad = 1; end
    if nargin < 2 || isempty(sim_mode),   sim_mode   = 'corrected'; end
    if nargin < 3 || isempty(speed_mult), speed_mult = 1.0; end

    this_dir   = fileparts(mfilename('fullpath'));
    repo_root  = fileparts(fileparts(this_dir));
    off_dir    = fullfile(repo_root, 'official_sim');
    shared_dir = fullfile(repo_root, 'shared');
    addpath(shared_dir, this_dir);

    % 1) Carica i pesi congelati SAC e la geometria grafica ufficiale (read-only)
    w = load(fullfile(this_dir, 'models', 'monza_sac_weights.mat'), 'weights');
    weights = w.weights;
    cfg     = weights.cfg;

    geom = load(fullfile(off_dir, sprintf('dificultad%d.mat', dificultad)));
    circ = load(fullfile(off_dir, 'circulos.mat'));

    % 2) Simula la traiettoria completa
    params = monza_default_params(dificultad, 'simulink_match');
    params.u_max    = cfg.u_max;
    params.max_time = 20.0;
    params.fix_piso67_bugs = ~strcmpi(sim_mode, 'official_bugs');

    [st, obs_raw] = monza_reset(params);
    est = monza_state_estimator(obs_raw.pose_ref, obs_raw.vel_ref, dificultad, []);
    u_prev = 0.0;

    t_all = []; xo_all = []; yo_all = []; u_all = []; p_all = [];
    for k = 1:61
        u_k = monza_rl_controller(obs_raw.pose_ref, obs_raw.vel_ref, dificultad, est, u_prev, weights);
        [st, obs_raw, info] = monza_env_step(st, u_k, params);
        tr = info.substeps_trace;
        for j = 1:numel(tr.t)
            est = monza_state_estimator(tr.pose_ref(j,:), tr.vel_ref(j,:), dificultad, est);
        end
        est = monza_state_estimator(obs_raw.pose_ref, obs_raw.vel_ref, dificultad, est);

        n = numel(tr.t);
        t_all  = [t_all;  tr.t(:)]; %#ok<AGROW>
        xo_all = [xo_all; tr.pose_iner(:,1)]; %#ok<AGROW>
        yo_all = [yo_all; tr.pose_iner(:,2)]; %#ok<AGROW>
        u_all  = [u_all;  repmat(u_k, n, 1)]; %#ok<AGROW>
        p_all  = [p_all;  tr.piso(:)]; %#ok<AGROW>
        u_prev = u_k;
        if info.terminated, break; end
    end

    % Raccogli tutte le curve del disco (rette + parabole da dificultad<d>.mat)
    curve_pairs = {
        'xl1','yl1'; 'xl2','yl2'; 'xl3','yl3'; 'xl4','yl4';
        'xp','yp';   'xp1','yp1'; 'xp2','yp2'; 'xp3','yp3';
        'xp4','yp4'; 'xp5','yp5'; 'xp6','yp6'; 'xp7','yp7'
    };

    % 3) Finestra grafica fluida (aggiorna XData/YData senza flickering)
    fig = figure('Name', sprintf('Monza RL SAC — Diff. %d (%s)', dificultad, sim_mode), ...
                 'Color', 'w', 'Position', [180 120 680 680]);
    ax = axes('Parent', fig);
    hold(ax, 'on'); axis(ax, 'equal'); axis(ax, [-0.25 0.25 -0.25 0.25]);
    grid(ax, 'on'); xlabel(ax, 'x_{iner} [m]'); ylabel(ax, 'y_{iner} [m]');

    % Cerchi fissi della piattaforma
    plot(ax, circ.r1, circ.r2, 'Color', [0.80 0.20 0.20], 'LineWidth', 1.4);
    plot(ax, circ.r3, circ.r4, 'Color', [0.80 0.20 0.20], 'LineWidth', 1.4);

    n_curves = size(curve_pairs, 1);
    h_curves = gobjects(n_curves, 1);
    for c = 1:n_curves
        h_curves(c) = plot(ax, NaN, NaN, 'b-', 'LineWidth', 2.0);
    end
    h_trail = plot(ax, NaN, NaN, '-', 'Color', [1.0 0.65 0.65], 'LineWidth', 1.2);
    h_coin  = plot(ax, NaN, NaN, 'ro', 'MarkerSize', 12, 'MarkerFaceColor', [0.9 0.15 0.15]);

    dt_frame = params.Ts / max(0.1, speed_mult);
    for j = 1:numel(t_all)
        if ~isvalid(fig), return; end
        ca = cos(u_all(j));
        sa = sin(u_all(j));

        for c = 1:n_curves
            xc = geom.(curve_pairs{c, 1});
            yc = geom.(curve_pairs{c, 2});
            xr = xc * ca - yc * sa;
            yr = xc * sa + yc * ca;
            set(h_curves(c), 'XData', xr, 'YData', yr);
        end

        set(h_trail, 'XData', xo_all(1:j), 'YData', yo_all(1:j));
        set(h_coin,  'XData', xo_all(j),   'YData', yo_all(j));
        title(ax, sprintf('Monza RL SAC | Diff. %d (%s) | t=%.2fs | Piano %d | u=%+.1f^\\circ', ...
            dificultad, sim_mode, t_all(j), p_all(j), rad2deg(u_all(j))));
        drawnow;
        pause(dt_frame);
    end

    if isvalid(fig)
        title(ax, sprintf('FINE: %s (success=%d) | Diff. %d (%s) | T=%.2fs | Max Piano=%d', ...
            upper(info.reason), info.success, dificultad, sim_mode, info.sim_time, max(p_all)));
    end
end
