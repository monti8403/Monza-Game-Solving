function out = sim_official_monza(dificultad, t_in, u_in, t_stop)
% SIM_OFFICIAL_MONZA Esegue il blocco ufficiale TFM_SIMULACI_N1.slx in open-loop.
%
%   out = sim_official_monza(dificultad, t_in, u_in, t_stop)
%
% Input:
%   dificultad : livello di difficolta' {1, 2, 3, 4}
%   t_in       : vettore tempi [s] per l'ingresso U (colonna o riga)
%   u_in       : vettore angoli disco [rad] corrispondente a t_in
%   t_stop     : tempo finale di simulazione [s] (default: t_in(end))
%
% Output (struct):
%   out.t          : vettore tempi [N x 1] a passo Ts = 0.033 s
%   out.pose_iner  : [xo, yo]  [N x 2] (Pose Inercial)
%   out.pose_ref   : [x, y]    [N x 2] (Pose Referencial)
%   out.vel_ref    : [dxt, dyt][N x 2] (Vel Referencial)
%   out.stopped_early : true se Simulink si e' fermato prima di t_stop
%
% Nota: lascia official_sim/ rigorosamente READ-ONLY e sposta la cache di
%       Simulink in una cartella temporanea di sistema.

    if nargin < 4 || isempty(t_stop)
        t_stop = t_in(end);
    end

    Ts = 0.033;
    t_in = t_in(:);
    u_in = u_in(:);
    dif_in = double(dificultad) * ones(size(t_in));

    % Trova la root del repository a partire dalla posizione di questo file
    this_dir = fileparts(mfilename('fullpath'));
    repo_root = fileparts(this_dir);
    official_dir = fullfile(repo_root, 'official_sim');

    if isempty(strfind(path, official_dir)) %#ok<STREMP>
        addpath(official_dir);
    end

    % Evita di sporcare official_sim/ o il repo con slprj/ e *.slxc
    prev_cfg = Simulink.fileGenControl('getConfig');
    cache_dir = fullfile(tempdir, 'monza_simulink_cache');
    Simulink.fileGenControl('set', ...
        'CacheFolder', cache_dir, ...
        'CodeGenFolder', cache_dir, ...
        'createDir', true);
    cleanup_cfg = onCleanup(@() Simulink.fileGenControl('set', ...
        'CacheFolder', prev_cfg.CacheFolder, ...
        'CodeGenFolder', prev_cfg.CodeGenFolder)); %#ok<NASGU>

    model_name = 'TFM_SIMULACI_N1';
    if ~bdIsLoaded(model_name)
        load_system(fullfile(official_dir, [model_name '.slx']));
    end

    % Ingressi esterni come Dataset (ordine porte: 1=DIFICULTAD, 2=U)
    ds = Simulink.SimulationData.Dataset;
    ds = ds.addElement(timeseries(dif_in, t_in), 'DIFICULTAD');
    ds = ds.addElement(timeseries(u_in,   t_in), 'U');

    simIn = Simulink.SimulationInput(model_name);
    simIn = simIn.setVariable('Ts', Ts);
    simIn = simIn.setExternalInput(ds);
    simIn = simIn.setModelParameter( ...
        'StartTime', '0', ...
        'StopTime', num2str(t_stop, '%.6f'), ...
        'SolverType', 'Fixed-step', ...
        'Solver', 'FixedStepDiscrete', ...
        'FixedStep', num2str(Ts, '%.6f'), ...
        'SaveTime', 'on', ...
        'SaveOutput', 'on', ...
        'SaveFormat', 'Dataset', ...
        'ReturnWorkspaceOutputs', 'on');

    % Sopprime temporaneamente i warning nativi DataStore di TFM_SIMULACI_N1.slx
    w_state = warning('off', 'all');
    cleanup_w = onCleanup(@() warning(w_state)); %#ok<NASGU>

    % Esecuzione silenziosa (MAIN chiama set_param(gcs,'SimulationCommand','stop') su crash)
    simOut = sim(simIn);

    yout = simOut.yout;
    sig_iner = yout.getElement(1).Values;
    sig_ref  = yout.getElement(2).Values;
    sig_vel  = yout.getElement(3).Values;

    out.t = sig_ref.Time(:);
    out.pose_iner = squeeze(sig_iner.Data);
    out.pose_ref  = squeeze(sig_ref.Data);
    out.vel_ref   = squeeze(sig_vel.Data);

    % Assicura forma [N x 2]
    if size(out.pose_iner, 2) ~= 2, out.pose_iner = out.pose_iner.'; end
    if size(out.pose_ref,  2) ~= 2, out.pose_ref  = out.pose_ref.';  end
    if size(out.vel_ref,   2) ~= 2, out.vel_ref   = out.vel_ref.';   end

    out.stopped_early = (out.t(end) < t_stop - 1.5*Ts);
end
