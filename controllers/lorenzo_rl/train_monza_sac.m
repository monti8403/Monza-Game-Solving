function summary = train_monza_sac(max_stage, resume_ckpt, repeat_stage)
% TRAIN_MONZA_SAC Addestra l'agente SAC su Monza con Curriculum Learning (Stadi 1->4).
%
%   summary = train_monza_sac()                       % Pilot su Stadio 1 (Diff. 1)
%   summary = train_monza_sac(4)                      % Curriculum completo Stadi 1 -> 4
%   summary = train_monza_sac(4, ckpt_path)           % Riprende dallo stadio successivo
%   summary = train_monza_sac(3, ckpt_path, true)     % Rifinisce lo STESSO stadio del ckpt
%
% Salva:
%   - Checkpoint completi in controllers/lorenzo_rl/checkpoints/ (gitignored)
%   - Pesi congelati dell'Actor in controllers/lorenzo_rl/models/monza_sac_weights.mat
%   - Curva di training in controllers/lorenzo_rl/results/train_history.mat

    if nargin < 1 || isempty(max_stage)
        max_stage = 1;
    end
    if nargin < 2
        resume_ckpt = '';
    end
    if nargin < 3 || isempty(repeat_stage)
        repeat_stage = false;
    end

    this_dir = fileparts(mfilename('fullpath'));
    repo_root = fileparts(fileparts(this_dir));
    addpath(fullfile(repo_root, 'shared'), this_dir);

    ckpt_dir   = fullfile(this_dir, 'checkpoints');
    models_dir = fullfile(this_dir, 'models');
    res_dir    = fullfile(this_dir, 'results');
    if ~exist(ckpt_dir,   'dir'), mkdir(ckpt_dir);   end
    if ~exist(models_dir, 'dir'), mkdir(models_dir); end
    if ~exist(res_dir,    'dir'), mkdir(res_dir);    end

    cfg = monza_rl_config();
    rng(cfg.seed, 'twister');

    % Crea ambiente iniziale e agente SAC
    env = MonzaRLEnv(cfg, 1);
    obsInfo = getObservationInfo(env);
    actInfo = getActionInfo(env);

    if ~isempty(resume_ckpt) && exist(resume_ckpt, 'file')
        fprintf('Ripristino agente da checkpoint: %s\n', resume_ckpt);
        loaded = load(resume_ckpt, 'agent', 'stage_idx');
        agent = loaded.agent;
        agent.AgentOptions.LearningFrequency     = cfg.sac.learning_frequency;
        agent.AgentOptions.PolicyUpdateFrequency = cfg.sac.policy_update_freq;
        if repeat_stage
            start_stage = loaded.stage_idx;
        else
            start_stage = min(max_stage, loaded.stage_idx + 1);
        end
    else
        agent = build_sac_agent(obsInfo, actInfo, cfg);
        start_stage = 1;
    end

    % Preserva lo storico degli stadi precedenti in caso di resume
    hist_path = fullfile(res_dir, 'train_history.mat');
    if ~isempty(resume_ckpt) && exist(hist_path, 'file')
        prev_h = load(hist_path, 'history');
        if repeat_stage
            keep_mask = [prev_h.history.stage] <= start_stage;
        else
            keep_mask = [prev_h.history.stage] < start_stage;
        end
        history = prev_h.history(keep_mask);
    else
        history = struct('stage', {}, 'episode_reward', {}, 'average_reward', {}, 'elapsed_s', {});
    end

    fprintf('==============================================================\n');
    fprintf(' TRAINING SAC MONZA (Stadi %d -> %d, reti [%d %d], LF=%d, PF=%d, max_steps=%d, CPU)\n', ...
        start_stage, max_stage, cfg.sac.hidden_units(1), cfg.sac.hidden_units(2), ...
        cfg.sac.learning_frequency, cfg.sac.policy_update_freq, cfg.env.max_steps);
    fprintf('==============================================================\n\n');

    for k = start_stage:max_stage
        stage = cfg.curriculum(k);
        env.StageIdx = k;
        env.EvalMode = false;

        % Fine-tuning morbido su Stadio 4: LR ridotto e pre-riempimento buffer
        % (al reload da .mat il Replay Buffer parte vuoto: warm-start da 1000 step
        % raccoglie ~60-70 episodi con la policy corrente prima del primo gradiente).
        if k == 4
            lr_stage = cfg.sac.lr_finetune;
            ws_stage = cfg.sac.warm_start_finetune;
        else
            lr_stage = cfg.sac.lr_actor;
            ws_stage = cfg.sac.warm_start_steps;
        end
        agent.AgentOptions.ActorOptimizerOptions.LearnRate     = lr_stage;
        agent.AgentOptions.CriticOptimizerOptions(1).LearnRate = lr_stage;
        agent.AgentOptions.CriticOptimizerOptions(2).LearnRate = lr_stage;
        agent.AgentOptions.EntropyWeightOptions.LearnRate      = lr_stage;
        agent.AgentOptions.NumWarmStartSteps                   = ws_stage;

        fprintf('>>> [%s] diffs=%s, probs=%s, DR=%d, max_ep=%d, stop_avg=%.1f (win=%d, lr=%.1e, ws=%d)\n', ...
            stage.name, mat2str(stage.diffs), mat2str(stage.probs), ...
            stage.use_dr, stage.max_episodes, stage.stop_avg_reward, cfg.sac.avg_window, lr_stage, ws_stage);

        trainOpts = rlTrainingOptions( ...
            'MaxEpisodes', stage.max_episodes, ...
            'MaxStepsPerEpisode', cfg.env.max_steps, ...
            'ScoreAveragingWindowLength', cfg.sac.avg_window, ...
            'StopTrainingCriteria', 'AverageReward', ...
            'StopTrainingValue', stage.stop_avg_reward, ...
            'Verbose', true, ...
            'Plots', 'none');

        t0 = tic;
        stats = train(agent, env, trainOpts);
        elapsed = toc(t0);

        ep_rew  = stats.EpisodeReward(:);
        avg_rew = stats.AverageReward(:);
        fprintf('    Completato in %.1f s | Episodi: %d | AvgReward finale: %.2f | Max EpReward: %.2f\n\n', ...
            elapsed, numel(ep_rew), avg_rew(end), max(ep_rew));

        history(end+1).stage          = k; %#ok<AGROW>
        history(end).episode_reward   = ep_rew;
        history(end).average_reward   = avg_rew;
        history(end).elapsed_s        = elapsed;

        % Salva checkpoint completo di stadio
        stage_idx = k; %#ok<NASGU>
        ckpt_path = fullfile(ckpt_dir, sprintf('sac_stage%d.mat', k));
        save(ckpt_path, 'agent', 'cfg', 'stage_idx', 'stats');

        % Aggiorna pesi leggeri esportati, storico e valutazione deterministica su 1:k
        weights = export_and_verify_actor(agent, cfg);
        save(fullfile(models_dir, 'monza_sac_weights.mat'), 'weights');
        save(fullfile(ckpt_dir, sprintf('weights_stage%d.mat', k)), 'weights');
        save(hist_path, 'history', 'cfg');
        evaluate_monza_rl(1:k, false);
        if k == 4
            evaluate_monza_rl(1:k, true);
        end
    end

    summary.max_stage = max_stage;
    summary.history   = history;
    summary.weights_path = fullfile(models_dir, 'monza_sac_weights.mat');
end

%% =========================================================================
%  COSTRUZIONE RETI ACTOR & DUAL-CRITIC [128, 128] E AGENTE SAC
%  =========================================================================
function agent = build_sac_agent(obsInfo, actInfo, cfg)
    h1 = cfg.sac.hidden_units(1);
    h2 = cfg.sac.hidden_units(2);
    obsDim = obsInfo.Dimension(1);
    actDim = actInfo.Dimension(1);

    % --- Actor stocastico Gaussiano (Mean + Std Softplus) ---
    actorGraph = layerGraph([
        featureInputLayer(obsDim, 'Name', 'obs_in')
        fullyConnectedLayer(h1, 'Name', 'fc_1')
        reluLayer('Name', 'relu_1')
        fullyConnectedLayer(h2, 'Name', 'fc_2')
        reluLayer('Name', 'relu_2')
        fullyConnectedLayer(actDim, 'Name', 'fc_mean')
    ]);
    stdBranch = [
        fullyConnectedLayer(actDim, 'Name', 'fc_std')
        softplusLayer('Name', 'std')
    ];
    actorGraph = addLayers(actorGraph, stdBranch);
    actorGraph = connectLayers(actorGraph, 'relu_2', 'fc_std');

    actorNet = dlnetwork(actorGraph);
    actor = rlContinuousGaussianActor(actorNet, obsInfo, actInfo, ...
        'ObservationInputNames', 'obs_in', ...
        'ActionMeanOutputNames', 'fc_mean', ...
        'ActionStandardDeviationOutputNames', 'std');

    % --- Due Critic Q1, Q2 indipendenti ---
    critic1 = make_critic(obsInfo, actInfo, obsDim, actDim, h1, h2);
    critic2 = make_critic(obsInfo, actInfo, obsDim, actDim, h1, h2);

    % --- Opzioni SAC (Haarnoja et al., 2018) ---
    agentOpts = rlSACAgentOptions( ...
        'SampleTime', cfg.sac.sample_time, ...
        'DiscountFactor', cfg.sac.discount_factor, ...
        'ExperienceBufferLength', cfg.sac.buffer_length, ...
        'MiniBatchSize', cfg.sac.mini_batch_size, ...
        'NumWarmStartSteps', cfg.sac.warm_start_steps, ...
        'LearningFrequency', cfg.sac.learning_frequency, ...
        'PolicyUpdateFrequency', cfg.sac.policy_update_freq, ...
        'TargetSmoothFactor', cfg.sac.target_smooth, ...
        'ResetExperienceBufferBeforeTraining', false);

    agentOpts.ActorOptimizerOptions.LearnRate    = cfg.sac.lr_actor;
    agentOpts.CriticOptimizerOptions(1).LearnRate = cfg.sac.lr_critic;
    agentOpts.CriticOptimizerOptions(2).LearnRate = cfg.sac.lr_critic;
    agentOpts.EntropyWeightOptions.EntropyWeight  = cfg.sac.init_entropy_weight;
    agentOpts.EntropyWeightOptions.LearnRate      = cfg.sac.lr_entropy;
    agentOpts.EntropyWeightOptions.TargetEntropy  = cfg.sac.target_entropy;

    agent = rlSACAgent(actor, [critic1, critic2], agentOpts);
end

function critic = make_critic(obsInfo, actInfo, obsDim, actDim, h1, h2)
    criticGraph = layerGraph();
    criticGraph = addLayers(criticGraph, [
        featureInputLayer(obsDim, 'Name', 'obs_in')
        fullyConnectedLayer(h1, 'Name', 'fc_obs')
    ]);
    criticGraph = addLayers(criticGraph, [
        featureInputLayer(actDim, 'Name', 'act_in')
        fullyConnectedLayer(h1, 'Name', 'fc_act')
    ]);
    criticGraph = addLayers(criticGraph, [
        concatenationLayer(1, 2, 'Name', 'concat')
        reluLayer('Name', 'relu_1')
        fullyConnectedLayer(h2, 'Name', 'fc_2')
        reluLayer('Name', 'relu_2')
        fullyConnectedLayer(1, 'Name', 'q_out')
    ]);
    criticGraph = connectLayers(criticGraph, 'fc_obs', 'concat/in1');
    criticGraph = connectLayers(criticGraph, 'fc_act', 'concat/in2');

    criticNet = dlnetwork(criticGraph);
    critic = rlQValueFunction(criticNet, obsInfo, actInfo, ...
        'ObservationInputNames', 'obs_in', ...
        'ActionInputNames', 'act_in');
end

%% =========================================================================
%  EXPORT PESI CONGELATI ACTOR & VERIFICA EQUIVALENZA ESATTA CON rlSACAgent
%  =========================================================================
function weights = export_and_verify_actor(agent, cfg)
    actor = getActor(agent);
    net   = getModel(actor);
    learn = net.Learnables;

    weights.W1    = extract_param(learn, 'fc_1',    'Weights');
    weights.b1    = extract_param(learn, 'fc_1',    'Bias');
    weights.W2    = extract_param(learn, 'fc_2',    'Weights');
    weights.b2    = extract_param(learn, 'fc_2',    'Bias');
    weights.W_mu  = extract_param(learn, 'fc_mean', 'Weights');
    weights.b_mu  = extract_param(learn, 'fc_mean', 'Bias');
    weights.u_max = cfg.u_max;
    weights.cfg   = cfg;

    % Verifica equivalenza deterministica su 20 vettori casuali in [-1, 1]
    prev_expl = agent.UseExplorationPolicy;
    agent.UseExplorationPolicy = false;
    max_err = 0.0;
    for i = 1:20
        obs_test = 2 * rand(cfg.obs.dim, 1) - 1;
        a_cell   = getAction(agent, {obs_test});
        u_agent  = cfg.u_max * double(a_cell{1}(1));

        % Forward pass manuale identico a monza_rl_controller.m
        h1 = max(0.0, weights.W1 * obs_test + weights.b1);
        h2 = max(0.0, weights.W2 * h1       + weights.b2);
        mu = weights.W_mu * h2 + weights.b_mu;
        u_export = cfg.u_max * tanh(mu);

        max_err = max(max_err, abs(u_agent - u_export));
    end
    agent.UseExplorationPolicy = prev_expl;

    fprintf('    [EXPORT] Max |u_agent - u_export| su 20 test random = %.3e rad\n', max_err);
    if max_err > 1e-5
        error('train_monza_sac:exportMismatch', ...
              'Discrepanza eccessiva tra rlSACAgent e forward pass esportato (%.3e rad)!', max_err);
    end
end

function val = extract_param(learnables, layer_name, param_name)
    idx = strcmp(learnables.Layer, layer_name) & strcmp(learnables.Parameter, param_name);
    val = double(gather(extractdata(learnables.Value{idx})));
end
