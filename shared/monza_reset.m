function [state, obs_raw] = monza_reset(params)
% MONZA_RESET Inizializza lo stato del simulatore veloce Monza.
%
%   [state, obs_raw] = monza_reset(params)
%
% I valori iniziali replicano i DataStoreMemory di official_sim/TFM_SIMULACI_N1.slx.

    if nargin < 1 || isempty(params)
        params = monza_default_params();
    end

    % Stato macchina a stati (identico ai DataStore di TFM_SIMULACI_N1.slx)
    state.cont     = 100;       % 100=attesa, 0=moto binario, 1=caduta, 2=stiction
    state.piso     = 1;
    state.flag_ini = 1;

    % Coordinate e velocita' iniziali (identiche ai DataStoreMemory iniziali)
    state.x   = -0.11;
    state.y   = 0.106;
    state.xo  = -0.10;
    state.yo  = 0.1092;
    state.dxt = 0.0;
    state.dyt = 0.0;

    % Stato integratori discreti (Forward Euler) e reset
    state.x_0_mov    = -0.1206;
    state.y_0_mov    = 0.106;
    state.dxt_0_mov  = 0.0;
    state.x_int      = -0.11;
    state.dxt_int    = 0.0;
    state.xo_int     = -0.10;
    state.yo_int     = 0.1092;
    state.reset      = 0;
    state.reset_prev = 0;
    state.reset_caida      = 0;
    state.reset_caida_prev = 0;
    state.sub1_initialized = false;
    state.sub2_initialized = false;

    % Stato caduta libera e impatto
    state.ang_moneda       = 0.0;
    state.vel_caida        = 0.0;
    state.ang_caida        = 0.0;
    state.ang_moneda_caida = 0.0;
    state.x_resp           = 0.0;
    state.y_resp           = 0.0;
    state.vx_fall          = 0.0; % usato in physics_exact
    state.vy_fall          = 0.0; % usato in physics_exact
    state.x_choque         = 1.0;
    state.y_choque         = 0.0;

    % Timer e riposo
    state.timer_mov    = 0;
    state.timer_choque = 0;
    state.timer_piso7  = 0;
    state.x_reposo     = -0.11;

    % Tempo simulazione, comando precedente e buffer per eventuale delay OOD
    state.sim_time   = 0.0;
    state.step_count = 0;
    state.u_prev     = 0.0;
    state.u_delay_buf = zeros(1, max(1, params.delay_steps + 1));

    state.terminated = false;
    state.success    = false;
    state.reason     = 'running';

    % Osservazione iniziale (uscite ufficiali)
    obs_raw.pose_iner = [state.xo, state.yo];
    obs_raw.pose_ref  = [state.x,  state.y];
    obs_raw.vel_ref   = [state.dxt, state.dyt];
end
