function obs = monza_rl_build_obs(pose_ref, vel_ref, est, u_prev, dificultad, cfg)
% MONZA_RL_BUILD_OBS Costruisce il vettore di osservazione normalizzato [10x1].
%
%   obs = monza_rl_build_obs(pose_ref, vel_ref, est, u_prev, dificultad)
%   obs = monza_rl_build_obs(pose_ref, vel_ref, est, u_prev, dificultad, cfg)
%
% Usata in modo IDENTICO sia in MonzaRLEnv (training) sia in monza_rl_controller
% (test/Simulink), garantendo zero disallineamento e pieno rispetto anti-cheating.
%
% Componenti (tutte in ~[-1, +1] o [0, 1]):
%   1) x / 0.22                (posizione lungo il binario)
%   2) dxt / 0.80              (velocita' tangenziale/orizzontale)
%   3) dyt / 1.00              (velocita' verticale, informativa in caduta)
%   4) est.dist_exit / 0.35    (distanza con segno dal bordo di uscita / centro piano 7)
%   5) est.dist_wall / 0.35    (margine di sicurezza dal muro/crash)
%   6) est.dir_target          (+1 piani dispari, -1 piani pari, 0 piano 7)
%   7) (est.piso - 1) / 6      (piano stimato normalizzato in [0, 1])
%   8) double(est.in_caduta)   (flag regime ibrido: 0 binario, 1 caduta libera)
%   9) u_prev / u_max          (azione precedente, per proprieta' di Markov su smoothness)
%  10) (dificultad - 1) / 3    (livello difficolta' normalizzato in [0, 1])

    if nargin < 6 || isempty(cfg)
        scale_x    = 0.22;
        scale_dxt  = 0.80;
        scale_dyt  = 1.00;
        scale_dist = 0.35;
        clip_val   = 2.0;
        u_max      = pi / 4;
    else
        scale_x    = cfg.obs.scale_x;
        scale_dxt  = cfg.obs.scale_dxt;
        scale_dyt  = cfg.obs.scale_dyt;
        scale_dist = cfg.obs.scale_dist;
        clip_val   = cfg.obs.clip_val;
        u_max      = cfg.u_max;
    end

    x   = pose_ref(1);
    dxt = vel_ref(1);
    dyt = vel_ref(2);

    o1  = clamp_val(x / scale_x,               -clip_val, clip_val);
    o2  = clamp_val(dxt / scale_dxt,           -clip_val, clip_val);
    o3  = clamp_val(dyt / scale_dyt,           -clip_val, clip_val);
    o4  = clamp_val(est.dist_exit / scale_dist,-clip_val, clip_val);
    o5  = clamp_val(est.dist_wall / scale_dist,-clip_val, clip_val);
    o6  = double(est.dir_target);
    o7  = (double(est.piso) - 1.0) / 6.0;
    o8  = double(est.in_caduta);
    o9  = clamp_val(double(u_prev) / u_max,    -1.0, 1.0);
    o10 = (double(dificultad) - 1.0) / 3.0;

    obs = [o1; o2; o3; o4; o5; o6; o7; o8; o9; o10];
end

function y = clamp_val(x, lo, hi)
    y = min(hi, max(lo, double(x)));
end
