function g = controller_params()
% CONTROLLER_PARAMS  Gains et temps d'echantillonnage (HYPOTHESES H22, H23).
g.Kp = [0.10 0.10];     % gain proportionnel [N.m/rad]      [MCP PIP]
g.Kd = [0.03 0.03];     % gain derive [N.m.s/rad]           [MCP PIP]
g.Ts_sensor = 0.01;     % echantillonnage de l'angle : 100 Hz (CdC section 8)
g.Ts_ctrl   = 0.02;     % mise a jour de la pression : 50 Hz  (CdC section 8)
g.tau_f     = 0.01;     % constante du filtre de vitesse [s]
end