function g = controller_params()
% CONTROLLER_PARAMS  Gains et temps d'echantillonnage (HYPOTHESES H22, H23).
g.Kp = [0.10 0.10];     % gain proportionnel [N.m/rad]      [MCP PIP]
g.Kd = [0.03 0.03];     % gain derive [N.m.s/rad]           [MCP PIP]
g.Ts_sensor = 0.01;     % echantillonnage de l'angle : 100 Hz (CdC section 8)
g.Ts_ctrl   = 0.02;     % mise a jour de la pression : 50 Hz  (CdC section 8)
g.tau_f     = 0.01;     % constante du filtre de vitesse [s]

% Assistance adaptative  (H25, H26)
g.Kmin    = g.Kp;        % gain minimal = Kp du PD fixe [N.m/rad]
g.Kmax    = [0.20 0.20]; % gain maximal [N.m/rad]
g.alpha   = [1.0 1.0];   % pente d'adaptation [N.m/rad^2]
g.dKp_max = 1.0;         % pente maximale de Kp [N.m/rad/s]
end