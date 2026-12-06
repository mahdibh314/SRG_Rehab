function p = finger_params()
% FINGER_PARAMS  Parametres du modele de l'index (unites SI : m, rad).
% Toutes les valeurs sont des HYPOTHESES (voir documentation/hypotheses.md).

% Geometrie [m]  (H01-H03)
p.l1 = 0.045;   % phalange proximale
p.l2 = 0.025;   % phalange moyenne
p.l3 = 0.020;   % phalange distale (visualisation)

% Limites articulaires [rad]  (H04, H13)
p.qmin     = [0 0];                 % [MCP PIP] ; pas d'hyperextension (H13)
p.qmax     = deg2rad([70 90]);      % [MCP PIP]
p.qmax_dip = deg2rad(60);           % DIP (controle de coherence)

% Couplage DIP-PIP  (H09) : q3 = dip_ratio * q2
p.dip_ratio = 0.67;
end