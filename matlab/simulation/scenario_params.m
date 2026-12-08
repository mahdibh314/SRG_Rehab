function s = scenario_params()
% SCENARIO_PARAMS  Parametres des scenarios de simulation (HYPOTHESES H21, H24).
s.ref.qpk = deg2rad([45 60]);   % amplitude de flexion [MCP PIP] [rad]
s.ref.Tc  = 4;                  % periode de la consigne [s]
s.T       = 8;                  % duree : 2 cycles [s]
s.rho_impaired = 0.4;           % fraction du couple necessaire fournie par l'utilisateur
end