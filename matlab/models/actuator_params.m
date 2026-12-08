function a = actuator_params()
% ACTUATOR_PARAMS  Parametres de l'actionneur pneumatique equivalent (SI : m, Pa, s).
% Toutes les valeurs sont des HYPOTHESES (voir documentation/hypotheses.md).
a.Aeff = 100e-6;   % surface efficace [m^2]               (H07) 100 mm^2
a.reff = 0.015;    % bras de levier [m]                    (H07) 15 mm
a.Tp   = 0.15;     % constante de temps de pression [s]   (H07)
a.Pmin = 0;        % pression minimale [Pa]                (H08)
a.Pmax = 60e3;     % pression maximale [Pa]                (H08) borne numerique, PAS une consigne sure
a.Ka   = 0;        % raideur propre de l'actionneur [N/m]  (H19) absente du CdC -> 0
a.Ba   = 0;        % amortissement propre [N.s/m]          (H19) absent du CdC -> 0
end