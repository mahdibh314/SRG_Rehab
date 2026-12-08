function m = compute_metrics(sim, qref)
% COMPUTE_METRICS  Indicateurs de performance (CdC 9.1), un par articulation [MCP PIP].
%   sim : sortie de simulate_system ; qref : Nx2 [rad], aux memes instants.
%   Le temps de reponse (defini pour un echelon) sera ajoute en Phase 6.
    dt  = sim.t(2) - sim.t(1);
    e   = qref - sim.q;
    m.rmse_deg      = rad2deg(sqrt(mean(e.^2, 1)));                    % RMSE [deg]
    m.overshoot_deg = rad2deg(max(max(sim.q - qref, [], 1), 0));       % exces max de q au-dessus de la consigne [deg]
    m.jerk_rms      = sqrt(mean((diff(sim.qdd)/dt).^2, 1));            % douceur [rad/s^3]
    m.Pmax_kPa      = max(sim.P, [], 1) / 1e3;                         % pression max [kPa]
    m.sat_frac      = mean(sim.pref_raw ~= sim.pref_sat, 1);           % part du temps en saturation
    m.taua_max      = max(sim.taua, [], 1);                            % couple d'assistance max [N.m]
    m.dtau_max      = max(abs(diff(sim.taua)), [], 1);                 % saut max de couple par pas [N.m]
end