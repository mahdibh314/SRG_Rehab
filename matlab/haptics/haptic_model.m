function h = haptic_model(sim, qref, hp, a)
% HAPTIC_MODEL  Signal haptique VIRTUEL (CdC 7.6, FP3, FP6) - calcul logiciel, hors boucle.
%   tau_hap = Kh*(qref - q) - Bh*qd   [N.m], sature a +-tau_hmax
%   NE modifie PAS la simulation : ce n'est PAS l'assistance mecanique tau_a, et aucune
%   sensation physique n'est produite sans materiel haptique.
%   Capteur d'effort virtuel : effort d'interaction estime a partir de la pression
%   echantillonnee a hp.Ts_p :  tau_int = reff*Aeff*P_mesuree   (valable si Ka = Ba = 0, H19).
%   sim : sortie de simulate_system ; qref : Nx2 [rad].
    if nargin < 4, a = actuator_params(); end
    N  = size(sim.q, 1);
    dt = sim.t(2) - sim.t(1);
    e  = qref - sim.q;
    h.e         = e;
    h.tau_raw   = hp.Kh.*e - hp.Bh.*sim.qd;
    h.tau_hap   = min(max(h.tau_raw, -hp.tau_hmax), hp.tau_hmax);
    h.intensity = h.tau_hap / hp.tau_hmax;                      % dans [-1, 1]
    step        = round(hp.Ts_p/dt);
    idx         = floor((0:N-1)'/step)*step + 1;                % dernier instant d'echantillonnage
    h.P_meas    = sim.P(idx,:);                                 % pression mesuree [Pa]
    h.tau_int   = a.reff*a.Aeff*h.P_meas;                       % effort d'interaction estime [N.m]
    h.rms_hap   = sqrt(mean(h.tau_hap.^2, 1));
    h.peak_hap  = max(abs(h.tau_hap), [], 1);
    h.sat_frac  = mean(abs(h.tau_raw) > hp.tau_hmax, 1);
end