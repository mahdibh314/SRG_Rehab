function [qr, qdr, qddr] = reference_trajectory(t, ref)
% REFERENCE_TRAJECTORY  Consigne cosinus releve (flexion/extension periodique).
%   t : scalaire ou colonne Nx1 [s] ; sorties : 1x2 ou Nx2 [rad, rad/s, rad/s^2]
%   q = qpk*(0.5 - 0.5*cos(w t)),  w = 2*pi/Tc  (depart au repos, vitesse nulle)
    w    = 2*pi/ref.Tc;
    qr   = ref.qpk .* (0.5 - 0.5*cos(w*t));
    qdr  = ref.qpk .* (0.5*w*sin(w*t));
    qddr = ref.qpk .* (0.5*w^2*cos(w*t));
end