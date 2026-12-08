function f = user_model(rho, ref, p)
% USER_MODEL  Couple utilisateur simule tau_h(t) = rho * tau_req(t)   (H21)
%   tau_req = K*(qref - q0) + B*qdref + J*qddref   (dynamique du doigt inversee)
%   rho = 1 : utilisateur sain ; rho < 1 : utilisateur affaibli (scalaire ou [1x2]).
    if nargin < 3, p = finger_params(); end
    f = @(t) rho .* user_tau_req(t, ref, p);
end

function tau = user_tau_req(t, ref, p)
    [qr, qdr, qddr] = reference_trajectory(t, ref);
    tau = p.K.*(qr - p.q0) + p.B.*qdr + p.J.*qddr;
end